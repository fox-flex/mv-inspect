// Measures a part: distances between opposite faces and diameters, with their uncertainty, compared with the CAD model.
//
//   measure <folder> <model.stl> [first step: 0, 1 or 2, as given to build/dense]
//
// The folder holds dense.ply (build/dense) and the rigs from build/calibrate. Which dimensions there are comes from the
// CAD model. The side the part stands on is not visible, so the turntable's surface around the part takes its place.
#include <algorithm>
#include <cstdio>
#include <fstream>
#include <numeric>
#include <opencv2/core/utility.hpp>
#include <random>

#include "features.hpp"

using namespace mvi;

namespace {

constexpr double kScale = 0.001;  // uncertainty of the scale: the checkerboard print is 0.1 % off in each direction
constexpr double kCell = 5;       // mm: points farther apart than this have independent errors
constexpr double kTable = 0.5;    // mm: points below this belong to the turntable
constexpr double kCovered = 0.5;  // share of a face that must be measured, or its position is not trusted

Samples read_cloud(const std::string& path) {  // as written by build/dense: x y z nx ny nz as floats
  std::ifstream in(path, std::ios::binary);
  size_t n = 0;
  for (std::string line; std::getline(in, line) && line != "end_header";)
    if (line.starts_with("element vertex ")) n = std::stoul(line.substr(15));
  std::vector<float> v(6 * n);
  if (n == 0 || !in.read(reinterpret_cast<char*>(v.data()), std::streamsize(v.size() * 4))) throw std::runtime_error("cannot read " + path);
  Samples s;
  for (size_t i = 0; i < v.size(); i += 6) {
    s.points.push_back({v[i], v[i + 1], v[i + 2]});
    s.normals.push_back({v[i + 3], v[i + 4], v[i + 5]});
  }
  return s;
}

// Where a surface point would have been measured with another rig: the photos that face it show it where the first rig
// says, and the other rig turns these pixels into a point again.
Vec3 seen_with(const Rig& rig, const Rig& other, int first, const Vec3& x, const Vec3& normal) {
  std::vector<Observation> views;
  for (int c = 0; c < int(rig.camera.size()); ++c)
    for (int s = first; s < int(rig.step.size()); s += 3) {
      const auto rotate = [](const Pose& p, const Vec3& v) {
        const Vec3 r(p[0], p[1], p[2]);
        return r.norm() > 0 ? Vec3(Eigen::AngleAxisd(r.norm(), r.normalized()) * v) : v;
      };
      const auto move = [&](const Pose& p, const Vec3& v) { return Vec3(rotate(p, v) + Vec3(p[3], p[4], p[5])); };
      const Vec3 in_camera = move(rig.camera[c], move(rig.step[s], x));
      const Vec3 facing = rotate(rig.camera[c], rotate(rig.step[s], normal));
      if (facing.dot(in_camera.normalized()) < -0.35) views.push_back({c, s, 0, project(rig, c, s, x)});
    }
  return triangulate(other, views);
}

}  // namespace

int main(int argc, char** argv) {
  if (argc != 3 && argc != 4) {
    fprintf(stderr, "usage: measure <folder> <model.stl> [first step]\n");
    return 1;
  }
  const std::string dir = std::string(argv[1]) + "/";
  const int first = argc > 3 ? std::stoi(argv[3]) : 0;
  const Rig rig = load_rig(dir + "rig.json");
  const Samples cad = sample_stl(argv[2], 300000);
  const std::vector<Face> faces = find_faces(cad, 0.01);
  const std::vector<Dimension> dimensions = list_dimensions(faces);

  // Split into part and turntable, and line the part up with the CAD model.
  const Samples cloud = read_cloud(dir + "dense.ply");
  std::vector<Vec3> part;
  for (const Vec3& p : cloud.points)
    if (p[2] > kTable) part.push_back(p);
  const Eigen::Isometry3d pose = align_to_cad(part, cad).cad_from_part;
  Samples measured;
  std::vector<Vec3> table;
  for (size_t i = 0; i < cloud.points.size(); ++i) {
    const Vec3 p = pose * cloud.points[i], n = pose.linear() * cloud.normals[i];
    if (cloud.points[i][2] > kTable) measured.points.push_back(p), measured.normals.push_back(n);
    else if (cloud.points[i][2] > -kTable && cloud.normals[i][2] > 0.9) table.push_back(p);
  }

  // The face the part stands on: it faces down and lies on the turntable.
  const auto stands_on = [&](const Face& f) {
    const Vec3 direction = pose.linear().transpose() * f.direction, centre = pose.inverse() * f.centre;
    return !f.round && direction[2] < -0.99 && std::abs(centre[2]) < 1.5;
  };

  // Fit every face of which enough was measured.
  const auto of_face = assign_points(measured, cad, faces, 0.5, 0.8);
  std::vector<std::vector<Vec3>> points(faces.size());
  std::vector<Face> fitted(faces.size());
  std::vector<double> from_surface(faces.size(), 1), covered(faces.size(), 1);
  for (size_t f = 0; f < faces.size(); ++f) {
    if (stands_on(faces[f])) {
      points[f] = table;
    } else {
      for (int i : of_face[f]) points[f].push_back(measured.points[i]);
      covered[f] = coverage(faces[f], cad, points[f], 1);
    }
    if (covered[f] < kCovered) continue;
    fitted[f] = fit_face(faces[f], points[f]);
    from_surface[f] = position_uncertainty(fitted[f], points[f], kCell);
  }

  // The same faces, measured with the six other rigs, from up to 150 points each.
  std::vector<std::vector<Face>> other_fits(7, std::vector<Face>(faces.size()));  // [0]: with the rig itself
  std::vector<Rig> others = {rig};
  for (int k = 1; k <= 6; ++k) others.push_back(load_rig(dir + "rig_" + std::to_string(k) + ".json"));
  for (size_t f = 0; f < faces.size(); ++f) {
    if (from_surface[f] >= 1) continue;
    std::vector<int> some;
    std::mt19937 rng(0);
    std::sample(fitted[f].samples.begin(), fitted[f].samples.end(), std::back_inserter(some), 150, rng);
    cv::parallel_for_(cv::Range(0, 7), [&](const cv::Range& range) {
      for (int k = range.start; k < range.end; ++k) {
        std::vector<Vec3> moved;
        for (int i : some) {
          const Vec3 p = pose.inverse() * points[f][i];
          // The turntable is seen from above, although it stands for a face that looks down.
          const Vec3 facing = stands_on(faces[f]) ? Vec3::UnitZ() : Vec3(pose.linear().transpose() * outward(fitted[f], points[f][i]));
          moved.push_back(pose * seen_with(rig, others[k], first, p, facing));
        }
        other_fits[k][f] = fit_face(faces[f], moved, false);
      }
    });
  }

  // How far a face is turned against the CAD model, which is lined up with the part as a whole.
  const auto tilt = [&](int f) {
    return std::acos(std::min(1., std::abs(fitted[f].direction.dot(faces[f].direction)))) * 180 / M_PI;
  };
  printf("dimension          CAD     measured            difference   faces tilted by   uncertainty from surface, cameras, scale\n");
  for (const Dimension& d : dimensions) {
    if (from_surface[d.a] >= 1 || (d.b >= 0 && from_surface[d.b] >= 1)) {
      const double least = d.b < 0 ? covered[d.a] : std::min(covered[d.a], covered[d.b]);
      printf("%-13s %8.2f   not measured: points on only %.0f %% of the face\n", d.name.c_str(), d.nominal, 100 * least);
      continue;
    }
    const double v = value(d, fitted, faces);
    const double surface = d.b < 0 ? 2 * from_surface[d.a] : std::hypot(from_surface[d.a], from_surface[d.b]);
    std::vector<double> change;
    for (int k = 1; k <= 6; ++k) change.push_back(value(d, other_fits[k], faces) - value(d, other_fits[0], faces));
    const double mean = std::accumulate(change.begin(), change.end(), 0.) / 6;
    double cameras = 0;
    for (double c : change) cameras += (c - mean) * (c - mean) * 5 / 6;  // jackknife
    cameras = std::sqrt(cameras);
    const double scale = kScale * v, u = 2 * std::sqrt(surface * surface + cameras * cameras + scale * scale);
    printf("%-13s %8.2f   %8.3f +- %.3f mm   %+7.3f %s   %4.1f, %4.1f deg   %.3f, %.3f, %.3f\n", d.name.c_str(), d.nominal, v, u,
           v - d.nominal, std::abs(v - d.nominal) > u ? "*" : " ", tilt(d.a), tilt(d.b < 0 ? d.a : d.b), surface, cameras, scale);
  }
  printf("+- is two standard deviations. * marks differences larger than that.\n");
}
