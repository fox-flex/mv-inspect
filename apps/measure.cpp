// Measures a part: distances between opposite faces and diameters, with their uncertainty, compared with the CAD model.
//
//   measure <folder> <model.stl> <folder with the photos> [first step: 0, 1 or 2, as given to build/dense]
//
// The folder holds dense.ply (build/dense) and the rigs from build/calibrate. Which dimensions there are comes from the
// CAD model. The side the part stands on is not visible, so the turntable's surface around the part takes its place.
// Round faces are measured twice where possible: from the surface points and, independently, from their outlines.
#include <algorithm>
#include <cstdio>
#include <fstream>
#include <numeric>
#include <opencv2/core/utility.hpp>
#include <opencv2/imgcodecs.hpp>
#include <random>

#include "features.hpp"
#include "outline.hpp"

using namespace mvi;

namespace {

constexpr double kScale = 0.001;  // uncertainty of the scale: the checkerboard print is 0.1 % off in each direction
constexpr double kCell = 5;       // mm: points farther apart than this have independent errors
constexpr double kTable = 0.5;    // mm: points below this belong to the turntable
constexpr double kCovered = 0.5;  // share of a face that must be measured, or its position is not trusted
constexpr double kSquare = 25.4;  // mm: squares of the checkerboard
constexpr double kEdge = 0.2;     // px: an outline may be off by this much everywhere, see docs/decisions.md, D11

// All faces measured in one way, in CAD coordinates.
struct Measurement {
  std::vector<Face> faces;
  std::vector<double> surface;            // uncertainty of a face's position from its points, 1 if it was not measured
  std::vector<std::vector<Face>> others;  // [0]: once more with the rig itself, [1] to [6]: with the six other rigs
  explicit Measurement(size_t n) : faces(n), surface(n, 1), others(7, std::vector<Face>(n)) {}
};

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

std::vector<Vec3> read_corners(const std::string& dir) {  // corners of the checkerboard, as solved by build/calibrate
  std::ifstream table(dir + "points.txt"), solved(dir + "points3d.txt");
  std::vector<Vec3> corners;
  double id, x, y, corner;
  Vec3 p;
  while (table >> id >> x >> y >> corner && solved >> p[0] >> p[1] >> p[2])
    if (corner) corners.push_back(p);
  return corners;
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

Face moved(Face f, const Eigen::Isometry3d& T) {
  f.centre = T * f.centre, f.direction = T.linear() * f.direction;
  return f;
}

}  // namespace

int main(int argc, char** argv) {
  if (argc != 4 && argc != 5) {
    fprintf(stderr, "usage: measure <folder> <model.stl> <folder with the photos> [first step]\n");
    return 1;
  }
  const std::string dir = std::string(argv[1]) + "/", photos = argv[3];
  const int first = argc > 4 ? std::stoi(argv[4]) : 0;
  std::vector<Rig> rigs = {load_rig(dir + "rig.json")};
  for (int k = 1; k <= 6; ++k) rigs.push_back(load_rig(dir + "rig_" + std::to_string(k) + ".json"));
  const Rig& rig = rigs[0];
  const Samples cad = sample_stl(argv[2], 300000);
  const std::vector<Face> faces = find_faces(cad, 0.01);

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
  printf("%.0f %% of the surface points are false: more than 0.5 mm inside the part\n", 100 * share_inside(measured.points, cad, 0.5));

  // The face the part stands on: it faces down and lies on the turntable.
  const auto stands_on = [&](const Face& f) {
    const Face there = moved(f, pose.inverse());
    return !f.round && there.direction[2] < -0.99 && std::abs(there.centre[2]) < 1.5;
  };

  // From the surface points: every face of which enough was measured.
  Measurement stereo(faces.size());
  const auto of_face = assign_points(measured, cad, faces, 0.5, 0.8);
  std::vector<double> covered(faces.size(), 1);
  for (size_t f = 0; f < faces.size(); ++f) {
    std::vector<Vec3> points;
    if (stands_on(faces[f])) {
      points = table;
    } else {
      for (int i : of_face[f]) points.push_back(measured.points[i]);
      covered[f] = coverage(faces[f], cad, points, 1);
    }
    if (covered[f] < kCovered) continue;
    const Face& fitted = stereo.faces[f] = fit_face(faces[f], points);
    stereo.surface[f] = position_uncertainty(fitted, points, kCell);

    // The same with every rig, from up to 150 points.
    std::vector<int> some;
    std::mt19937 rng(0);
    std::sample(fitted.samples.begin(), fitted.samples.end(), std::back_inserter(some), 150, rng);
    cv::parallel_for_(cv::Range(0, 7), [&](const cv::Range& range) {
      for (int k = range.start; k < range.end; ++k) {
        std::vector<Vec3> there;
        for (int i : some) {
          // The turntable is seen from above, although it stands for a face that looks down.
          const Vec3 facing = stands_on(faces[f]) ? Vec3::UnitZ() : Vec3(pose.linear().transpose() * outward(fitted, points[i]));
          there.push_back(pose * seen_with(rig, rigs[k], first, pose.inverse() * points[i], facing));
        }
        stereo.others[k][f] = fit_face(faces[f], there, false);
      }
    });
  }

  // From the outlines: round faces that are visible all around before a background of another brightness.
  Measurement outlines(faces.size());
  std::vector<int> round;
  for (size_t f = 0; f < faces.size(); ++f)
    if (faces[f].round && !faces[f].hole) round.push_back(int(f));
  if (!round.empty()) {
    std::vector<int> steps;
    for (int s = first; s < int(rig.step.size()); s += argc > 4 ? 3 : 1) steps.push_back(s);
    const int n = int(rig.camera.size() * steps.size());
    const std::vector<Vec3> corners = read_corners(dir);
    std::vector<std::vector<Profile>> board(n);
    std::vector<std::vector<std::vector<Profile>>> seen(round.size(), std::vector<std::vector<Profile>>(n));
    std::vector<Face> start;     // on the turntable
    std::vector<double> reach;   // up to 1 mm from the ends
    for (int f : round) start.push_back(moved(faces[f], pose.inverse())), reach.push_back(length(faces[f], cad) / 2 - 1);
    cv::parallel_for_(cv::Range(0, n), [&](const cv::Range& range) {
      for (int i = range.start; i < range.end; ++i) {
        const int c = i / int(steps.size()), s = steps[i % steps.size()];
        char name[32];
        snprintf(name, sizeof name, "/cam%d_%03d_img.jpg", c + 1, s * 5);
        const cv::Mat1b photo = cv::imread(photos + name, cv::IMREAD_GRAYSCALE);
        if (photo.empty()) throw std::runtime_error("cannot read " + photos + name);
        if (s % 3 == first) board[i] = checkerboard_edges(photo, rig, c, s, corners, kSquare);
        for (size_t r = 0; r < round.size(); ++r) seen[r][i] = outline(photo, rig, c, s, start[r], reach[r]);
      }
    });
    const auto join = [](const std::vector<std::vector<Profile>>& parts) {
      std::vector<Profile> all;
      for (const auto& p : parts) all.insert(all.end(), p.begin(), p.end());
      return all;
    };
    const ToneCurve curve = calibrate_tone(join(board));
    printf("edges: tone curve %.2f, black printed %.3f mm too large, cameras agree to %.2f px\n", curve.tone, curve.print, curve.left_over);
    for (size_t r = 0; r < round.size(); ++r) {
      const std::vector<Profile> profiles = join(seen[r]);
      const Touched touched = fit_outline(rig, profiles, curve.tone, start[r]);
      if (directions(touched.face, touched.points) < 30) continue;  // of 36
      const int f = round[r];
      double px_per_mm = 0;
      for (const Profile& p : profiles) px_per_mm += p.px_per_mm / double(profiles.size());
      outlines.faces[f] = moved(touched.face, pose);
      outlines.surface[f] = std::hypot(position_uncertainty(touched.face, touched.points, kCell), kEdge / px_per_mm);
      for (int k = 0; k < 7; ++k) outlines.others[k][f] = moved(fit_outline(rigs[k], profiles, curve.tone, touched.face).face, pose);
    }
  }

  printf("dimension          CAD     measured            difference   faces tilted by   from      uncertainty from surface, cameras, scale\n");
  const auto report = [&](const Dimension& d, const Measurement& m, const char* from) {
    if (m.surface[d.a] >= 1 || (d.b >= 0 && m.surface[d.b] >= 1)) return false;
    const double v = value(d, m.faces, faces);
    const double surface = d.b < 0 ? 2 * m.surface[d.a] : std::hypot(m.surface[d.a], m.surface[d.b]);
    std::vector<double> change;
    for (int k = 1; k <= 6; ++k) change.push_back(value(d, m.others[k], faces) - value(d, m.others[0], faces));
    const double mean = std::accumulate(change.begin(), change.end(), 0.) / 6;
    double cameras = 0;
    for (double c : change) cameras += (c - mean) * (c - mean) * 5 / 6;  // jackknife
    cameras = std::sqrt(cameras);
    const double scale = kScale * v, u = 2 * std::sqrt(surface * surface + cameras * cameras + scale * scale);
    // How far a face is turned against the CAD model, which is lined up with the part as a whole.
    const auto tilt = [&](int f) {
      return std::acos(std::min(1., std::abs(m.faces[f].direction.dot(faces[f].direction)))) * 180 / M_PI;
    };
    printf("%-13s %8.2f   %8.3f +- %.3f mm   %+7.3f %s   %4.1f, %4.1f deg   %-8s  %.3f, %.3f, %.3f\n", d.name.c_str(), d.nominal, v, u,
           v - d.nominal, std::abs(v - d.nominal) > u ? "*" : " ", tilt(d.a), tilt(d.b < 0 ? d.a : d.b), from, surface, cameras, scale);
    return true;
  };
  for (const Dimension& d : list_dimensions(faces)) {
    const bool by_stereo = report(d, stereo, "stereo"), by_outline = d.b < 0 && report(d, outlines, "outline");
    if (!by_stereo && !by_outline)
      printf("%-13s %8.2f   not measured: points on only %.0f %% of the face\n", d.name.c_str(), d.nominal,
             100 * (d.b < 0 ? covered[d.a] : std::min(covered[d.a], covered[d.b])));
  }
  printf("+- is two standard deviations. * marks differences larger than that.\n");
}
