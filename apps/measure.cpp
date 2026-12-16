// Measures a part: distances between opposite faces and diameters, with their uncertainty, compared with the CAD model.
//
//   measure <folder> <model.stl> <folder with the photos> [first step: 0, 1 or 2, as given to build/dense]
//
// The folder holds dense.ply (build/dense) and the rigs from build/calibrate. Which dimensions there are comes from the
// CAD model. Each one is measured in up to three ways, and all results are printed:
//   stereo   from the points on the surface; needs texture
//   outline  a round face from its outline alone; needs a background of another brightness all around
//   edges    by fitting the whole CAD model to its outline in all photos; needs a clear outline on most of the part
#include <algorithm>
#include <cstdio>
#include <fstream>
#include <numeric>
#include <opencv2/core/utility.hpp>
#include <opencv2/imgcodecs.hpp>
#include <random>

#include "edges.hpp"
#include "features.hpp"
#include "outline.hpp"

using namespace mvi;

namespace {

constexpr double kScale = 0.001;  // uncertainty of the scale: the checkerboard print is 0.1 % off in each direction
constexpr double kCell = 5;       // mm: points farther apart than this have independent errors
constexpr double kTable = 0.5;    // mm: points below this belong to the turntable
constexpr double kCovered = 0.5;  // share of a face or an outline that must be found, or the result is not trusted
constexpr double kSquare = 25.4;  // mm: squares of the checkerboard
constexpr double kEdge = 0.2;     // px: all edges may be off by this much in the same direction, see docs/decisions.md, D11
constexpr double kStand = 0.05;   // mm: how well the turntable beside a part tells where its hidden side is, D13

// All faces measured in one way.
struct Measurement {
  std::vector<Face> faces;                // in CAD coordinates
  std::vector<double> surface;            // uncertainty of a face's position from its points, 1 if it was not measured
  double shift = 0;                       // all faces may lie this much too far out or in
  std::vector<std::vector<Face>> others;  // [0]: once more with the rig itself, [1] to [6]: with the six other rigs
  explicit Measurement(size_t n) : faces(n), surface(n, 1), others(7, std::vector<Face>(n)) {}
};

struct Photo {
  int camera, step;
  cv::Mat1b image;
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

void in_parallel(size_t n, const std::function<void(int)>& work) {
  cv::parallel_for_(cv::Range(0, int(n)), [&](const cv::Range& r) {
    for (int i = r.start; i < r.end; ++i) work(i);
  });
}

template <class T>
std::vector<T> join(const std::vector<std::vector<T>>& parts) {
  std::vector<T> all;
  for (const auto& p : parts) all.insert(all.end(), p.begin(), p.end());
  return all;
}

double mm_per_px(const Rig& rig) {  // at the part, mean of the cameras
  double sum = 0;
  for (size_t c = 0; c < rig.camera.size(); ++c)
    sum += Vec3(rig.camera[c][3], rig.camera[c][4], rig.camera[c][5]).norm() / rig.lens[c][0] / double(rig.camera.size());
  return sum;
}

Face moved(Face f, const Eigen::Isometry3d& T) {
  f.centre = T * f.centre, f.direction = T.linear() * f.direction;
  return f;
}

// Where a surface point would have been measured with another rig: the photos that face it show it where the first rig
// says, and the other rig turns these pixels into a point again.
Vec3 seen_with(const Rig& rig, const Rig& other, int first, const Vec3& x, const Vec3& normal) {
  std::vector<Observation> views;
  for (int c = 0; c < int(rig.camera.size()); ++c)
    for (int s = first; s < int(rig.step.size()); s += 3) {
      const Eigen::Vector2d pixel = project(rig, c, s, x);
      if (normal.dot(line_of_sight(rig, c, s, pixel).direction()) < -0.35) views.push_back({c, s, 0, pixel});
    }
  return triangulate(other, views);
}

// From the points on the surface: every face of which enough was measured. pose: turntable to CAD coordinates.
Measurement from_surface(const std::vector<Face>& faces, const Samples& cad, const Samples& cloud, int stands_on,
                         const Eigen::Isometry3d& pose, const std::vector<Rig>& rigs, int first, std::vector<double>& covered) {
  Samples part;
  std::vector<Vec3> table;
  for (size_t i = 0; i < cloud.points.size(); ++i) {
    const Vec3 p = pose * cloud.points[i], n = pose.linear() * cloud.normals[i];
    if (cloud.points[i][2] > kTable) part.points.push_back(p), part.normals.push_back(n);
    else if (cloud.points[i][2] > -kTable && cloud.normals[i][2] > 0.9) table.push_back(p);
  }
  printf("%.0f %% of the surface points are false: more than 0.5 mm inside the part\n", 100 * share_inside(part.points, cad, 0.5));

  Measurement m(faces.size());
  const auto of_face = assign_points(part, cad, faces, 0.5, 0.8);
  for (int f = 0; f < int(faces.size()); ++f) {
    // The side the part stands on is not visible, so the turntable's surface around the part takes its place.
    std::vector<Vec3> points;
    if (f == stands_on) points = table;
    else for (int i : of_face[f]) points.push_back(part.points[i]);
    if (f != stands_on) covered[f] = coverage(faces[f], cad, points, 1);
    if (covered[f] < kCovered) continue;
    const Face& fitted = m.faces[f] = fit_face(faces[f], points);
    m.surface[f] = position_uncertainty(fitted, points, kCell);

    std::vector<int> some;  // for the other rigs, up to 150 points are enough
    std::mt19937 rng(0);
    std::sample(fitted.samples.begin(), fitted.samples.end(), std::back_inserter(some), 150, rng);
    in_parallel(7, [&](int k) {
      std::vector<Vec3> there;
      for (int i : some) {
        const Vec3 facing = f == stands_on ? Vec3::UnitZ() : Vec3(pose.linear().transpose() * outward(fitted, points[i]));
        there.push_back(pose * seen_with(rigs[0], rigs[k], first, pose.inverse() * points[i], facing));
      }
      m.others[k][f] = fit_face(faces[f], there, false);
    });
  }
  return m;
}

// Reads the photos and finds the cameras' tone curve on the checkerboard. Only the region around the part is kept, and
// the rigs are shifted to fit it.
std::vector<Photo> read_photos(const std::string& folder, const std::vector<int>& steps, const std::vector<Vec3>& corners,
                               const std::vector<Vec3>& part, std::vector<Rig>& rigs, double& tone) {
  std::vector<Photo> photos;
  for (int c = 0; c < int(rigs[0].camera.size()); ++c)
    for (int s : steps) photos.push_back({c, s, {}});
  std::vector<std::vector<Profile>> board(photos.size());
  const Rig rig = rigs[0];
  in_parallel(photos.size(), [&](int i) {
    auto& [c, s, image] = photos[i];
    char name[32];
    snprintf(name, sizeof name, "/cam%d_%03d_img.jpg", c + 1, s * 5);
    const cv::Mat1b photo = cv::imread(folder + name, cv::IMREAD_GRAYSCALE);
    if (photo.empty()) throw std::runtime_error("cannot read " + folder + name);
    if ((s - steps[0]) % 3 == 0) board[i] = checkerboard_edges(photo, rig, c, s, corners, kSquare);
    Eigen::AlignedBox2d box;
    for (const Vec3& x : part) box.extend(project(rig, c, s, x));
    const cv::Rect around(int(box.min()[0]) - 50, int(box.min()[1]) - 50, int(box.sizes()[0]) + 100, int(box.sizes()[1]) + 100);
    const cv::Rect region = around & cv::Rect(0, 0, photo.cols, photo.rows);
    image = photo(region).clone();
    for (Rig& r : rigs) r.shake[c][s][0] -= region.x, r.shake[c][s][1] -= region.y;
  });
  const ToneCurve curve = calibrate_tone(join(board));
  printf("edges: tone curve %.2f, black printed %.3f mm too large, cameras agree to %.2f px\n", curve.tone, curve.print, curve.left_over);
  tone = curve.tone;
  return photos;
}

// Round faces from their outlines.
Measurement from_outlines(const std::vector<Face>& faces, const Samples& cad, const std::vector<Photo>& photos, double tone,
                          const Eigen::Isometry3d& pose, const std::vector<Rig>& rigs) {
  Measurement m(faces.size());
  m.shift = kEdge * mm_per_px(rigs[0]);
  for (size_t f = 0; f < faces.size(); ++f) {
    if (!faces[f].round || faces[f].hole) continue;
    const Face start = moved(faces[f], pose.inverse());
    const double reach = length(faces[f], cad) / 2 - 1;  // up to 1 mm from the ends
    std::vector<std::vector<Profile>> seen(photos.size());
    in_parallel(photos.size(), [&](int i) { seen[i] = outline(photos[i].image, rigs[0], photos[i].camera, photos[i].step, start, reach); });
    const std::vector<Profile> profiles = join(seen);
    const Touched touched = fit_outline(rigs[0], profiles, tone, start);
    if (directions(touched.face, touched.points) < 30) continue;  // of 36
    m.faces[f] = moved(touched.face, pose);
    m.surface[f] = position_uncertainty(touched.face, touched.points, kCell);
    in_parallel(7, [&](int k) { m.others[k][f] = moved(fit_outline(rigs[k], profiles, tone, touched.face).face, pose); });
  }
  return m;
}

// All faces at once, by fitting the CAD model to its outline in the photos.
Measurement from_edges(const std::vector<Face>& faces, const Model& model, const std::vector<Photo>& photos, double tone, int stands_on,
                       const Eigen::Isometry3d& pose, const std::vector<Rig>& rigs, const Measurement& stereo) {
  Measurement m(faces.size());
  Placement at{pose.inverse(), std::vector<double>(model.face_count)};
  std::vector<OutlinePoint> points;
  EdgeFit fit;
  double share = 0;
  for (int round = 0; round < 6; ++round) {
    std::vector<std::vector<OutlinePoint>> seen(photos.size());
    in_parallel(photos.size(), [&](int i) {
      seen[i] = find_outline(model, at, stands_on, photos[i].image, rigs[0], photos[i].camera, photos[i].step, tone);
    });
    points = join(seen);
    const double all = double(points.size());
    std::erase_if(points, [](const OutlinePoint& p) { return !p.found; });
    share = double(points.size()) / all;
    if (share < 0.2) break;
    fit = fit_to_outline(model, at, rigs[0], points);
  }
  printf("CAD model in the photos: a clear edge on %.0f %% of its outline", 100 * share);
  if (share < kCovered) {
    printf(", which is not enough\n");
    return m;
  }
  printf(", typically %.3f mm away from it\n", fit.distance);

  // The CAD model's faces with their offsets. The turntable's surface again stands for the hidden side.
  const auto faces_at = [&](const Placement& p, const Face& table) {
    std::vector<Face> now = faces;
    for (int f = 0; f < int(faces.size()); ++f) {
      if (f == stands_on) now[f] = moved(table, p.table_from_cad.inverse() * pose.inverse());
      else if (faces[f].round) now[f].radius += (faces[f].hole ? -1 : 1) * p.offset[f];
      else now[f].centre += p.offset[f] * faces[f].direction;
    }
    return now;
  };
  m.faces = faces_at(at, stereo.faces[stands_on]);
  in_parallel(7, [&](int k) {
    Placement other = at;
    fit_to_outline(model, other, rigs[k], points);
    m.others[k] = faces_at(other, stereo.others[k][stands_on]);
  });
  for (int f = 0; f < int(faces.size()); ++f)
    if (fit.scatter[f] < 0.005) m.surface[f] = std::hypot(fit.scatter[f], fit.by_cameras[f]);
  m.surface[stands_on] = stereo.surface[stands_on];
  m.shift = kEdge * mm_per_px(rigs[0]);
  return m;
}

// Prints one dimension as measured in one way.
bool report(const Dimension& d, const std::vector<Face>& faces, const Measurement& m, int stands_on, const char* from) {
  if (m.surface[d.a] >= 1 || (d.b >= 0 && m.surface[d.b] >= 1)) return false;
  const double v = value(d, m.faces, faces);
  // If all faces lie too far out, a diameter or a distance is wrong twice, but a step is not.
  const double surface = std::hypot(d.b < 0 ? 2 * m.surface[d.a] : std::hypot(m.surface[d.a], m.surface[d.b]), d.name == "step" ? 0 : 2 * m.shift);
  std::vector<double> change;
  for (int k = 1; k <= 6; ++k) change.push_back(value(d, m.others[k], faces) - value(d, m.others[0], faces));
  const double mean = std::accumulate(change.begin(), change.end(), 0.) / 6;
  double cameras = 0;
  for (double c : change) cameras += (c - mean) * (c - mean) * 5 / 6;  // jackknife
  cameras = std::sqrt(cameras);
  const double fixed = std::hypot(kScale * v, d.a == stands_on || d.b == stands_on ? kStand : 0);
  const double u = 2 * std::sqrt(surface * surface + cameras * cameras + fixed * fixed);
  // How far a face is turned against the CAD model, which is lined up with the part as a whole.
  const auto tilt = [&](int f) {
    return std::acos(std::min(1., std::abs(m.faces[f].direction.dot(faces[f].direction)))) * 180 / M_PI;
  };
  printf("%-13s %8.2f   %8.3f +- %.3f mm   %+7.3f %s   %4.1f, %4.1f deg   %-8s  %.3f, %.3f, %.3f\n", d.name.c_str(), d.nominal, v, u,
         v - d.nominal, std::abs(v - d.nominal) > u ? "*" : " ", tilt(d.a), tilt(d.b < 0 ? d.a : d.b), from, surface, cameras, fixed);
  return true;
}

}  // namespace

int main(int argc, char** argv) {
  if (argc != 4 && argc != 5) {
    fprintf(stderr, "usage: measure <folder> <model.stl> <folder with the photos> [first step]\n");
    return 1;
  }
  const std::string dir = std::string(argv[1]) + "/";
  const int first = argc > 4 ? std::stoi(argv[4]) : 0;
  std::vector<Rig> rigs = {load_rig(dir + "rig.json")};
  for (int k = 1; k <= 6; ++k) rigs.push_back(load_rig(dir + "rig_" + std::to_string(k) + ".json"));
  const Samples cad = sample_stl(argv[2], 300000);
  const std::vector<Face> faces = find_faces(cad, 0.01);
  const Model model = load_model(argv[2], faces);

  // Line the part up with the CAD model, and find the face it stands on.
  const Samples cloud = read_cloud(dir + "dense.ply");
  std::vector<Vec3> part;
  for (const Vec3& p : cloud.points)
    if (p[2] > kTable) part.push_back(p);
  const Eigen::Isometry3d pose = align_to_cad(part, cad).cad_from_part;
  int stands_on = -1;
  for (int f = 0; f < int(faces.size()); ++f) {
    const Face there = moved(faces[f], pose.inverse());
    if (!there.round && there.direction[2] < -0.99 && std::abs(there.centre[2]) < 1.5) stands_on = f;
  }
  if (stands_on < 0) throw std::runtime_error("the part does not stand on one of its flat faces");

  std::vector<double> covered(faces.size(), 1);
  const Measurement stereo = from_surface(faces, cad, cloud, stands_on, pose, rigs, first, covered);

  std::vector<int> steps;
  for (int s = first; s < int(rigs[0].step.size()); s += argc > 4 ? 3 : 1) steps.push_back(s);
  std::vector<Vec3> on_table;
  for (const Vec3& x : model.corners) on_table.push_back(pose.inverse() * x);
  double tone = 1;
  const std::vector<Photo> photos = read_photos(argv[3], steps, read_corners(dir), on_table, rigs, tone);
  const Measurement outlines = from_outlines(faces, cad, photos, tone, pose, rigs);
  const Measurement edges = from_edges(faces, model, photos, tone, stands_on, pose, rigs, stereo);

  printf("dimension          CAD     measured            difference   faces tilted by   from      uncertainty from surface, cameras, scale and turntable\n");
  for (const Dimension& d : list_dimensions(faces)) {
    bool measured = report(d, faces, stereo, stands_on, "stereo");
    if (d.b < 0) measured |= report(d, faces, outlines, stands_on, "outline");
    measured |= report(d, faces, edges, stands_on, "edges");
    if (!measured)
      printf("%-13s %8.2f   not measured: points on only %.0f %% of the face\n", d.name.c_str(), d.nominal,
             100 * (d.b < 0 ? covered[d.a] : std::min(covered[d.a], covered[d.b])));
  }
  printf("+- is two standard deviations. * marks differences larger than that.\n");
}
