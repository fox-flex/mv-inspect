// Solves a scan: lenses, camera poses, turntable motion and points, in millimetres.
//
//   calibrate <folder> [rig.json of a scan with a textured part]
//
// The folder holds start.json, points.txt and obs.txt from tools/table_map.py. If tools/part_points.py has added
// part_obs.txt, the part's texture helps to solve the lenses, and every fifth of its points is kept out of the solve
// to check the result. A part without texture takes the lens of the top camera from another scan: the turntable alone
// does not determine it (docs/decisions.md, D4). Writes rig.json, points3d.txt (turntable) and part3d.txt (part), and
// rig_1.json to rig_6.json: the same solve, each time without a sixth of the points. How much they differ tells how
// certain the rig is.
#include <algorithm>
#include <cstdio>
#include <fstream>
#include <map>
#include <thread>

#include "mv_inspect.hpp"

using namespace mvi;

namespace {

constexpr double kSquare = 25.4;  // mm: the turntable's checkerboard has 1-inch squares
constexpr double kNoise = 0.4;    // px

using Track = std::vector<Observation>;  // one point in all its photos

double median(std::vector<double> v) {
  std::nth_element(v.begin(), v.begin() + v.size() / 2, v.end());
  return v[v.size() / 2];
}

std::vector<Observation> read_observations(const std::string& path) {
  std::vector<Observation> obs;
  std::ifstream in(path);
  int camera, step, point;
  double u, v;
  while (in >> camera >> step >> point >> u >> v) obs.push_back({camera - 1, step, point, {u, v}});
  return obs;
}

// Median distance between where the rig expects the turntable's points and where they are, per camera.
std::vector<double> typical_error(const Rig& rig, const std::vector<Vec3>& points, size_t n_table,
                                  const std::vector<Observation>& obs) {
  std::vector<std::vector<double>> e(rig.camera.size());
  for (const Observation& o : obs)
    if (o.point < int(n_table)) e[o.camera].push_back((project(rig, o.camera, o.step, points[o.point]) - o.pixel).norm());
  std::vector<double> out;
  for (const std::vector<double>& v : e) out.push_back(median(v));
  return out;
}

double worst_error(const Rig& rig, const Track& track, const Vec3& x) {
  double e = 0;
  for (const Observation& o : track) e = std::max(e, (project(rig, o.camera, o.step, x) - o.pixel).norm());
  return e;
}

// Points on the part, each located twice: from one camera alone and from the next one alone. If the rig is right,
// the two positions agree, also high above the turntable.
void check_cameras_against_each_other(const Rig& rig, const std::vector<Track>& tracks) {
  for (int c = 0; c + 1 < int(rig.camera.size()); ++c) {
    std::vector<double> height, radius;
    for (const Track& track : tracks) {
      Track a, b;
      for (const Observation& o : track) {
        if (o.camera == c) a.push_back(o);
        if (o.camera == c + 1) b.push_back(o);
      }
      if (a.size() < 4 || b.size() < 4) continue;
      const Vec3 x = triangulate(rig, a), y = triangulate(rig, b);
      if (worst_error(rig, a, x) > 2.5 || worst_error(rig, b, y) > 2.5) continue;  // mismatched photos
      radius.push_back(x.head<2>().norm() - y.head<2>().norm());
      if (x[2] > 25) height.push_back((x[2] - y[2]) / y[2] * 100);
    }
    if (height.size() > 5)
      printf("  cameras %d and %d: heights differ by %+.2f %%, distances from the axis by %+.3f mm (%zu points)\n",
             c + 1, c + 2, median(height), median(radius), radius.size());
  }
}

}  // namespace

int main(int argc, char** argv) {
  if (argc < 2) {
    fprintf(stderr, "usage: calibrate <folder> [rig.json of a scan with a textured part]\n");
    return 1;
  }
  const std::string dir = std::string(argv[1]) + "/";
  Rig rig = load_rig(dir + "start.json");
  std::vector<Vec3> points;
  std::vector<int> corners;
  std::ifstream in(dir + "points.txt");
  double id, x, y, corner;
  while (in >> id >> x >> y >> corner) {
    if (corner) corners.push_back(int(points.size()));
    points.push_back({x, y, 0});
  }
  const size_t n_table = points.size();
  std::vector<Observation> obs = read_observations(dir + "obs.txt");
  const std::vector<double> before = typical_error(rig, points, n_table, obs);

  Priors priors;
  if (argc > 2) {
    rig.lens.back() = load_rig(argv[2]).lens.back();
    priors.last_lens_known = true;
  }
  BundleResult result = bundle_adjust(rig, points, n_table, obs, kNoise, priors);

  // With this rig the part's points can be located, and then everything is solved once more together.
  std::map<int, Track> tracks;
  for (const Observation& o : read_observations(dir + "part_obs.txt")) tracks[o.point].push_back(o);
  std::vector<Track> held_out;
  for (auto& [n, track] : tracks) {
    if (n % 5 == 0) {
      held_out.push_back(track);
      continue;
    }
    const Vec3 p = triangulate(rig, track);
    if (worst_error(rig, track, p) > 30) continue;  // different points chained by mistake
    for (Observation& o : track) {
      o.point = int(points.size());
      obs.push_back(o);
    }
    points.push_back(p);
  }
  if (!tracks.empty()) result = bundle_adjust(rig, points, n_table, obs, kNoise, priors);

  const auto board_of = [&](const std::vector<Vec3>& points, int without = -1) {
    std::vector<Vec3> p;
    for (int i : corners)
      if (i % 6 != without) p.push_back(points[i]);
    return fit_checkerboard(p);
  };
  rescale(rig, points, kSquare / board_of(points).square);
  const Checkerboard board = board_of(points);
  std::vector<std::jthread> solvers;
  for (int k = 0; k < 6; ++k)
    solvers.emplace_back([&, k] {
      Rig other = rig;
      std::vector<Vec3> other_points = points;
      std::vector<Observation> most = obs;
      std::erase_if(most, [&](const Observation& o) { return o.point % 6 == k; });
      bundle_adjust(other, other_points, n_table, most, kNoise, priors, 2);
      rescale(other, other_points, kSquare / board_of(other_points, k).square);
      save_rig(dir + "rig_" + std::to_string(k + 1) + ".json", other);
    });
  solvers.clear();  // wait for all six

  printf("%zu observations, %d outliers, %s\n", obs.size(), result.outliers,
         result.converged ? "converged" : "NOT CONVERGED");
  const std::vector<double> after = typical_error(rig, points, n_table, obs);
  for (int c = 0; c < int(rig.camera.size()); ++c) {
    const Lens& l = rig.lens[c];
    printf("  camera %d: typical error %.0f px before, %.2f px after; f %.0f px, centre (%.0f, %.0f), k1 %.3f, k2 %.2f\n",
           c + 1, before[c], after[c], l[0], l[1], l[2], l[3], l[4]);
  }
  printf("scale: %d of %zu checkerboard corners on a grid of %.1f mm, off by %.2f mm (std per axis)\n", board.corners,
         corners.size(), kSquare, board.spread);
  printf("  the print is %.2f %% too long in one direction and as much too short in the other\n", 100 * board.stretch);

  if (!held_out.empty()) {
    printf("check with %zu points on the part that were not used:\n", held_out.size());
    check_cameras_against_each_other(rig, held_out);
    // The narrow band keeps out reflections: on metal they look like points a little behind the surface.
    std::vector<Plane> faces = find_planes({points.begin() + n_table, points.end()}, 0.1, 200);
    while (!faces.empty()) {  // largest first, each face used once
      const Plane a = faces.front();
      faces.erase(faces.begin());
      const auto b = std::find_if(faces.begin(), faces.end(), [&](const Plane& f) { return thickness(a, f) > 0; });
      if (b == faces.end()) continue;
      printf("  opposite flat faces %.2f mm apart (%d and %d points)\n", thickness(a, *b), a.points, b->points);
      faces.erase(b);
    }
  }

  save_rig(dir + "rig.json", rig);
  std::ofstream table(dir + "points3d.txt"), part(dir + "part3d.txt");
  for (size_t i = 0; i < points.size(); ++i) (i < n_table ? table : part) << points[i].transpose() << "\n";
}
