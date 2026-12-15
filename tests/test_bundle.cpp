// Bundle adjustment and triangulation on a made-up rig, where every answer is known exactly.
#include <gtest/gtest.h>

#include <Eigen/Geometry>
#include <algorithm>
#include <random>

#include "mv_inspect.hpp"

using namespace mvi;

namespace {

using Rng = std::mt19937;

Pose pose(const Eigen::Matrix3d& R, const Vec3& t) {
  const Eigen::AngleAxisd a(R);
  const Vec3 r = a.angle() * a.axis();
  return {r[0], r[1], r[2], t[0], t[1], t[2]};
}

// The rig as designed: five cameras 900 mm from the turntable centre, 72 steps of exactly 5 degrees.
Rig ideal_rig() {
  Rig rig;
  for (const double height_deg : {10, 31, 51, 71, 88}) {
    const double h = height_deg * M_PI / 180;
    const Vec3 eye(900 * std::cos(h), 0, 900 * std::sin(h)), z = -eye.normalized();
    const Vec3 x = z.cross(Vec3::UnitZ()).normalized();
    Eigen::Matrix3d R;
    R << x.transpose(), z.cross(x).transpose(), z.transpose();
    rig.camera.push_back(pose(R, -R * eye));
    rig.lens.push_back({14100, 2999.5, 1999.5, 0.35, 0});
    rig.shake.emplace_back(72, Shake{0, 0});
  }
  for (int s = 0; s < 72; ++s)
    rig.step.push_back({0, 0, s * 5 * M_PI / 180 - (s > 36 ? 2 * M_PI : 0), 0, 0, 0});
  return rig;
}

// The rig as built, about as far from the design as the real one is from MOADv2's poses: every lens, camera and
// step is a little off, the table turns about another axis, and the cameras shake.
Rig built_rig(Rng& rng) {
  std::normal_distribution<double> n(0, 1);
  const auto vec = [&](double sigma) { return Vec3(sigma * n(rng), sigma * n(rng), sigma * n(rng)); };
  Rig rig = ideal_rig();
  for (Lens& l : rig.lens)
    l = {13800 + 20 * n(rng), l[1] + 40 * n(rng), l[2] + 40 * n(rng), 0.3 + 0.01 * n(rng), 0.7 + 0.2 * n(rng)};
  for (Pose& p : rig.camera) {
    const Vec3 r = vec(0.003), t = vec(3);
    for (int i = 0; i < 3; ++i) p[i] += r[i], p[3 + i] += t[i];
  }
  const Vec3 axis(2.5, -1, 0);
  for (size_t s = 1; s < rig.step.size(); ++s) {
    Pose& p = rig.step[s];
    const Eigen::Matrix3d R = Eigen::AngleAxisd(p[2], Vec3::UnitZ()).toRotationMatrix();
    const Vec3 r = vec(0.0005), t = axis - R * axis + vec(0.1);
    for (int i = 0; i < 3; ++i) p[i] += r[i], p[3 + i] = t[i];
  }
  for (auto& camera : rig.shake)
    for (Shake& s : camera) s = {0.2 * n(rng), 0.2 * n(rng)};
  return rig;
}

// The true pixel of a point. Unlike the solver's camera model, the lenses are not perfectly centred.
Eigen::Vector2d see(const Rig& rig, int camera, int step, const Vec3& point) {
  const double p1[] = {-3e-4, 6e-4, 5e-4, -4e-4, 7e-4}, p2[] = {6e-4, -4e-4, 3e-4, 5e-4, -6e-4};
  const Eigen::Vector2d uv = project(rig, camera, step, point);
  const Lens& l = rig.lens[camera];
  const double x = (uv[0] - l[1]) / l[0], y = (uv[1] - l[2]) / l[0], r2 = x * x + y * y;
  return uv + l[0] * Eigen::Vector2d(2 * p1[camera] * x * y + p2[camera] * (r2 + 2 * x * x),
                                     p1[camera] * (r2 + 2 * y * y) + 2 * p2[camera] * x * y);
}

std::vector<Vec3> table_points(Rng& rng, int n) {  // flat to 0.1 mm, outside the part's place
  std::uniform_real_distribution<double> area(45. * 45, 295. * 295), turn(0, 2 * M_PI);
  std::normal_distribution<double> height(0, 0.1);
  std::vector<Vec3> points(n);
  for (Vec3& p : points) {
    const double r = std::sqrt(area(rng)), a = turn(rng);
    p = {r * std::cos(a), r * std::sin(a), height(rng)};
  }
  return points;
}

std::vector<Vec3> part_points(Rng& rng, int n) {  // up to 50 mm above the table
  std::uniform_real_distribution<double> side(-10, 10), height(0, 50);
  std::vector<Vec3> points(n);
  for (Vec3& p : points) p = {side(rng), side(rng), height(rng)};
  return points;
}

// Where the points are found in the photos. As on the real photos, camera 1 is less exact than the others, a
// point is found slightly beside its true place in all photos of the same camera, and 2 % are plainly wrong.
std::vector<Observation> find_points(const Rig& rig, const std::vector<Vec3>& points, Rng& rng) {
  std::normal_distribution<double> n(0, 1);
  std::uniform_real_distribution<double> uniform(0, 1);
  std::vector<Observation> obs;
  for (int c = 0; c < 5; ++c)
    for (int i = 0; i < int(points.size()); ++i) {
      const double noise = c == 0 ? 0.5 : 0.15, seen = c == 0 ? 0.15 : 0.6;
      const Eigen::Vector2d beside = (c == 0 ? 0.3 : 0.1) * Eigen::Vector2d(n(rng), n(rng));
      for (int s = 0; s < 72; ++s) {
        Eigen::Vector2d uv = see(rig, c, s, points[i]);
        if (uv[0] < 70 || uv[1] < 70 || uv[0] > 5930 || uv[1] > 3930 || uniform(rng) > seen) continue;
        uv += beside + noise * Eigen::Vector2d(n(rng), n(rng));
        if (uniform(rng) < 0.02) uv += 4 * Eigen::Vector2d(n(rng), n(rng));
        obs.push_back({c, s, i, uv});
      }
    }
  return obs;
}

// Error of the solved rig for new points on the part, in pixels and per camera (95 % of the photos are better).
// The solved scene is first laid over the true one using the turntable, because its position and scale are free.
std::array<double, 5> error_at_part(const Rig& truth, const std::vector<Vec3>& table, const Rig& solved,
                                    const std::vector<Vec3>& solved_table, int first, int stride, Rng& rng) {
  Eigen::Matrix3Xd from(3, table.size()), to(3, table.size());
  for (size_t i = 0; i < table.size(); ++i) from.col(i) = table[i], to.col(i) = solved_table[i];
  const Eigen::Affine3d align(Eigen::umeyama(from, to, true));
  const std::vector<Vec3> part = part_points(rng, 50);
  std::array<double, 5> worst;
  for (int c = 0; c < 5; ++c) {
    std::vector<double> e;
    for (int s = first; s < 72; s += stride)
      for (const Vec3& p : part) e.push_back((project(solved, c, s, align * p) - see(truth, c, s, p)).norm());
    std::sort(e.begin(), e.end());
    worst[c] = e[e.size() * 95 / 100];
  }
  return worst;
}

// Solve the made-up rig from the design, with some points on the part or none, and with all steps or some.
std::array<double, 5> solve(int n_part, int first = 0, int stride = 1) {
  Rng rng(2);
  const Rig truth = built_rig(rng);
  const std::vector<Vec3> table = table_points(rng, 1200);
  std::vector<Vec3> all = table;
  for (const Vec3& p : part_points(rng, n_part)) all.push_back(p);
  std::vector<Observation> obs = find_points(truth, all, rng);
  std::erase_if(obs, [&](const Observation& o) { return o.step % stride != first; });

  Rig rig = ideal_rig();
  std::vector<Vec3> points = all;
  for (size_t i = 0; i < points.size(); ++i) points[i][2] = i < table.size() ? 0 : 25;
  const auto before = error_at_part(truth, table, rig, points, first, stride, rng);
  const BundleResult r = bundle_adjust(rig, points, table.size(), obs, 0.4);
  const auto after = error_at_part(truth, table, rig, points, first, stride, rng);
  EXPECT_TRUE(r.converged);
  printf("%zu observations, %d outliers left out, rms %.2f px\n", obs.size(), r.outliers, r.rms);
  printf("error at the part, cameras 1 to 5: before");
  for (double e : before) printf(" %.0f", e);
  printf(" px, after");
  for (double e : after) printf(" %.2f", e);
  printf(" px\n");
  return after;
}

}  // namespace

TEST(Triangulate, PerfectPixelsGiveThePerfectPoint) {
  Rng rng(1);
  const Rig rig = built_rig(rng);
  for (const Vec3& p : part_points(rng, 20)) {
    std::vector<Observation> views;
    for (int c = 0; c < 5; ++c)
      for (int s : {0, 20, 50}) views.push_back({c, s, 0, project(rig, c, s, p)});
    EXPECT_LT((triangulate(rig, views) - p).norm(), 1e-6);
  }
}

TEST(Rig, SurvivesSavingAndLoading) {
  Rng rng(1);
  const Rig rig = built_rig(rng);
  const std::string path = testing::TempDir() + "rig.json";
  save_rig(path, rig);
  const Rig same = load_rig(path);
  const Vec3 p(12, -7, 30);
  for (int c = 0; c < 5; ++c)
    for (int s = 0; s < 72; ++s) EXPECT_LT((project(same, c, s, p) - project(rig, c, s, p)).norm(), 1e-6);
}

// One pixel is about 0.06 mm on the part.
TEST(Bundle, TurntableAloneIsEnoughForAllButTheTopCamera) {
  const auto error = solve(0);
  for (int c = 0; c < 4; ++c) EXPECT_LT(error[c], 0.5) << "camera " << c + 1;
  EXPECT_GT(error[4], 0.5) << "the limit described in docs/decisions.md (D4) is gone: update it";
}

TEST(Bundle, PointsOnThePartFixTheTopCameraToo) {
  const auto error = solve(300);
  for (int c = 0; c < 5; ++c) EXPECT_LT(error[c], 0.5) << "camera " << c + 1;
}

TEST(Bundle, WorksWithAThirdOfThePhotos) {  // one of the groups of tools/repeat.py, without the first step
  const auto error = solve(300, 1, 3);
  for (int c = 0; c < 5; ++c) EXPECT_LT(error[c], 0.5) << "camera " << c + 1;
}
