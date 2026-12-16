// Edges and outlines on made-up photos, where every answer is known exactly.
#include <gtest/gtest.h>

#include <cmath>
#include <random>

#include "made_up_rig.hpp"
#include "outline.hpp"

using namespace mvi;

namespace {

using Rng = std::mt19937;

constexpr double kTone = 1.8;  // the made-up camera's tone curve
constexpr double kBlur = 1.3;  // px, sigma

// A blurred edge in light: 1 far on the bright side, 0 far on the dark side. off: px into the dark side.
double edge(double off) { return std::erfc(off / kBlur / std::sqrt(2)) / 2; }

// What the camera makes of light, as a brightness on the standard sRGB curve, and the value it stores for it.
double brightness(double light) { return std::pow(light, 1 / kTone); }
double stored(double b) { return 255 * (b <= 0.0031308 ? 12.92 * b : 1.055 * std::pow(b, 1 / 2.4) - 0.055); }

// A standing cylinder of 35 mm, bright before a dark background or the other way round: its diameter as measured with
// the right tone curve, and without one.
std::pair<double, double> measure_diameter(bool bright_part) {
  Rng rng(1);
  std::normal_distribution<double> noise(0, 1.5);
  Rig rig = ideal_rig();
  for (Lens& l : rig.lens) l = {14100, 320, 200, 0.3, 0.7};  // photos of 640 x 400 pixels are enough here
  Face truth;
  truth.round = true, truth.centre = {1, -0.5, 0}, truth.direction = Vec3(0.01, 0.005, 1).normalized(), truth.radius = 17.5;
  Face start = truth;
  start.centre += Vec3(0.15, 0.1, 0), start.radius += 0.2;
  std::vector<Profile> profiles;
  for (int c = 0; c < 3; ++c)
    for (int s = 0; s < 72; s += 6) {
      cv::Mat1b photo(400, 640);
      for (int v = 0; v < photo.rows; ++v)
        for (int u = 0; u < photo.cols; ++u) {
          const Line l = line_of_sight(rig, c, s, {u, v});
          const Vec3 n = l.direction().cross(truth.direction).normalized();
          const double off = (std::abs(n.dot(truth.centre - l.origin())) - truth.radius) * 14100 / 900;  // px outside
          const double light = 0.02 + 0.7 * edge(bright_part ? off : -off);
          photo(v, u) = cv::saturate_cast<uchar>(stored(brightness(light)) + noise(rng));
        }
      for (const Profile& p : outline(photo, rig, c, s, start, 10)) profiles.push_back(p);
    }
  const Touched t = fit_outline(rig, profiles, kTone, start);
  EXPECT_EQ(directions(t.face, t.points), 12);  // one for each step: after half a turn, left becomes right
  return {2 * t.face.radius, 2 * fit_outline(rig, profiles, 1, start).face.radius};
}

}  // namespace

TEST(LineOfSight, IsTheInverseOfProjection) {
  Rig rig = ideal_rig();
  rig.shake[2][7] = {0.4, -0.3};
  for (int c = 0; c < 5; ++c)
    for (const Eigen::Vector2d pixel : {Eigen::Vector2d(300, 200), Eigen::Vector2d(3100, 1900), Eigen::Vector2d(5800, 3700)}) {
      const Line l = line_of_sight(rig, c, 7, pixel);
      EXPECT_LT((project(rig, c, 7, l.pointAt(850)) - pixel).norm(), 1e-6);
    }
}

TEST(Outline, FindsTheToneCurveOnTheCheckerboard) {
  Rng rng(3);
  std::normal_distribution<double> noise(0, 0.3);
  std::uniform_real_distribution<double> size(2, 25);
  const double print = 0.04;  // mm: ink spreads, so black squares are too large
  std::vector<Profile> edges(3000);
  for (size_t i = 0; i < edges.size(); ++i) {
    Profile& p = edges[i];
    p.camera = int(i % 3), p.px_per_mm = size(rng);
    const double at = -print * p.px_per_mm + noise(rng);
    for (int k = 0; k < int(p.brightness.size()); ++k) p.brightness[k] = float(brightness(0.01 + 0.6 * edge((k - 56) * 0.25 - at)));
  }
  const ToneCurve curve = calibrate_tone(edges);
  printf("tone curve %.2f (true: %.2f), print %.3f mm (true: %.3f)\n", curve.tone, kTone, curve.print, print);
  EXPECT_NEAR(curve.tone, kTone, 0.05);
  EXPECT_NEAR(curve.print, print, 0.003);
  EXPECT_LT(curve.left_over, 0.05);
}

TEST(Outline, MeasuresADiameter) {
  for (const bool bright : {true, false}) {
    const auto [right, without] = measure_diameter(bright);
    printf("%s cylinder of 35 mm: %.4f mm, without the tone curve %.4f mm\n", bright ? "bright" : "dark", right, without);
    EXPECT_NEAR(right, 35, 0.005);
    EXPECT_GT(bright ? without - 35 : 35 - without, 0.03);  // bright things look too large, dark things too small
  }
}
