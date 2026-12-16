// Measuring a made-up part, a tube with a flange, whose sizes are known exactly.
#include "features.hpp"

#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>
#include <random>

using namespace mvi;

namespace {

// Flange: diameter 40, 8 mm high. Tube on top of it: diameter 24, up to 20 mm. Hole through both: diameter 10.
// Sampled evenly, with exact normals.
Samples flanged_tube(int count) {
  std::mt19937 rng(0);
  std::uniform_real_distribution<double> u(0, 1);
  struct Part { bool round; double r0, r1, z0, z1; int side; };  // side: +1 outwards or up, -1 inwards or down
  const std::vector<Part> parts = {{true, 20, 20, 0, 8, 1}, {true, 12, 12, 8, 20, 1}, {true, 5, 5, 0, 20, -1},
                                   {false, 5, 20, 0, 0, -1}, {false, 12, 20, 8, 8, 1}, {false, 5, 12, 20, 20, 1}};
  std::vector<double> area;
  for (const Part& p : parts)
    area.push_back(p.round ? 2 * M_PI * p.r0 * (p.z1 - p.z0) : M_PI * (p.r1 * p.r1 - p.r0 * p.r0));
  std::discrete_distribution<int> which(area.begin(), area.end());
  Samples s;
  for (int i = 0; i < count; ++i) {
    const Part& p = parts[which(rng)];
    const double a = 2 * M_PI * u(rng), r = std::sqrt(p.r0 * p.r0 + u(rng) * (p.r1 * p.r1 - p.r0 * p.r0));
    s.points.push_back({r * std::cos(a), r * std::sin(a), p.z0 + u(rng) * (p.z1 - p.z0)});
    s.normals.push_back(p.round ? Vec3(p.side * std::cos(a), p.side * std::sin(a), 0) : Vec3(0, 0, p.side));
  }
  return s;
}

// What stereo would make of it: neighbouring points share their error (waves of a few millimetres, 0.03 mm high), and
// some points lie behind the surface, as reflections do.
Samples measure(const Samples& cad, std::mt19937& rng) {
  std::normal_distribution<double> n(0, 1);
  std::uniform_real_distribution<double> u(0, 1);
  std::vector<std::pair<Vec3, double>> waves;
  for (int i = 0; i < 40; ++i) waves.push_back({Vec3(n(rng), n(rng), n(rng)) * 1.5, 2 * M_PI * u(rng)});
  Samples s;
  for (size_t i = 0; i < cad.points.size(); i += 3) {
    double e = 0.02 * n(rng);
    for (const auto& [k, phase] : waves) e += 0.03 * std::sqrt(2. / 40) * std::cos(k.dot(cad.points[i]) + phase);
    if (u(rng) < 0.05) e -= 0.3 * u(rng);
    s.points.push_back(cad.points[i] + e * cad.normals[i]);
    s.normals.push_back(cad.normals[i]);
  }
  return s;
}

}  // namespace

TEST(Features, FindsTheFacesOfACadModel) {
  const std::vector<Face> faces = find_faces(flanged_tube(100000), 0.02);
  std::vector<double> nominal;
  for (const Dimension& d : list_dimensions(faces)) nominal.push_back(d.nominal), printf("%s %.3f\n", d.name.c_str(), d.nominal);
  ASSERT_EQ(nominal.size(), 6u);
  const double truth[] = {40, 24, 20, 12, 10, 8};  // 12: the step from the flange to the tube's end
  for (int i = 0; i < 6; ++i) EXPECT_NEAR(nominal[i], truth[i], 0.005);
}

TEST(Features, MeasuresWithAnHonestUncertainty) {
  const Samples cad = flanged_tube(100000);
  const std::vector<Face> faces = find_faces(cad, 0.02);
  const std::vector<Dimension> dims = list_dimensions(faces);
  int within = 0, total = 0;
  std::mt19937 rng(5);
  std::vector<double> worst(dims.size()), typical(dims.size());
  constexpr int kRuns = 40;
  for (int run = 0; run < kRuns; ++run) {
    const Samples measured = measure(cad, rng);
    const auto of_face = assign_points(measured, cad, faces, 0.5, 0.8);
    std::vector<Face> fitted;
    std::vector<double> u;
    for (size_t f = 0; f < faces.size(); ++f) {
      std::vector<Vec3> points;
      for (int i : of_face[f]) points.push_back(measured.points[i]);
      fitted.push_back(fit_face(faces[f], points));
      u.push_back(position_uncertainty(fitted[f], points, 5));
    }
    for (size_t k = 0; k < dims.size(); ++k) {
      const Dimension& d = dims[k];
      const double error = value(d, fitted, faces) - d.nominal;
      const double sigma = d.b < 0 ? 2 * u[d.a] : std::hypot(u[d.a], u[d.b]);
      worst[k] = std::max(worst[k], std::abs(error));
      typical[k] += sigma / kRuns;
      within += std::abs(error) < 2 * sigma;
      ++total;
    }
  }
  for (size_t k = 0; k < dims.size(); ++k)
    printf("%-13s %6.2f mm: worst error of %d runs %.3f mm, stated uncertainty (2 sigma) %.3f mm\n", dims[k].name.c_str(),
           dims[k].nominal, kRuns, worst[k], 2 * typical[k]);
  printf("%d of %d errors are within the stated uncertainty\n", within, total);
  for (double w : worst) EXPECT_LT(w, 0.05);
  EXPECT_GT(within, 0.92 * total);  // about 95 % for a good estimate
}
