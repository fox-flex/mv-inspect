// Lining up a measured part with its CAD model, on a made-up part whose position is known exactly.
#include "align.hpp"

#include <gtest/gtest.h>

#include <algorithm>
#include <cstdint>
#include <fstream>
#include <random>

using namespace mvi;

namespace {

// An L-shaped bracket without any symmetry, as an STL file: two blocks, 30 x 12 x 6 mm and 8 x 12 x 15 mm.
std::string write_bracket() {
  std::vector<std::array<Vec3, 3>> triangles;
  const auto block = [&](const Vec3& lo, const Vec3& hi) {
    for (int axis = 0; axis < 3; ++axis)
      for (const bool high : {false, true}) {
        const int u = (axis + 1) % 3, v = (axis + 2) % 3;
        std::array<Vec3, 4> c;
        for (int k = 0; k < 4; ++k) {
          c[k][axis] = high ? hi[axis] : lo[axis];
          c[k][u] = k == 1 || k == 2 ? hi[u] : lo[u];
          c[k][v] = k >= 2 ? hi[v] : lo[v];
        }
        if (!high) std::swap(c[1], c[3]);  // keep the normals pointing out
        triangles.push_back({c[0], c[1], c[2]});
        triangles.push_back({c[0], c[2], c[3]});
      }
  };
  block({0, 0, 0}, {30, 12, 6});
  block({2, 0, 6}, {10, 12, 21});
  const std::string path = testing::TempDir() + "bracket.stl";
  std::ofstream out(path, std::ios::binary);
  const std::string header(80, ' ');
  const uint32_t n = uint32_t(triangles.size());
  out << header;
  out.write(reinterpret_cast<const char*>(&n), 4);
  for (const auto& t : triangles) {
    float v[12] = {};
    for (int k = 0; k < 9; ++k) v[3 + k] = float(t[k / 3][k % 3]);
    out.write(reinterpret_cast<const char*>(v), 48);
    out.write("\0\0", 2);
  }
  return path;
}

}  // namespace

TEST(Align, FindsHowThePartStandsOnTheTurntable) {
  const Samples cad = sample_stl(write_bracket(), 200000);
  std::mt19937 rng(3);
  std::normal_distribution<double> noise(0, 0.05);
  for (const Vec3 up : {Vec3(0, 0, 1), Vec3(1, 0, 0), Vec3(0, -1, 0)}) {
    // Lay the part on one of its sides, turn it by an odd angle, tilt it a little and push it off the centre.
    Eigen::Isometry3d part_from_cad = Eigen::Isometry3d::Identity();
    part_from_cad.rotate(Eigen::AngleAxisd(0.015, Vec3(1, 2, 0).normalized()));
    part_from_cad.rotate(Eigen::AngleAxisd(2.4, Vec3::UnitZ()));
    part_from_cad.rotate(Eigen::Quaterniond::FromTwoVectors(up, Vec3::UnitZ()));
    double lowest = 1e9;
    for (const Vec3& p : cad.points) lowest = std::min(lowest, (part_from_cad * p)[2]);
    part_from_cad.pretranslate(Vec3(3, -4, -lowest));
    // Measured: everything but the underside, with noise.
    std::vector<Vec3> part;
    for (size_t i = 0; i < cad.points.size(); i += 4) {
      const Vec3 p = part_from_cad * cad.points[i];
      if ((part_from_cad.linear() * cad.normals[i])[2] < -0.7 && p[2] < 1) continue;
      part.push_back(p + Vec3(noise(rng), noise(rng), noise(rng)));
    }
    const Alignment a = align_to_cad(part, cad);
    double worst = 0;
    for (size_t i = 0; i < cad.points.size(); i += 100)
      worst = std::max(worst, (a.cad_from_part * part_from_cad * cad.points[i] - cad.points[i]).norm());
    printf("standing with CAD direction (%.0f %.0f %.0f) up: worst point off by %.4f mm, fit %.3f\n", up[0], up[1], up[2],
           worst, a.fit);
    EXPECT_LT(worst, 0.02);
    EXPECT_GT(a.fit, 0.99);
  }
}
