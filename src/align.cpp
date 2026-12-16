#include "align.hpp"

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <fstream>
#include <random>
#include <stdexcept>
#include <surface_align.hpp>  // ICP from https://github.com/fox-flex/surface-align

namespace mvi {
namespace {

// surface-align works in metres and is tuned for 0.3 mm of noise. Ours is ten times lower, so it gets everything ten
// times larger: 1 mm here is 0.01 there.
constexpr double kUnit = 0.01;

sa::Points convert(const std::vector<Vec3>& points, double factor) {
  sa::Points out;
  for (const Vec3& p : points) out.push_back((p * factor).cast<float>());
  return out;
}

std::vector<Vec3> pick(const std::vector<Vec3>& points, size_t count) {
  std::vector<Vec3> out;
  std::mt19937 rng(0);
  std::sample(points.begin(), points.end(), std::back_inserter(out), count, rng);
  return out;
}

}  // namespace

std::vector<Triangle> read_stl(const std::string& path) {
  std::ifstream in(path, std::ios::binary);
  char header[80];
  uint32_t n = 0;
  if (!in.read(header, 80) || !in.read(reinterpret_cast<char*>(&n), 4)) throw std::runtime_error("cannot read " + path);
  std::vector<Triangle> triangles(n);
  for (Triangle& t : triangles) {
    char record[50];  // normal, three corners, two spare bytes
    if (!in.read(record, 50)) throw std::runtime_error(path + " is not a binary STL file");
    float v[12];
    std::memcpy(v, record, 48);
    for (int k = 0; k < 3; ++k) t[k] = Vec3(v[3 + 3 * k], v[4 + 3 * k], v[5 + 3 * k]);
  }
  return triangles;
}

Samples sample_stl(const std::string& path, int count) {
  const std::vector<Triangle> triangles = read_stl(path);
  std::vector<double> area;
  for (const auto& [a, b, c] : triangles) area.push_back((b - a).cross(c - a).norm() / 2);
  Samples s;
  std::mt19937 rng(0);
  std::discrete_distribution<uint32_t> triangle(area.begin(), area.end());
  std::uniform_real_distribution<double> uniform(0, 1);
  for (int i = 0; i < count; ++i) {
    const auto& [a, b, c] = triangles[triangle(rng)];
    const double u = std::sqrt(uniform(rng)), v = uniform(rng);
    s.points.push_back((1 - u) * a + u * (1 - v) * b + u * v * c);
    s.normals.push_back((b - a).cross(c - a).normalized());
  }
  return s;
}

Alignment align_to_cad(const std::vector<Vec3>& part, const Samples& cad) {
  sa::Reference reference;
  reference.build(convert(cad.points, kUnit), convert(cad.normals, 1));

  const auto box = [](const std::vector<Vec3>& points) {
    Eigen::AlignedBox3d b;
    for (const Vec3& p : points) b.extend(p);
    return b;
  };
  const Eigen::AlignedBox3d part_box = box(pick(part, 20000));
  const sa::Points few = convert(pick(part, 1500), kUnit), many = convert(pick(part, 40000), kUnit);

  // Rotations that turn the part's z axis to each of the CAD model's six axis directions.
  std::vector<Eigen::Matrix3d> up;
  for (int axis = 0; axis < 3; ++axis)
    for (const double sign : {1., -1.})
      up.push_back(Eigen::Quaterniond::FromTwoVectors(Vec3::UnitZ(), sign * Vec3::Unit(axis)).toRotationMatrix());

  sa::IcpParams coarse, fine;
  coarse.max_dist = {float(3 * kUnit), float(1 * kUnit)};
  coarse.max_iter = 15;
  fine.max_dist = {float(1 * kUnit), float(0.5 * kUnit), float(0.3 * kUnit)};
  fine.max_iter = 50;

  sa::IcpResult best;
  for (const Eigen::Matrix3d& R0 : up)
    for (int turn = 0; turn < 360; turn += 10) {
      Eigen::Isometry3d start = Eigen::Isometry3d::Identity();
      start.linear() = R0 * Eigen::AngleAxisd(turn * M_PI / 180, Vec3::UnitZ()).toRotationMatrix();
      // Seen from the part: the CAD model stands on the turntable and is centred over the measured points.
      std::vector<Vec3> standing;
      for (const Vec3& p : pick(cad.points, 2000)) standing.push_back(start.linear().transpose() * p);
      const Eigen::AlignedBox3d cad_box = box(standing);
      Vec3 shift = cad_box.center() - part_box.center();
      shift[2] = cad_box.min()[2];
      start.translation() = start.linear() * shift * kUnit;
      const sa::IcpResult r = sa::icp(reference, few, start, coarse);
      if (r.inlier_ratio - r.rmse / kUnit > best.inlier_ratio - best.rmse / kUnit) best = r;
    }
  best = sa::icp(reference, many, best.T, fine);

  Alignment result;
  result.cad_from_part = best.T;
  result.cad_from_part.translation() /= kUnit;
  result.fit = best.inlier_ratio;
  return result;
}

}  // namespace mvi
