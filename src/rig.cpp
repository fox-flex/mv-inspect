#include <fstream>
#include <nlohmann/json.hpp>
#include <stdexcept>

#include "mv_inspect.hpp"

namespace mvi {
namespace {

Eigen::Isometry3d isometry(const Pose& p) {
  const Vec3 r(p[0], p[1], p[2]);
  return Eigen::Translation3d(p[3], p[4], p[5]) * Eigen::AngleAxisd(r.norm(), r.norm() > 0 ? Vec3(r.normalized()) : Vec3::UnitZ());
}

}  // namespace

Line line_of_sight(const Rig& rig, int c, int s, const Eigen::Vector2d& pixel) {
  const Lens& l = rig.lens[c];
  const Eigen::Vector2d bent((pixel[0] - l[1] - rig.shake[c][s][0]) / l[0], (pixel[1] - l[2] - rig.shake[c][s][1]) / l[0]);
  Eigen::Vector2d straight = bent;
  for (int i = 0; i < 10; ++i) {  // take the lens distortion off
    const double r2 = straight.squaredNorm();
    straight = bent / (1 + r2 * (l[3] + r2 * l[4]));
  }
  const Eigen::Isometry3d back = (isometry(rig.camera[c]) * isometry(rig.step[s])).inverse();
  return {back.translation(), (back.linear() * straight.homogeneous()).normalized()};
}

Rig load_rig(const std::string& path) {
  std::ifstream in(path);
  if (!in) throw std::runtime_error("cannot read " + path);
  const nlohmann::json j = nlohmann::json::parse(in);
  return {j.at("lens"), j.at("camera"), j.at("step"), j.at("shake")};
}

void save_rig(const std::string& path, const Rig& rig) {
  std::ofstream(path) << nlohmann::json{
      {"lens", rig.lens}, {"camera", rig.camera}, {"step", rig.step}, {"shake", rig.shake}};
}

void rescale(Rig& rig, std::vector<Vec3>& points, double factor) {
  for (auto* poses : {&rig.camera, &rig.step})
    for (Pose& p : *poses)
      for (int i = 3; i < 6; ++i) p[i] *= factor;
  for (Vec3& p : points) p *= factor;
}

}  // namespace mvi
