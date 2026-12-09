#include <fstream>
#include <nlohmann/json.hpp>
#include <stdexcept>

#include "mv_inspect.hpp"

namespace mvi {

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
