// A made-up rig for tests, like the real one: five cameras around a turntable.
#pragma once
#include <Eigen/Geometry>

#include "mv_inspect.hpp"

namespace mvi {

inline Pose pose(const Eigen::Matrix3d& R, const Vec3& t) {
  const Eigen::AngleAxisd a(R);
  const Vec3 r = a.angle() * a.axis();
  return {r[0], r[1], r[2], t[0], t[1], t[2]};
}

// The rig as designed: five cameras 900 mm from the turntable centre, 72 steps of exactly 5 degrees.
inline Rig ideal_rig() {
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

}  // namespace mvi
