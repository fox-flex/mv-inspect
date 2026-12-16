// Lines a measured part up with its CAD model.
#pragma once
#include <Eigen/Geometry>
#include <string>
#include <vector>

#include "mv_inspect.hpp"

namespace mvi {

struct Samples {  // points on a surface with their outward directions
  std::vector<Vec3> points, normals;
};

using Triangle = std::array<Vec3, 3>;  // corners, counter-clockwise seen from outside
std::vector<Triangle> read_stl(const std::string& path);  // binary STL

// Evenly spread points on the surface of a binary STL file.
Samples sample_stl(const std::string& path, int count);

struct Alignment {
  Eigen::Isometry3d cad_from_part = Eigen::Isometry3d::Identity();
  double fit = 0;  // share of the measured points within 0.3 mm of the CAD surface
};

// The part stands on the turntable (z = 0, z up), but which way up and how it is turned is not known. So it is tried
// standing on each of the CAD model's six sides, turned in steps of 10 degrees, and the best start is refined.
Alignment align_to_cad(const std::vector<Vec3>& part, const Samples& cad);

}  // namespace mvi
