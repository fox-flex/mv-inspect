// Dimensions of a part: the CAD model says which faces there are, the measured points say where they really are.
#pragma once
#include <functional>
#include <string>
#include <vector>

#include "align.hpp"

namespace mvi {

struct Face {
  bool round = false;                   // a cylinder, otherwise a plane
  Vec3 direction = Vec3::Zero();        // plane: outward normal; cylinder: axis
  Vec3 centre = Vec3::Zero();           // a point on the plane or on the axis
  double radius = 0;                    // cylinder only
  bool hole = false;                    // cylinder with the material outside
  std::vector<int> samples;             // the points that belong to it
};

// Flat and cylindrical faces of a CAD model, largest first, down to min_area (as a share of the whole surface).
std::vector<Face> find_faces(const Samples& cad, double min_area);

// Assigns measured points (in CAD coordinates) to faces. A point counts for a face if it is within reach of it, looks
// the same way, and no other face is closer than margin: near edges, stereo mixes both sides.
std::vector<std::vector<int>> assign_points(const Samples& measured, const Samples& cad, const std::vector<Face>& faces,
                                            double reach, double margin);

// Share of the measured points (in CAD coordinates) that lie deeper than this inside the part. They cannot be real. On
// shiny metal, for example, reflections look like points behind the surface.
double share_inside(const std::vector<Vec3>& points, const Samples& cad, double depth);

// Share of a CAD face that has a measured point within reach.
double coverage(const Face& face, const Samples& cad, const std::vector<Vec3>& points, double reach);

// Least squares fit of a face to measured points, starting from the CAD face. Unless told otherwise, points far off the
// bulk are left out. samples receives the indices of those that were used.
Face fit_face(const Face& start, const std::vector<Vec3>& points, bool drop_outliers = true);

// In how many of 36 directions around its axis a cylinder has points, and how long a CAD cylinder is.
int directions(const Face& cylinder, const std::vector<Vec3>& points);
double length(const Face& cylinder, const Samples& cad);

// Signed distance of a point to a face, positive outside the material, and the direction away from the material there.
double offset(const Face& face, const Vec3& point);
Vec3 outward(const Face& face, const Vec3& point);

// Uncertainty of the position of a fitted face that comes from its points: the spread of the mean offsets of cells of
// the given size, divided by the square root of their number. Single points would look far too exact, because
// neighbours share their error.
double position_uncertainty(const Face& fitted, const std::vector<Vec3>& points, double cell);

struct Dimension {
  std::string name;
  int a = -1, b = -1;  // faces: a distance between two planes, or b = -1 for a diameter
  double nominal = 0;
};
// All distances between parallel planes ("distance" if they face opposite ways, "step" if they face the same way), and all
// diameters.
std::vector<Dimension> list_dimensions(const std::vector<Face>& cad);
double value(const Dimension& d, const std::vector<Face>& faces, const std::vector<Face>& cad);

}  // namespace mvi
