// mv-inspect: cameras, turntable and 3D points from photos of a part on a turntable.
// Units: mm, radians, pixels (a whole number is the centre of a pixel, as in OpenCV).
#pragma once
#include <Eigen/Core>
#include <Eigen/Geometry>
#include <array>
#include <string>
#include <vector>

namespace mvi {

using Vec3 = Eigen::Vector3d;
using Pose = std::array<double, 6>;   // rotation vector, then translation: x -> R x + t
using Lens = std::array<double, 5>;   // f, cx, cy, radial distortion k1, k2
using Shake = std::array<double, 2>;  // pixels

// Five fixed cameras look at a turntable that is turned step by step. The world is the turntable's surface at
// step 0, with z up. A point on the turntable goes through step[s], then camera[c], then lens[c] to its pixel.
// The cameras are not perfectly still: from photo to photo the whole image shifts by a fraction of a pixel.
struct Rig {
  std::vector<Lens> lens;
  std::vector<Pose> camera;               // from lowest to highest, the last one looks straight down
  std::vector<Pose> step;                 // step[0] stays the identity
  std::vector<std::vector<Shake>> shake;  // [camera][step]
};

struct Observation {  // where a point is seen in a photo
  int camera, step, point;
  Eigen::Vector2d pixel;
};

Rig load_rig(const std::string& path);  // JSON with the same names
void save_rig(const std::string& path, const Rig& rig);

Eigen::Vector2d project(const Rig& rig, int camera, int step, const Vec3& point);

// The inverse: all points on the turntable that this pixel may show. The line starts at the camera.
using Line = Eigen::ParametrizedLine<double, 3>;
Line line_of_sight(const Rig& rig, int camera, int step, const Eigen::Vector2d& pixel);

// ---------- solving (src/bundle.cpp) ----------

// How far the start values may be off (standard deviations). They matter only where the photos say little.
struct Priors {
  bool last_lens_known = false;  // keep the last camera's lens as given, for example from another scan
  double f = 0.02;       // relative: MOADv2's own focal lengths for these lenses differ by 1.7 %
  double same_f = 5;     // px, focal length of the last camera against the mean of the others
  double centre = 100;   // px, for cx and cy
  double k1 = 0.1, k2 = 1;
  double shake = 0.3;    // px
  double flat = 0.5;     // mm, height of points on the turntable's surface
  double loose = 10;     // mm, for all else: only stops the whole scene from drifting; the scale is set later
};

struct BundleResult {
  double rms = 0;     // px per axis, over the observations that were kept
  int outliers = 0;   // observations left out in the end
  bool converged = false;
};

// Bundle adjustment: finds the lenses, camera poses, turntable motion and point positions that together explain
// all observations best. Rig and points hold the start values and receive the result. The first n_table points lie
// on the turntable; the others may be anywhere, for example on the part.
BundleResult bundle_adjust(Rig& rig, std::vector<Vec3>& points, size_t n_table, const std::vector<Observation>& obs,
                           double noise_px, const Priors& priors = {}, int threads = 8);

// The 3D point that best explains its observations in two or more photos, with the rig held fixed.
Vec3 triangulate(const Rig& rig, const std::vector<Observation>& views);

// ---------- measuring (src/measure.cpp) ----------

// The checkerboard on the turntable, from the solved positions of its corners. False corners are left out.
struct Checkerboard {
  double square = 0;   // side of one square, the mean of the print's longest and shortest direction
  double stretch = 0;  // the print is longer than the mean by this share in one direction and shorter in the other
  double spread = 0;   // how far the corners are from that grid, standard deviation per axis
  int corners = 0;     // corners that fit the grid
};
Checkerboard fit_checkerboard(const std::vector<Vec3>& corners);

void rescale(Rig& rig, std::vector<Vec3>& points, double factor);

// Flat faces in a cloud of points, largest first. A face has at least min_points points within +-tolerance.
struct Plane {
  Vec3 normal, centre;  // the normal points away from the middle of the cloud
  int points = 0;
  double spread = 0;    // standard deviation of its points across the face
};
std::vector<Plane> find_planes(std::vector<Vec3> points, double tolerance, int min_points);

// Distance between two opposite faces, 0 if they are not parallel to 2 degrees or face the same way.
double thickness(const Plane& a, const Plane& b);

}  // namespace mvi
