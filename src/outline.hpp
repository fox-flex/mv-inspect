// Round faces from their outlines in the photos. Stereo needs texture, an outline only needs a background of another
// brightness: a line of sight that just passes the edge of a round face touches its surface there.
#pragma once
#include <array>
#include <opencv2/core.hpp>
#include <optional>
#include <vector>

#include "features.hpp"

namespace mvi {

// Brightness along a short line across an edge.
struct Profile {
  int camera = 0, step = 0;
  Eigen::Vector2d pixel, across;        // the middle of the line, where the edge is expected, and its direction
  double px_per_mm = 0;                 // across the edge
  std::array<float, 113> brightness{};  // every quarter of a pixel, 14 pixels to both sides
};

// The brightness is averaged over a few pixels along the edge.
Profile read_profile(const cv::Mat1b& photo, const Eigen::Vector2d& pixel, const Eigen::Vector2d& across);

// Where the edge is: pixels from the middle of the profile to the point halfway between both sides. Nothing if this is
// not an edge between something bright and something dark, either way round. tone: see below.
std::optional<double> find_edge(const Profile& profile, double tone);

// A blurred edge is symmetric in light, but not in the values of a photo, because cameras do not store light linearly.
// Without a correction, bright things look larger than they are. The correction: stored value -> standard sRGB curve ->
// power "tone". The power is found on the turntable's checkerboard, whose edges run straight between known corners.
struct ToneCurve {
  double tone = 1;
  double print = 0;      // mm: the black squares are printed too large by this much on each side
  double left_over = 0;  // px: how far the edges are still off, typical difference between cameras
};
ToneCurve calibrate_tone(const std::vector<Profile>& checkerboard_edges);

// Profiles across the edges of the checkerboard in one photo, from white to black. corners: their solved positions.
std::vector<Profile> checkerboard_edges(const cv::Mat1b& photo, const Rig& rig, int camera, int step,
                                        const std::vector<Vec3>& corners, double square);

// Profiles across the outline of a cylinder (on the turntable) in one photo, from inside to outside, up to a distance of
// reach from the cylinder's middle along its axis.
std::vector<Profile> outline(const cv::Mat1b& photo, const Rig& rig, int camera, int step, const Face& cylinder, double reach);

// The surface points where the lines of sight through the found edges touch the cylinder. Fitting a cylinder to them
// moves them a little, so both are repeated until they agree. Points that do not fit are left out.
struct Touched {
  Face face;
  std::vector<Vec3> points;
};
Touched fit_outline(const Rig& rig, const std::vector<Profile>& profiles, double tone, const Face& start);

}  // namespace mvi
