// Dense stereo: a depth and a surface direction for every pixel of a photo, from other photos of the same part.
#pragma once
#include <Eigen/Core>
#include <opencv2/core.hpp>
#include <string>
#include <vector>

namespace mvi {

// A cut-out of a photo around the part, free of lens distortion: pixel ~ K (R x + t), with x on the turntable.
struct View {
  cv::Mat1f image;
  Eigen::Matrix3f K, R;
  Eigen::Vector3f t;
  Eigen::Vector3f centre() const { return -R.transpose() * t; }
};

// Splits a 3 x 4 projection matrix, which may have any scale, into K, R and t.
View view_from_projection(const cv::Mat1f& image, const Eigen::Matrix<double, 3, 4>& P);

struct DepthMap {
  cv::Mat1f depth;   // mm along the viewing axis, 0 where nothing was found
  cv::Mat3f normal;  // surface direction in camera coordinates, towards the camera
};

// PatchMatch stereo. Every pixel holds a small plane, scored by how well the photo's patch correlates with the same
// patch of surface in the other photos. Planes start at random between the nearest and farthest depth, and good ones
// spread to their neighbours and are refined. Pixels without texture or without a good match stay empty.
DepthMap match_views(const View& view, const std::vector<const View*>& others, float nearest, float farthest);

struct SurfacePoint {
  Eigen::Vector3f x, normal;
};

// Keeps a depth only if at least min_views other depth maps agree with it within +-tolerance (mm), and returns the
// surface points of all depths that are left, each averaged with the ones that agree. others[i] lists the views that
// view i is compared with.
std::vector<SurfacePoint> confirm(const std::vector<View>& views, std::vector<DepthMap>& maps,
                                  const std::vector<std::vector<int>>& others, int min_views, float tolerance);

// One averaged point per cube of the given size.
std::vector<SurfacePoint> thin_out(const std::vector<SurfacePoint>& points, float size);

// Drops points in front of the real surface: those that other photos look through, seeing something more than
// 2 x tolerance behind. Stereo makes such points at edges, where a patch covers both the part and its background.
// Needs confirmed depth maps.
std::vector<SurfacePoint> drop_seen_through(const std::vector<SurfacePoint>& points, const std::vector<View>& views,
                                            const std::vector<DepthMap>& maps, float tolerance);

// The photos to compare each photo with: up to eight that see the middle of the part from a direction 7 to 35 degrees
// apart, preferably about 15. Closer ones say little about depth, farther ones look too different.
std::vector<std::vector<int>> choose_others(const std::vector<View>& views, const Eigen::Vector3f& middle);

// All of the above in one go: from photos to a clean cloud of a part that lies within reach (mm) of centre. tolerance: how
// far depths of the same surface may differ (mm), about 1.5 pixels.
std::vector<SurfacePoint> reconstruct(const std::vector<View>& views, const std::vector<std::vector<int>>& others,
                                      const Eigen::Vector3f& centre, float reach, float tolerance = 0.2f);

void write_ply(const std::string& path, const std::vector<SurfacePoint>& points);

}  // namespace mvi
