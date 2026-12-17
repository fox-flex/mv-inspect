// Dense stereo on made-up photos of a textured block, where the depth of every pixel is known exactly.
#include <gtest/gtest.h>

#include <Eigen/Geometry>
#include <algorithm>

#include "stereo.hpp"

using namespace mvi;
using Eigen::Vector3f;

namespace {

const Vector3f kBlock(8, 5, 20);  // half width, half depth, height in mm, standing on the turntable (z = 0)

// Grey value of the surface at a point: smooth random noise at three sizes.
float texture(const Vector3f& p) {
  const auto corner = [](int x, int y, int z) {
    uint32_t h = uint32_t(x) * 73856093u ^ uint32_t(y) * 19349663u ^ uint32_t(z) * 83492791u;
    h = (h ^ (h >> 13)) * 1274126177u;
    return float((h ^ (h >> 16)) & 1023) / 1023;
  };
  float g = 0;
  for (const float size : {2.f, 0.8f, 0.35f}) {
    const Vector3f q = p / size;
    const Eigen::Vector3i i = q.array().floor().cast<int>();
    const Vector3f f = q - i.cast<float>();
    for (int c = 0; c < 8; ++c) {
      const Eigen::Vector3i o(c & 1, (c >> 1) & 1, c >> 2);
      float w = 1;
      for (int k = 0; k < 3; ++k) w *= o[k] ? f[k] : 1 - f[k];
      g += w * corner(i[0] + o[0], i[1] + o[1], i[2] + o[2]) / 3;
    }
  }
  return 40 + 170 * g;
}

// Where a ray from the camera first meets the block or the turntable, as a distance along the ray.
float hit(const Vector3f& eye, const Vector3f& dir) {
  float in = 0, out = 1e9f;
  const Vector3f lo(-kBlock[0], -kBlock[1], 0), hi = kBlock;
  for (int k = 0; k < 3; ++k) {
    const float a = (lo[k] - eye[k]) / dir[k], b = (hi[k] - eye[k]) / dir[k];
    in = std::max(in, std::min(a, b)), out = std::min(out, std::max(a, b));
  }
  return in < out ? in : -eye[2] / dir[2];
}

View photograph(float height_deg, float turn_deg, cv::Mat1f& depth) {
  const float h = height_deg * float(CV_PI) / 180, a = turn_deg * float(CV_PI) / 180;
  const Vector3f eye = 900 * Vector3f(std::cos(h) * std::cos(a), std::cos(h) * std::sin(a), std::sin(h));
  const Vector3f z = (Vector3f(0, 0, 10) - eye).normalized(), x = z.cross(Vector3f::UnitZ()).normalized();
  View v;
  v.R << x.transpose(), z.cross(x).transpose(), z.transpose();
  v.t = -v.R * eye;
  const int w = 260;
  v.K << 7000, 0, (w - 1) / 2.f, 0, 7000, (w - 1) / 2.f, 0, 0, 1;  // 0.13 mm per pixel
  v.image.create(w, w), depth.create(w, w);
  for (int py = 0; py < w; ++py)
    for (int px = 0; px < w; ++px) {
      float sum = 0;
      for (const float dy : {-0.25f, 0.25f})
        for (const float dx : {-0.25f, 0.25f}) {
          const Vector3f dir = v.R.transpose() * (v.K.inverse() * Vector3f(px + dx, py + dy, 1));
          sum += texture(eye + hit(eye, dir) * dir) / 4;
        }
      v.image(py, px) = sum;
      depth(py, px) = hit(eye, v.R.transpose() * (v.K.inverse() * Vector3f(float(px), float(py), 1)));
    }
  cv::Mat1f noise(w, w);
  cv::RNG rng(uint64_t(height_deg * 1000 + turn_deg));
  rng.fill(noise, cv::RNG::NORMAL, 0, 1.5);
  v.image += noise;
  return v;
}

}  // namespace

TEST(Stereo, SplitsAProjectionMatrix) {
  Eigen::Matrix3d K;
  K << 2890, 0.3, 820, 0, 2880, 610, 0, 0, 1;
  const Eigen::Matrix3d R(Eigen::AngleAxisd(2.1, Eigen::Vector3d(1, -2, 0.5).normalized()));
  const Eigen::Vector3d t(30, -40, 650);
  for (const double scale : {1., -0.37}) {
    Eigen::Matrix<double, 3, 4> P;
    P << scale * K * R, scale * K * t;
    const View v = view_from_projection({}, P);
    EXPECT_LT((v.K - K.cast<float>()).norm(), 0.01);
    EXPECT_LT((v.R - R.cast<float>()).norm(), 1e-5);
    EXPECT_LT((v.t - t.cast<float>()).norm(), 1e-3);
  }
}

TEST(Stereo, RecoversABlockToAFewHundredthsOfAMillimetre) {
  std::vector<View> views;
  std::vector<cv::Mat1f> truth;
  for (const float height : {35.f, 52.f})
    for (int k = 0; k < 5; ++k) views.push_back(photograph(height, 20 + 15.f * k, truth.emplace_back()));
  std::vector<std::vector<int>> others(views.size());
  std::vector<DepthMap> maps;
  for (int i = 0; i < int(views.size()); ++i) {
    std::vector<const View*> list;
    for (int j = 0; j < int(views.size()); ++j)
      if (j != i) others[i].push_back(j), list.push_back(&views[j]);
    maps.push_back(match_views(views[i], list, 860, 930));
  }

  std::vector<float> err;
  int pixels = 0;
  const View& v = views[2];
  for (int y = 10; y < 250; ++y)
    for (int x = 10; x < 250; ++x) {
      const Vector3f seen = v.centre() + truth[2](y, x) * v.R.transpose() * (v.K.inverse() * Vector3f(float(x), float(y), 1));
      if (seen[2] < 0.5) continue;  // the turntable
      ++pixels;
      if (maps[2].depth(y, x) > 0) err.push_back(std::abs(maps[2].depth(y, x) - truth[2](y, x)));
    }
  std::sort(err.begin(), err.end());
  printf("one photo: depth found for %.0f %% of the block, median error %.3f mm\n", 100. * err.size() / pixels,
         err[err.size() / 2]);
  EXPECT_GT(err.size(), 0.9 * pixels);
  EXPECT_LT(err[err.size() / 2], 0.05);

  // After joining all photos: distance of every point to the true surface of the block or the turntable.
  std::vector<float> off;
  for (const SurfacePoint& p : drop_seen_through(thin_out(confirm(views, maps, others, 3, 0.2f), 0.15f), views, maps, 0.2f)) {
    const Vector3f q(std::abs(p.x[0]) - kBlock[0], std::abs(p.x[1]) - kBlock[1], p.x[2] - kBlock[2]);
    const float inside = q.maxCoeff(), outside = q.cwiseMax(0).norm();
    off.push_back(std::min(std::abs(inside > 0 ? outside : inside), std::abs(p.x[2])));
  }
  std::sort(off.begin(), off.end());
  printf("joined: %zu points, median distance to the true surface %.3f mm, 95 %% below %.3f mm\n", off.size(),
         off[off.size() / 2], off[off.size() * 95 / 100]);
  EXPECT_LT(off[off.size() / 2], 0.02);
  EXPECT_LT(off[off.size() * 95 / 100], 0.15);
}
