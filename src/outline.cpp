#include "outline.hpp"

#include <algorithm>
#include <cmath>
#include <map>
#include <opencv2/imgproc.hpp>

namespace mvi {
namespace {

constexpr int kMiddle = 56;    // index of the profile's middle
constexpr double kStep = 0.25;  // px between two values of a profile

double median(std::vector<double> v) {
  std::nth_element(v.begin(), v.begin() + v.size() / 2, v.end());
  return v[v.size() / 2];
}

float srgb_to_light(double v) { return float(v <= 0.04045 ? v / 12.92 : std::pow((v + 0.055) / 1.055, 2.4)); }

}  // namespace

Profile read_profile(const cv::Mat1b& photo, const Eigen::Vector2d& pixel, const Eigen::Vector2d& across) {
  static const std::array<float, 256> light = [] {
    std::array<float, 256> t;
    for (int i = 0; i < 256; ++i) t[i] = srgb_to_light(i / 255.);
    return t;
  }();
  const auto at = [&](const Eigen::Vector2d& p) {  // bilinear, in light
    const int x = std::clamp(int(p[0]), 0, photo.cols - 2), y = std::clamp(int(p[1]), 0, photo.rows - 2);
    const float a = std::clamp(float(p[0] - x), 0.f, 1.f), b = std::clamp(float(p[1] - y), 0.f, 1.f);
    return (1 - b) * ((1 - a) * light[photo(y, x)] + a * light[photo(y, x + 1)]) +
           b * ((1 - a) * light[photo(y + 1, x)] + a * light[photo(y + 1, x + 1)]);
  };
  Profile p;
  p.pixel = pixel, p.across = across;
  const Eigen::Vector2d along(-across[1], across[0]);
  for (int i = 0; i < int(p.brightness.size()); ++i)
    for (int k = -2; k <= 2; ++k) p.brightness[i] += at(pixel + (i - kMiddle) * kStep * across + 2 * k * along) / 5;
  return p;
}

std::optional<double> find_edge(const Profile& p, double tone) {
  const auto side = [&](int from) { return median({p.brightness.begin() + from, p.brightness.begin() + from + 16}); };
  const double before = side(0), after = side(int(p.brightness.size()) - 16);
  if (std::max(before, after) < 0.4 || std::min(before, after) > 0.2) return {};
  const double half = (std::pow(before, tone) + std::pow(after, tone)) / 2, sign = before > after ? 1 : -1;
  const auto above = [&](int i) { return sign * (std::pow(std::max(p.brightness[i], 0.f), tone) - half); };
  std::optional<double> best;  // the crossing closest to where the edge is expected
  for (int i = 0; i + 1 < int(p.brightness.size()); ++i)
    if (const double a = above(i), b = above(i + 1); a > 0 && b <= 0)
      if (const double t = (i + a / (a - b) - kMiddle) * kStep; !best || std::abs(t) < std::abs(*best)) best = t;
  return best;
}

ToneCurve calibrate_tone(const std::vector<Profile>& edges) {
  // An edge is off for two reasons: the print, by the same distance on the turntable everywhere, and the tone curve, by
  // nearly the same number of pixels everywhere. Cameras see the squares at very different sizes, so both can be told
  // apart. The right tone curve is the one that leaves no shift in pixels.
  ToneCurve curve;
  std::vector<double> off;
  std::vector<int> used;
  const auto shift = [&](double tone) {
    off.clear(), used.clear();
    for (size_t i = 0; i < edges.size(); ++i)
      if (const auto e = find_edge(edges[i], tone)) off.push_back(*e), used.push_back(int(i));
    Eigen::Vector2d x(0, 0);  // print in mm, shift in px
    double spread = 10;
    for (int round = 0; round < 20; ++round) {  // robust least squares
      Eigen::Matrix2d A = Eigen::Matrix2d::Zero();
      Eigen::Vector2d b = Eigen::Vector2d::Zero();
      std::vector<double> size;
      for (size_t i = 0; i < used.size(); ++i) {
        const Eigen::Vector2d row(edges[used[i]].px_per_mm, 1);
        const double r = off[i] - row.dot(x), w = 1 / (1 + r * r / (4 * spread * spread));
        A += w * row * row.transpose(), b += w * off[i] * row;
        size.push_back(std::abs(r));
      }
      x = A.ldlt().solve(b);
      spread = 1.4826 * median(size);
    }
    curve.print = -x[0];
    return x[1];
  };
  double low = 1, high = 3;
  for (int i = 0; i < 10; ++i) {
    curve.tone = (low + high) / 2;
    (shift(curve.tone) > 0 ? low : high) = curve.tone;
  }
  std::map<int, std::vector<double>> rest;
  for (size_t i = 0; i < used.size(); ++i) {
    const Profile& e = edges[used[i]];
    rest[e.camera].push_back(off[i] + curve.print * e.px_per_mm);
  }
  std::erase_if(rest, [](const auto& r) { return r.second.size() < 100; });
  for (const auto& [camera, r] : rest) curve.left_over += std::pow(median(r), 2) / double(rest.size());
  curve.left_over = std::sqrt(curve.left_over);
  return curve;
}

std::vector<Profile> checkerboard_edges(const cv::Mat1b& photo, const Rig& rig, int c, int s, const std::vector<Vec3>& corners,
                                        double square) {
  std::vector<Profile> profiles;
  const cv::Rect2d inside(60, 60, photo.cols - 120, photo.rows - 120);
  for (size_t i = 0; i < corners.size(); ++i)
    for (size_t j = i + 1; j < corners.size(); ++j) {
      const Vec3 edge = corners[j] - corners[i];
      if (std::abs(edge.norm() - square) > 0.4) continue;
      const Vec3 beside = edge.normalized().cross(Vec3::UnitZ());
      for (const double w : {0.3, 0.4, 0.5, 0.6, 0.7}) {
        const Vec3 x = corners[i] + w * edge;
        const Eigen::Vector2d pixel = project(rig, c, s, x);
        if (!inside.contains(cv::Point2d(pixel[0], pixel[1]))) continue;
        const Eigen::Vector2d along = (project(rig, c, s, x + edge / 50) - project(rig, c, s, x - edge / 50)).normalized();
        Eigen::Vector2d across(-along[1], along[0]);
        const double size = (project(rig, c, s, x + beside) - project(rig, c, s, x - beside)).dot(across) / 2;
        if (std::abs(size) * square < 40) continue;  // squares too flat to show both sides
        Profile p = read_profile(photo, pixel, across);
        if (p.brightness.front() < p.brightness.back()) p = read_profile(photo, pixel, -across);
        p.camera = c, p.step = s, p.px_per_mm = std::abs(size);
        profiles.push_back(p);
      }
    }
  return profiles;
}

std::vector<Profile> outline(const cv::Mat1b& photo, const Rig& rig, int c, int s, const Face& f, double reach) {
  std::vector<Profile> profiles;
  const Vec3 eye = line_of_sight(rig, c, s, {0, 0}).origin();
  for (double along = -reach; along <= reach; along += 0.5) {
    const Vec3 middle = f.centre + along * f.direction, to_eye = eye - middle;
    const Vec3 e = to_eye - to_eye.dot(f.direction) * f.direction;
    const double cosine = f.radius / e.norm();
    for (const double side : {-1., 1.}) {
      const Vec3 n = cosine * e.normalized() + side * std::sqrt(1 - cosine * cosine) * f.direction.cross(e.normalized());
      const Vec3 x = middle + f.radius * n;  // here the line of sight touches the cylinder
      const Eigen::Vector2d pixel = project(rig, c, s, x);
      if (!cv::Rect2d(20, 20, photo.cols - 40, photo.rows - 40).contains(cv::Point2d(pixel[0], pixel[1]))) continue;
      const Eigen::Vector2d edge = (project(rig, c, s, x + f.direction) - project(rig, c, s, x - f.direction)).normalized();
      const Eigen::Vector2d out = project(rig, c, s, x + n) - pixel;
      Eigen::Vector2d across(-edge[1], edge[0]);
      if (across.dot(out) < 0) across = -across;
      Profile p = read_profile(photo, pixel, across);
      p.camera = c, p.step = s, p.px_per_mm = across.dot(out);
      profiles.push_back(p);
    }
  }
  return profiles;
}

Touched fit_outline(const Rig& rig, const std::vector<Profile>& profiles, double tone, const Face& start) {
  std::vector<Line> lines;
  for (const Profile& p : profiles)
    if (const auto e = find_edge(p, tone)) lines.push_back(line_of_sight(rig, p.camera, p.step, p.pixel + *e * p.across));
  Touched t{start, {}};
  if (lines.size() < 100) return t;
  for (int round = 0; round < 5; ++round) {
    t.points.clear();
    for (const Line& l : lines) {  // the point of the line that is closest to the axis
      const Vec3 d = l.direction() - l.direction().dot(t.face.direction) * t.face.direction;
      t.points.push_back(l.pointAt((t.face.centre - l.origin()).dot(d) / d.squaredNorm()));
    }
    t.face = fit_face(t.face, t.points);
  }
  // Edges of highlights do not fit the same cylinder. Keep the points that do.
  std::vector<Vec3> used;
  for (int& i : t.face.samples) used.push_back(t.points[i]), i = int(used.size()) - 1;
  t.points = used;
  return t;
}

}  // namespace mvi
