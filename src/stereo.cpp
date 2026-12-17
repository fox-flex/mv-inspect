#include "stereo.hpp"

#include <Eigen/Dense>
#include <algorithm>
#include <array>
#include <fstream>
#include <opencv2/core/utility.hpp>
#include <random>
#include <unordered_map>

namespace mvi {
namespace {

using Eigen::Matrix3f;
using Eigen::Vector3f;
using Rng = std::mt19937;

constexpr int kHalf = 6, kStep = 2;           // the patch: 13 x 13 pixels, every second one is used
constexpr int kSide = 2 * kHalf / kStep + 1, kSamples = kSide * kSide;
constexpr int kBest = 3;                      // a plane is scored by its best photos: others may be blocked or glare
constexpr float kMinTexture = 1.5f;           // grey levels (standard deviation) below which a patch says nothing
constexpr float kMaxCost = 0.35f;             // 1 - correlation of a match that is still accepted
constexpr float kBad = 2.f;                   // cost of a plane that cannot be scored

float uniform(Rng& rng, float a, float b) { return std::uniform_real_distribution<float>(a, b)(rng); }

struct Plane {  // the surface at a pixel
  float depth = 0;
  Vector3f normal = Vector3f::Zero();
};

class Matcher {
 public:
  Matcher(const View& view, const std::vector<const View*>& others) : view_(view), Kinv_(view.K.inverse()) {
    for (const View* o : others) {
      const Matrix3f R = o->R * view.R.transpose();
      others_.push_back({&o->image, o->K * R * Kinv_, o->K * (o->t - R * view.t)});
    }
  }

  Vector3f ray(int x, int y) const { return Kinv_ * Vector3f(float(x), float(y), 1); }

  // The photo's own patch around a pixel, prepared once for all planes tried there. False if it has no texture.
  bool take_patch(int x, int y, std::array<float, kSamples>& patch) const {
    float mean = 0, square = 0;
    int k = 0;
    for (int dy = -kHalf; dy <= kHalf; dy += kStep)
      for (int dx = -kHalf; dx <= kHalf; dx += kStep, ++k) {
        patch[k] = view_.image(y + dy, x + dx);
        mean += patch[k] / kSamples;
      }
    for (float& v : patch) v -= mean, square += v * v;
    const float norm = std::sqrt(square);
    for (float& v : patch) v /= norm;
    return norm > kMinTexture * kSide;
  }

  // 1 - correlation of the patch with the same piece of surface in the other photos, averaged over the best ones.
  float cost(int x, int y, const std::array<float, kSamples>& patch, const Plane& plane) const {
    const float d = plane.normal.dot(ray(x, y)) * plane.depth;  // the plane is normal . X = d
    if (d > -1e-3f) return kBad;                                // seen from behind or edge-on
    const Vector3f m = Kinv_.transpose() * plane.normal / d;
    std::array<float, 16> costs;
    int n = 0;
    for (const Other& o : others_) {
      const Matrix3f H = o.A + o.b * m.transpose();  // takes the photo's pixels to the other photo, on this plane
      costs[n++] = 1 - correlation(*o.image, H, x, y, patch);
    }
    std::partial_sort(costs.begin(), costs.begin() + kBest, costs.begin() + n);
    return (costs[0] + costs[1] + costs[2]) / kBest;
  }

 private:
  struct Other {
    const cv::Mat1f* image;
    Matrix3f A;
    Vector3f b;
  };

  static float correlation(const cv::Mat1f& img, const Matrix3f& H, int x, int y,
                           const std::array<float, kSamples>& patch) {
    const Vector3f right = kStep * H.col(0), down = kStep * H.col(1);
    Vector3f row = H * Vector3f(float(x - kHalf), float(y - kHalf), 1);
    float sum = 0, square = 0, cross = 0;
    int k = 0;
    for (int j = 0; j < kSide; ++j, row += down) {
      Vector3f p = row;
      for (int i = 0; i < kSide; ++i, ++k, p += right) {
        const float u = p[0] / p[2], v = p[1] / p[2];
        if (!(u >= 0 && v >= 0 && u < img.cols - 1 && v < img.rows - 1)) return 1 - kBad;
        const int ui = int(u), vi = int(v);
        const float a = u - ui, b = v - vi;
        const float *r0 = img.ptr<float>(vi) + ui, *r1 = img.ptr<float>(vi + 1) + ui;
        const float g = (1 - b) * ((1 - a) * r0[0] + a * r0[1]) + b * ((1 - a) * r1[0] + a * r1[1]);
        sum += g, square += g * g, cross += g * patch[k];  // the patch has mean 0 and norm 1
      }
    }
    const float var = square - sum * sum / kSamples;
    return var < 1e-3f ? 1 - kBad : cross / std::sqrt(var);
  }

  const View& view_;
  Matrix3f Kinv_;
  std::vector<Other> others_;
};

Vector3f random_normal(Rng& rng, const Vector3f& ray) {  // facing the camera, at most 75 degrees off the line of sight
  while (true) {
    const Vector3f n = Vector3f(uniform(rng, -1, 1), uniform(rng, -1, 1), uniform(rng, -1, 1));
    if (n.norm() < 1 && n.normalized().dot(ray.normalized()) < -0.25f) return n.normalized();
  }
}

}  // namespace

DepthMap match_views(const View& view, const std::vector<const View*>& others, float nearest, float farthest) {
  CV_Assert(int(others.size()) >= kBest && others.size() <= 16);
  const Matcher matcher(view, others);
  const int w = view.image.cols, h = view.image.rows;
  std::vector<Plane> plane(w * h);
  std::vector<float> cost(w * h, kBad);

  // One pass over the pixels of one colour of a checkerboard: they only read the other colour, so rows run in parallel.
  constexpr int kPasses = 7;
  for (int pass = 0; pass < kPasses; ++pass)
    for (const int colour : {0, 1})
      cv::parallel_for_(cv::Range(kHalf, h - kHalf), [&](const cv::Range& rows) {
        for (int y = rows.start; y < rows.end; ++y) {
          Rng rng(y * 2 * kPasses + 2 * pass + colour);
          std::array<float, kSamples> patch;
          for (int x = kHalf + (y + kHalf + colour) % 2; x < w - kHalf; x += 2) {
            if (!matcher.take_patch(x, y, patch)) continue;
            const Vector3f ray = matcher.ray(x, y);
            Plane& best = plane[y * w + x];
            float& best_cost = cost[y * w + x];
            const auto attempt = [&](const Plane& p) {
              if (p.depth < nearest || p.depth > farthest) return;
              const float c = matcher.cost(x, y, patch, p);
              if (c < best_cost) best_cost = c, best = p;
            };
            if (pass == 0) attempt({uniform(rng, nearest, farthest), random_normal(rng, ray)});

            // Planes of the neighbours, extended to this pixel.
            for (const auto& [dx, dy] : {std::pair{1, 0}, {-1, 0}, {0, 1}, {0, -1}, {5, 0}, {-5, 0}, {0, 5}, {0, -5}}) {
              const int nx = x + dx, ny = y + dy;
              if (nx < 0 || ny < 0 || nx >= w || ny >= h || cost[ny * w + nx] >= kBad) continue;
              const Plane& p = plane[ny * w + nx];
              attempt({p.depth * p.normal.dot(matcher.ray(nx, ny)) / p.normal.dot(ray), p.normal});
            }

            // Small random changes, smaller with every pass.
            if (best_cost >= kBad) continue;
            const float range = std::pow(0.4f, float(pass));
            for (int i = 0; i < 3; ++i) {
              Plane p = best;
              if (i != 1) p.depth += uniform(rng, -1, 1) * range * (farthest - nearest) / 4;
              if (i != 0) p.normal = (p.normal + range * Vector3f(uniform(rng, -1, 1), uniform(rng, -1, 1), uniform(rng, -1, 1))).normalized();
              if (p.normal.dot(ray) < 0) attempt(p);
            }
          }
        }
      });

  DepthMap map{cv::Mat1f::zeros(h, w), cv::Mat3f::zeros(h, w)};
  for (int y = 0; y < h; ++y)
    for (int x = 0; x < w; ++x)
      if (cost[y * w + x] < kMaxCost) {
        const Plane& p = plane[y * w + x];
        map.depth(y, x) = p.depth;
        map.normal(y, x) = {p.normal[0], p.normal[1], p.normal[2]};
      }
  return map;
}

std::vector<SurfacePoint> confirm(const std::vector<View>& views, std::vector<DepthMap>& maps,
                                  const std::vector<std::vector<int>>& others, int min_views, float tolerance) {
  // Point and surface direction at a pixel, in turntable coordinates.
  const auto lift = [&](int i, int x, int y) {
    const View& v = views[i];
    const cv::Vec3f& n = maps[i].normal(y, x);
    const Vector3f in_camera = maps[i].depth(y, x) * (v.K.inverse() * Vector3f(float(x), float(y), 1));
    return SurfacePoint{v.R.transpose() * (in_camera - v.t), v.R.transpose() * Vector3f(n[0], n[1], n[2])};
  };
  std::vector<std::vector<SurfacePoint>> found(views.size());
  std::vector<cv::Mat1f> kept(views.size());  // changed only at the end: every view is compared with the full maps
  cv::parallel_for_(cv::Range(0, int(views.size())), [&](const cv::Range& range) {
    for (int i = range.start; i < range.end; ++i) {
      kept[i] = cv::Mat1f::zeros(maps[i].depth.size());
      for (int y = 0; y < maps[i].depth.rows; ++y)
        for (int x = 0; x < maps[i].depth.cols; ++x) {
          if (maps[i].depth(y, x) == 0) continue;
          const SurfacePoint p = lift(i, x, y);
          SurfacePoint sum = p;
          int seen = 0;
          for (const int j : others[i]) {
            const Vector3f q = views[j].R * p.x + views[j].t, uv = views[j].K * q / q[2];
            const int u = int(std::lround(uv[0])), v = int(std::lround(uv[1]));
            if (u < 0 || v < 0 || u >= maps[j].depth.cols || v >= maps[j].depth.rows || maps[j].depth(v, u) == 0) continue;
            const SurfacePoint other = lift(j, u, v);
            // Compared across the surface, because along it the nearest pixel is up to half a pixel off.
            if (std::abs((other.x - p.x).dot(p.normal)) > tolerance || other.normal.dot(p.normal) < 0.8f) continue;
            sum.x += p.x + (other.x - p.x).dot(p.normal) * p.normal;
            sum.normal += other.normal;
            ++seen;
          }
          if (seen < min_views) continue;
          found[i].push_back({sum.x / float(seen + 1), sum.normal.normalized()});
          kept[i](y, x) = maps[i].depth(y, x);
        }
    }
  });
  for (size_t i = 0; i < views.size(); ++i) maps[i].depth = kept[i];
  std::vector<SurfacePoint> all;
  for (const auto& f : found) all.insert(all.end(), f.begin(), f.end());
  return all;
}

std::vector<SurfacePoint> thin_out(const std::vector<SurfacePoint>& points, float size) {
  struct Cell {
    SurfacePoint sum{Vector3f::Zero(), Vector3f::Zero()};
    int n = 0;
  };
  std::unordered_map<int64_t, Cell> cells;
  for (const SurfacePoint& p : points) {
    const Eigen::Vector3i i = (p.x / size).array().floor().cast<int>();
    Cell& c = cells[(int64_t(i[0] + (1 << 20)) << 42) | (int64_t(i[1] + (1 << 20)) << 21) | (i[2] + (1 << 20))];
    c.sum.x += p.x, c.sum.normal += p.normal, ++c.n;
  }
  std::vector<SurfacePoint> out;
  for (const auto& [key, c] : cells) out.push_back({c.sum.x / float(c.n), c.sum.normal.normalized()});
  return out;
}

std::vector<SurfacePoint> drop_seen_through(const std::vector<SurfacePoint>& points, const std::vector<View>& views,
                                            const std::vector<DepthMap>& maps, float tolerance) {
  std::vector<char> keep(points.size());
  cv::parallel_for_(cv::Range(0, int(points.size())), [&](const cv::Range& range) {
    for (int i = range.start; i < range.end; ++i) {
      int seen = 0, seen_through = 0;
      for (size_t j = 0; j < views.size(); ++j) {
        const Vector3f q = views[j].R * points[i].x + views[j].t, uv = views[j].K * q / q[2];
        const int u = int(std::lround(uv[0])), v = int(std::lround(uv[1]));
        if (u < 0 || v < 0 || u >= maps[j].depth.cols || v >= maps[j].depth.rows || maps[j].depth(v, u) == 0) continue;
        const float behind = maps[j].depth(v, u) - q[2];
        seen += std::abs(behind) < 2 * tolerance;
        seen_through += behind > 2 * tolerance;
      }
      keep[i] = seen_through < 0.2 * seen;
    }
  });
  std::vector<SurfacePoint> out;
  for (size_t i = 0; i < points.size(); ++i)
    if (keep[i]) out.push_back(points[i]);
  return out;
}

View view_from_projection(const cv::Mat1f& image, const Eigen::Matrix<double, 3, 4>& P) {
  // P = s K [R | t], with K upper triangular. The usual QR decomposition gives that after reversing rows and columns.
  const Eigen::Matrix3d reverse = Eigen::Matrix3d::Identity().rowwise().reverse();
  const Eigen::HouseholderQR<Eigen::Matrix3d> qr((reverse * P.leftCols<3>()).transpose());
  const Eigen::Matrix3d upper = qr.matrixQR().triangularView<Eigen::Upper>();
  Eigen::Matrix3d K = reverse * upper.transpose() * reverse, R = reverse * Eigen::Matrix3d(qr.householderQ()).transpose();
  const Eigen::Matrix3d sign = K.diagonal().cwiseSign().asDiagonal();
  K = K * sign, R = sign * R;
  Eigen::Vector3d t = K.inverse() * P.col(3);
  if (R.determinant() < 0) R = -R, t = -t;  // the scale was negative
  return {image, (K / K(2, 2)).cast<float>(), R.cast<float>(), t.cast<float>()};
}

std::vector<std::vector<int>> choose_others(const std::vector<View>& views, const Vector3f& middle) {
  std::vector<std::vector<int>> others(views.size());
  for (size_t i = 0; i < views.size(); ++i) {
    std::vector<std::pair<float, int>> ranked;
    for (size_t j = 0; j < views.size(); ++j) {
      const float cosine = (views[i].centre() - middle).normalized().dot((views[j].centre() - middle).normalized());
      const float angle = std::acos(std::min(cosine, 1.f)) * 180 / float(M_PI);
      if (angle > 7 && angle < 35) ranked.push_back({std::abs(angle - 15), int(j)});
    }
    std::sort(ranked.begin(), ranked.end());
    for (size_t k = 0; k < std::min<size_t>(8, ranked.size()); ++k) others[i].push_back(ranked[k].second);
  }
  return others;
}

std::vector<SurfacePoint> reconstruct(const std::vector<View>& views, const std::vector<std::vector<int>>& others, const Vector3f& centre,
                                      float reach, float tolerance) {
  std::vector<DepthMap> maps;
  for (size_t i = 0; i < views.size(); ++i) {
    std::vector<const View*> list;
    for (int j : others[i]) list.push_back(&views[j]);
    const float middle = (views[i].R * centre + views[i].t)[2];  // its distance along the viewing axis
    maps.push_back(match_views(views[i], list, middle - reach, middle + reach));
  }
  return drop_seen_through(thin_out(confirm(views, maps, others, 3, tolerance), 0.15f), views, maps, tolerance);
}

void write_ply(const std::string& path, const std::vector<SurfacePoint>& points) {
  std::ofstream out(path, std::ios::binary);
  out << "ply\nformat binary_little_endian 1.0\nelement vertex " << points.size();
  for (const char* p : {"x", "y", "z", "nx", "ny", "nz"}) out << "\nproperty float " << p;
  out << "\nend_header\n";
  out.write(reinterpret_cast<const char*>(points.data()), std::streamsize(points.size() * sizeof(SurfacePoint)));
}

}  // namespace mvi
