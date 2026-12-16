#include "features.hpp"

#include <Eigen/Dense>
#include <algorithm>
#include <array>
#include <cmath>
#include <map>
#include <nanoflann.hpp>
#include <random>

namespace mvi {
namespace {

struct Cloud {
  const std::vector<Vec3>& p;
  size_t kdtree_get_point_count() const { return p.size(); }
  double kdtree_get_pt(size_t i, size_t k) const { return p[i][k]; }
  template <class B>
  bool kdtree_get_bbox(B&) const { return false; }
};
using Tree = nanoflann::KDTreeSingleIndexAdaptor<nanoflann::L2_Simple_Adaptor<double, Cloud>, Cloud, 3>;

double median(std::vector<double> v) {
  std::nth_element(v.begin(), v.begin() + v.size() / 2, v.end());
  return v[v.size() / 2];
}

}  // namespace

Vec3 outward(const Face& f, const Vec3& p) {
  if (!f.round) return f.direction;
  const Vec3 d = p - f.centre, radial = (d - d.dot(f.direction) * f.direction).normalized();
  return f.hole ? -radial : radial;
}

double offset(const Face& f, const Vec3& p) {
  if (!f.round) return f.direction.dot(p - f.centre);
  const Vec3 d = p - f.centre;
  const double r = (d - d.dot(f.direction) * f.direction).norm() - f.radius;
  return f.hole ? -r : r;
}

std::vector<Face> find_faces(const Samples& cad, double min_area) {
  // RANSAC on exact points and normals: one sample gives a plane, two give a cylinder.
  std::mt19937 rng(0);
  const size_t enough = size_t(min_area * double(cad.points.size()));
  std::vector<int> left(cad.points.size());
  for (size_t i = 0; i < left.size(); ++i) left[i] = int(i);
  std::vector<Face> faces;
  while (left.size() >= enough) {
    std::uniform_int_distribution<size_t> pick(0, left.size() - 1);
    std::vector<int> few;  // candidates are compared on a part of the samples
    std::sample(left.begin(), left.end(), std::back_inserter(few), 4000, rng);
    const auto on = [&](const Face& f, int i, double reach, double cosine) {
      return std::abs(offset(f, cad.points[i])) < reach && outward(f, cad.points[i]).dot(cad.normals[i]) > cosine;
    };
    const auto count = [&](const Face& f, double reach, double cosine) {
      return std::count_if(few.begin(), few.end(), [&](int i) { return on(f, i, reach, cosine); });
    };
    Face flat, round;
    long most_flat = 0, most_round = 0;
    for (int t = 0; t < 3000; ++t) {
      const int i = left[pick(rng)], j = left[pick(rng)];
      Face f;
      f.direction = cad.normals[i], f.centre = cad.points[i];
      if (t % 3 == 0) {
        if (const long n = count(f, 0.03, 0.999); n > most_flat) most_flat = n, flat = f;
        continue;
      }
      const Vec3 axis = cad.normals[i].cross(cad.normals[j]);
      if (axis.norm() < 0.2) continue;
      f.round = true, f.direction = axis.normalized();
      // Both points lie at the same distance r from the axis, along their normals.
      const Vec3 d = cad.points[i] - cad.points[j], turn = cad.normals[i] - cad.normals[j];
      const double r = (d - d.dot(f.direction) * f.direction).dot(turn) / turn.squaredNorm();
      f.centre = cad.points[i] - r * cad.normals[i];
      f.radius = std::abs(r), f.hole = r < 0;
      if (f.radius < 1 || f.radius > 200) continue;
      if (const long n = count(f, 0.3, 0.98); n > most_round) most_round = n, round = f;
    }
    // STL files approximate a cylinder by flat facets, so two normals give it only roughly: refine the best one.
    if (most_round > 50) {
      std::vector<Vec3> points;
      for (int i : few)
        if (on(round, i, 0.3, 0.98)) points.push_back(cad.points[i]);
      round = fit_face(round, points);
      most_round = count(round, 0.05, 0.99);
    }
    // Two or three flat faces can touch a common cylinder. A real one faces many ways: at least 8 of 36 directions.
    if (most_round > most_flat) {
      std::vector<Vec3> points;
      for (int i : few)
        if (on(round, i, 0.05, 0.99)) points.push_back(cad.points[i]);
      if (directions(round, points) < 8) most_round = 0;
    }
    const bool is_round = most_round > most_flat;
    Face best = is_round ? round : flat;
    const double reach = is_round ? 0.05 : 0.03, cosine = is_round ? 0.99 : 0.999;
    best.samples.clear();
    for (int i : left)
      if (on(best, i, reach, cosine)) best.samples.push_back(i);
    if (best.samples.size() < enough) break;
    std::erase_if(left, [&](int i) { return on(best, i, reach, cosine); });
    // Reference point: the middle of the face, moved onto the plane or the axis.
    if (is_round) {
      double low = 1e9, high = -1e9;
      std::vector<double> radius;
      for (int i : best.samples) {
        const Vec3 d = cad.points[i] - best.centre;
        const double along = d.dot(best.direction);
        low = std::min(low, along), high = std::max(high, along);
        radius.push_back((d - along * best.direction).norm());
      }
      best.centre += (low + high) / 2 * best.direction;
      // Only the corners of the flat facets lie on the true cylinder, all other points inside it.
      std::nth_element(radius.begin(), radius.end() - radius.size() / 20, radius.end());
      best.radius = *(radius.end() - radius.size() / 20);
    } else {
      Vec3 middle = Vec3::Zero();
      for (int i : best.samples) middle += cad.points[i] / double(best.samples.size());
      best.centre = middle - offset(best, middle) * best.direction;
    }
    faces.push_back(best);
  }
  return faces;
}

std::vector<std::vector<int>> assign_points(const Samples& measured, const Samples& cad, const std::vector<Face>& faces,
                                            double reach, double margin) {
  std::vector<int> face_of(cad.points.size(), -1);
  for (size_t f = 0; f < faces.size(); ++f)
    for (int i : faces[f].samples) face_of[i] = int(f);
  const Cloud cloud{cad.points};
  const Tree tree(3, cloud);
  std::vector<std::vector<int>> of_face(faces.size());
  std::vector<nanoflann::ResultItem<uint32_t, double>> near;
  for (size_t i = 0; i < measured.points.size(); ++i) {
    const Vec3& p = measured.points[i];
    uint32_t closest;
    double d2;
    if (!tree.knnSearch(p.data(), 1, &closest, &d2) || face_of[closest] < 0) continue;
    const Face& f = faces[face_of[closest]];
    if (std::abs(offset(f, p)) > reach || outward(f, p).dot(measured.normals[i]) < 0.8) continue;
    if (tree.radiusSearch(cad.points[closest].data(), margin * margin, near) > 0 &&
        std::all_of(near.begin(), near.end(), [&](const auto& n) { return face_of[n.first] == face_of[closest]; }))
      of_face[face_of[closest]].push_back(int(i));
  }
  return of_face;
}

double share_inside(const std::vector<Vec3>& points, const Samples& cad, double depth) {
  const Cloud cloud{cad.points};
  const Tree tree(3, cloud);
  long inside = 0;
  for (const Vec3& p : points) {
    uint32_t closest;
    double d2;
    inside += tree.knnSearch(p.data(), 1, &closest, &d2) > 0 && (p - cad.points[closest]).dot(cad.normals[closest]) < -depth;
  }
  return double(inside) / double(points.size());
}

int directions(const Face& f, const std::vector<Vec3>& points) {
  std::array<bool, 36> seen{};
  const Vec3 u = f.direction.unitOrthogonal(), v = f.direction.cross(u);
  for (const Vec3& p : points) seen[int((std::atan2((p - f.centre).dot(v), (p - f.centre).dot(u)) / M_PI + 1) * 17.999)] = true;
  return int(std::count(seen.begin(), seen.end(), true));
}

double length(const Face& f, const Samples& cad) {
  double low = 1e9, high = -1e9;
  for (int i : f.samples) {
    const double along = (cad.points[i] - f.centre).dot(f.direction);
    low = std::min(low, along), high = std::max(high, along);
  }
  return high - low;
}

double coverage(const Face& face, const Samples& cad, const std::vector<Vec3>& points, double reach) {
  if (points.empty() || face.samples.empty()) return 0;
  const Cloud cloud{points};
  const Tree tree(3, cloud);
  long covered = 0;
  for (int i : face.samples) {
    uint32_t closest;
    double d2 = 1e9;
    covered += tree.knnSearch(cad.points[i].data(), 1, &closest, &d2) > 0 && d2 < reach * reach;
  }
  return double(covered) / double(face.samples.size());
}

Face fit_face(const Face& start, const std::vector<Vec3>& points, bool drop_outliers) {
  Face f = start;
  std::vector<int> all(points.size());
  for (size_t i = 0; i < all.size(); ++i) all[i] = int(i);
  f.samples = all;
  for (int round = 0; round < 15; ++round) {
    // Two directions across the plane's normal or the cylinder's axis, along which it can tilt.
    const Vec3 u = f.direction.unitOrthogonal(), v = f.direction.cross(u);
    Eigen::MatrixXd J(f.samples.size(), f.round ? 5 : 3);
    Eigen::VectorXd r(f.samples.size());
    for (size_t k = 0; k < f.samples.size(); ++k) {
      const Vec3& p = points[f.samples[k]];
      const Vec3 d = p - f.centre, n = outward(f, p);
      r[k] = offset(f, p);
      if (f.round) {
        const double along = d.dot(f.direction);
        J.row(k) << -n.dot(u), -n.dot(v), -along * n.dot(u), -along * n.dot(v), f.hole ? 1 : -1;
      } else {
        J.row(k) << -1, d.dot(u), d.dot(v);
      }
    }
    const Eigen::VectorXd x = (J.transpose() * J).ldlt().solve(-J.transpose() * r);
    if (f.round) {
      f.centre += x[0] * u + x[1] * v;
      f.direction = (f.direction + x[2] * u + x[3] * v).normalized();
      f.radius += x[4];
    } else {
      f.centre += x[0] * f.direction;
      f.direction = (f.direction + x[1] * u + x[2] * v).normalized();
    }
    if (!drop_outliers) continue;
    // Keep what is close to the bulk. Reflections sit behind the surface and would pull the fit inwards.
    std::vector<double> off;
    for (int i : f.samples) off.push_back(offset(f, points[i]));
    const double mid = median(off);
    for (double& o : off) o = std::abs(o - mid);
    const double band = std::max(2.5 * 1.4826 * median(off), 0.02);
    f.samples.clear();
    for (int i : all)
      if (std::abs(offset(f, points[i]) - mid) < band) f.samples.push_back(i);
  }
  return f;
}

double position_uncertainty(const Face& f, const std::vector<Vec3>& points, double cell) {
  std::map<std::array<int, 3>, std::pair<double, int>> cells;
  for (int i : f.samples) {
    // The cell comes from the foot of the point on the face, half a cell away from any boundary parallel to it.
    // Otherwise a face on a boundary would have its points sorted into two cells by their own error.
    const double off = offset(f, points[i]);
    const Vec3 foot = (points[i] - off * outward(f, points[i]) - f.centre) / cell + Vec3::Constant(0.5);
    auto& [sum, n] = cells[{int(std::floor(foot[0])), int(std::floor(foot[1])), int(std::floor(foot[2]))}];
    sum += off, ++n;
  }
  double sum = 0, square = 0;
  int n = 0;
  for (const auto& [key, c] : cells) {
    if (c.second < 5) continue;
    const double m = c.first / c.second;
    sum += m, square += m * m, ++n;
  }
  if (n < 5) return 1;  // too little surface to say anything
  return std::sqrt((square - sum * sum / n) / (n - 1) / n);
}

std::vector<Dimension> list_dimensions(const std::vector<Face>& cad) {
  std::vector<Dimension> list;
  for (int a = 0; a < int(cad.size()); ++a) {
    if (cad[a].round) list.push_back({cad[a].hole ? "hole diameter" : "diameter", a, -1, 2 * cad[a].radius});
    for (int b = 0; b < int(cad.size()); ++b) {
      if (b == a || cad[a].round || cad[b].round) continue;
      const double same = cad[a].direction.dot(cad[b].direction), d = cad[a].direction.dot(cad[a].centre - cad[b].centre);
      if (same < -0.9999 && a < b && d > 0) list.push_back({"distance", a, b, d});
      if (same > 0.9999 && d > 0.01) list.push_back({"step", a, b, d});
    }
  }
  std::sort(list.begin(), list.end(), [](const Dimension& x, const Dimension& y) { return x.nominal > y.nominal; });
  return list;
}

// A distance is taken along the CAD normal, through the middle of the smaller face.
double value(const Dimension& d, const std::vector<Face>& faces, const std::vector<Face>& cad) {
  if (d.b < 0) return 2 * faces[d.a].radius;
  const bool a_smaller = cad[d.a].samples.size() < cad[d.b].samples.size();
  const Vec3 n = cad[d.a].direction, at = cad[a_smaller ? d.a : d.b].centre;
  const auto height = [&](const Face& f) { return f.direction.dot(f.centre - at) / f.direction.dot(n); };
  return height(faces[d.a]) - height(faces[d.b]);
}

}  // namespace mvi
