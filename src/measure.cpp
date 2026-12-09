#include <Eigen/Geometry>
#include <Eigen/QR>
#include <Eigen/SVD>
#include <algorithm>
#include <cmath>
#include <complex>
#include <random>

#include "mv_inspect.hpp"

namespace mvi {

// A grid in the plane, in complex numbers: p = origin + c * n + d * conj(n), where n = i + j*I counts squares.
// |c| is the side of a square, the angle of c is how the grid is turned, and |d| / |c| is how much it is stretched.
Checkerboard fit_checkerboard(const std::vector<Vec3>& corners) {
  using C = std::complex<double>;
  std::vector<C> p;
  for (const Vec3& x : corners) p.emplace_back(x[0], x[1]);

  // Start: the typical step from a corner to its nearest neighbour. Its angle is only known up to 90 degrees.
  std::vector<double> dist;
  C turn = 0;
  for (const C& a : p) {
    C nearest = 1e9;
    for (const C& b : p)
      if (a != b && std::abs(b - a) < std::abs(nearest)) nearest = b - a;
    dist.push_back(std::abs(nearest));
    turn += std::pow(nearest / std::abs(nearest), 4);
  }
  std::nth_element(dist.begin(), dist.begin() + dist.size() / 2, dist.end());
  const double square = dist[dist.size() / 2];
  C c = std::polar(square, std::arg(turn) / 4), d = 0;

  const auto count = [&](const C& x, const C& origin) {  // squares from the origin to x, whole numbers
    const C y = x - origin, n = (std::conj(c) * y - d * std::conj(y)) / (std::norm(c) - std::norm(d));
    return C(std::round(n.real()), std::round(n.imag()));
  };
  const auto off = [&](const C& x, const C& origin) {
    const C n = count(x, origin);
    return std::abs(x - origin - c * n - d * std::conj(n));
  };
  const auto fits = [&](const C& origin, double tolerance) {
    std::vector<C> on;
    for (const C& x : p)
      if (off(x, origin) < tolerance) on.push_back(x);
    return on;
  };
  C origin = *std::max_element(p.begin(), p.end(), [&](const C& a, const C& b) {
    return fits(a, 0.1 * square).size() < fits(b, 0.1 * square).size();
  });

  // Least squares for origin, c and d with the corners that fit so far.
  Checkerboard board;
  for (const double tolerance : {0.1, 0.05, 0.02, 0.02, 0.02}) {
    const std::vector<C> on = fits(origin, tolerance * square);
    Eigen::MatrixX3cd m(on.size(), 3);
    for (size_t i = 0; i < on.size(); ++i) {
      const C n = count(on[i], origin);
      m.row(i) << 1, n, std::conj(n);
    }
    const Eigen::VectorXcd rhs = Eigen::Map<const Eigen::VectorXcd>(on.data(), on.size());
    const Eigen::Vector3cd x = m.colPivHouseholderQr().solve(rhs);
    origin = x[0], c = x[1], d = x[2];
    board = {std::abs(c), std::abs(d) / std::abs(c), (m * x - rhs).norm() / std::sqrt(2. * on.size()), int(on.size())};
  }
  return board;
}

std::vector<Plane> find_planes(std::vector<Vec3> points, double tolerance, int min_points) {
  std::mt19937 rng(0);
  Vec3 middle = Vec3::Zero();
  for (const Vec3& p : points) middle += p / double(points.size());

  std::vector<Plane> planes;
  while (int(points.size()) >= min_points) {
    const auto near = [&](const Vec3& normal, const Vec3& centre) {
      std::vector<Vec3> in;
      for (const Vec3& p : points)
        if (std::abs(normal.dot(p - centre)) < tolerance) in.push_back(p);
      return in;
    };
    // RANSAC: the plane through three random points that has the most points on it.
    std::uniform_int_distribution<size_t> pick(0, points.size() - 1);
    std::vector<Vec3> best;
    for (int i = 0; i < 2000; ++i) {
      const Vec3 a = points[pick(rng)], n = (points[pick(rng)] - a).cross(points[pick(rng)] - a);
      if (n.norm() < 1) continue;  // too close together, or on a line
      std::vector<Vec3> in = near(n.normalized(), a);
      if (in.size() > best.size()) best = std::move(in);
    }
    if (int(best.size()) < min_points) break;
    // Least squares, repeated because a better plane has other points near it.
    Plane plane;
    for (int i = 0; i < 5; ++i) {
      Eigen::MatrixX3d m(best.size(), 3);
      for (size_t k = 0; k < best.size(); ++k) m.row(k) = best[k];
      plane.centre = m.colwise().mean();
      const Eigen::JacobiSVD<Eigen::MatrixX3d> svd(m.rowwise() - plane.centre.transpose(), Eigen::ComputeThinV);
      plane.normal = svd.matrixV().col(2);
      plane.points = int(best.size());
      plane.spread = svd.singularValues()[2] / std::sqrt(double(best.size()));
      best = near(plane.normal, plane.centre);
    }
    if (plane.normal.dot(plane.centre - middle) < 0) plane.normal = -plane.normal;
    planes.push_back(plane);
    std::erase_if(points, [&](const Vec3& p) { return std::abs(plane.normal.dot(p - plane.centre)) < tolerance; });
  }
  return planes;
}

double thickness(const Plane& a, const Plane& b) {
  if (a.normal.dot(b.normal) > -std::cos(2 * M_PI / 180)) return 0;
  return (a.normal - b.normal).normalized().dot(a.centre - b.centre);
}

}  // namespace mvi
