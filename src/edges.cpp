#include "edges.hpp"

#include <Eigen/Dense>
#include <algorithm>
#include <cmath>
#include <limits>
#include <map>

namespace mvi {
namespace {

constexpr double kSpacing = 0.5;  // mm between two points on the outline
constexpr double kLoose = 0.3;    // mm: how far a face is expected to be from the CAD model (standard deviation)
constexpr double kNoise = 0.03;   // mm: scatter of single edges. Only its ratio to kLoose matters
constexpr double kStraight = 5;   // px: an edge is used if the outline runs straight this far to both sides

// Depth of the model in every pixel of a photo. seen: pixel and depth of the model's corners.
cv::Mat1f depth_map(const Model& model, const std::vector<Vec3>& seen, const std::vector<bool>& faces_us, cv::Size size) {
  cv::Mat1f depth(size, std::numeric_limits<float>::max());
  for (size_t i = 0; i < model.facets.size(); ++i) {
    if (!faces_us[i]) continue;
    const Vec3 &a = seen[model.facets[i].corner[0]], &b = seen[model.facets[i].corner[1]], &c = seen[model.facets[i].corner[2]];
    const double area = (b[0] - a[0]) * (c[1] - a[1]) - (b[1] - a[1]) * (c[0] - a[0]);
    if (area == 0) continue;
    const int x0 = std::max(0, int(std::ceil(std::min({a[0], b[0], c[0]})))), x1 = std::min(size.width - 1, int(std::max({a[0], b[0], c[0]})));
    const int y0 = std::max(0, int(std::ceil(std::min({a[1], b[1], c[1]})))), y1 = std::min(size.height - 1, int(std::max({a[1], b[1], c[1]})));
    for (int y = y0; y <= y1; ++y)
      for (int x = x0; x <= x1; ++x) {
        const double v = ((x - a[0]) * (c[1] - a[1]) - (y - a[1]) * (c[0] - a[0])) / area;
        const double w = ((b[0] - a[0]) * (y - a[1]) - (b[1] - a[1]) * (x - a[0])) / area;
        if (v < 0 || w < 0 || v + w > 1) continue;
        depth(y, x) = std::min(depth(y, x), float(a[2] + v * (b[2] - a[2]) + w * (c[2] - a[2])));
      }
  }
  return depth;
}

// How much a point on an edge moves in direction m when the faces beside it move outwards by 1 mm.
Eigen::Vector2d effect(const OutlinePoint& p, const Vec3& m) {
  if (p.face[0] == p.face[1]) return {1, 0};  // the outline of a round face
  Eigen::Matrix<double, 3, 2> N;  // the edge stays where both faces meet
  N << p.normal[0], p.normal[1];
  return (N.transpose() * N + 0.01 * Eigen::Matrix2d::Identity()).ldlt().solve(N.transpose() * m);
}

// The point itself. The outline of a round face is where the line of sight touches the true cylinder, not its facets.
Vec3 place(const Model& model, const OutlinePoint& p, const Vec3& m) {
  if (p.face[0] != p.face[1] || p.face[0] >= int(model.faces.size()) || !model.faces[p.face[0]].round) return p.x;
  const Face& f = model.faces[p.face[0]];
  return f.centre + (p.x - f.centre).dot(f.direction) * f.direction + (f.hole ? -1 : 1) * f.radius * m;
}

}  // namespace

Model load_model(const std::string& stl, const std::vector<Face>& faces) {
  Model model;
  model.faces = faces;
  std::map<std::array<long, 3>, int> index;
  std::map<std::pair<int, int>, std::vector<int>> between;
  for (const Triangle& t : read_stl(stl)) {
    Model::Facet f;
    for (int k = 0; k < 3; ++k) {
      const std::array<long, 3> key = {std::lround(t[k][0] * 1e4), std::lround(t[k][1] * 1e4), std::lround(t[k][2] * 1e4)};
      const auto [it, is_new] = index.try_emplace(key, int(model.corners.size()));
      if (is_new) model.corners.push_back(t[k]);
      f.corner[k] = it->second;
    }
    if (f.corner[0] == f.corner[1] || f.corner[1] == f.corner[2] || f.corner[2] == f.corner[0]) continue;
    f.normal = (t[1] - t[0]).cross(t[2] - t[0]).normalized();
    const Vec3 middle = (t[0] + t[1] + t[2]) / 3;
    f.face = -1;
    for (size_t k = 0; k < faces.size() && f.face < 0; ++k)
      if (std::abs(offset(faces[k], middle)) < 0.05 && outward(faces[k], middle).dot(f.normal) > 0.99) f.face = int(k);
    for (int k = 0; k < 3; ++k) {
      const int a = f.corner[k], b = f.corner[(k + 1) % 3];
      between[{std::min(a, b), std::max(a, b)}].push_back(int(model.facets.size()));
    }
    model.facets.push_back(f);
  }
  std::vector<std::vector<int>> beside(model.facets.size());
  for (const auto& [corners, facets] : between) {
    if (facets.size() != 2) continue;
    model.edges.push_back({corners.first, corners.second, {facets[0], facets[1]}});
    beside[facets[0]].push_back(facets[1]), beside[facets[1]].push_back(facets[0]);
  }
  model.face_count = int(faces.size());
  for (size_t i = 0; i < model.facets.size(); ++i) {  // the other pieces: everything connected gets one number
    if (model.facets[i].face >= 0) continue;
    std::vector<int> open = {int(i)};
    model.facets[i].face = model.face_count;
    while (!open.empty()) {
      const int f = open.back();
      open.pop_back();
      for (const int g : beside[f])
        if (model.facets[g].face < 0) model.facets[g].face = model.face_count, open.push_back(g);
    }
    ++model.face_count;
  }
  return model;
}

std::vector<OutlinePoint> find_outline(const Model& model, const Placement& at, int stands_on, const cv::Mat1b& photo, const Rig& rig,
                                       int c, int s, double tone) {
  const Vec3 eye = at.table_from_cad.inverse() * line_of_sight(rig, c, s, {0, 0}).origin();
  const Vec3 axis = at.table_from_cad.linear().transpose() * line_of_sight(rig, c, s, {rig.lens[c][1], rig.lens[c][2]}).direction();
  const auto pixel_of = [&](const Vec3& x) { return project(rig, c, s, at.table_from_cad * x); };
  std::vector<Vec3> seen;
  for (const Vec3& x : model.corners) {
    const Eigen::Vector2d p = pixel_of(x);
    seen.push_back({p[0], p[1], (x - eye).dot(axis)});
  }
  std::vector<bool> faces_us;
  for (const Model::Facet& f : model.facets) faces_us.push_back(f.normal.dot(eye - model.corners[f.corner[0]]) > 0);
  const cv::Mat1f depth = depth_map(model, seen, faces_us, photo.size());

  std::vector<OutlinePoint> points;
  double next = 0;  // mm to the next point
  for (const Model::Edge& e : model.edges) {
    if (faces_us[e.facet[0]] == faces_us[e.facet[1]]) continue;  // the outline runs between a visible and a hidden facet
    if (model.facets[e.facet[0]].face == stands_on || model.facets[e.facet[1]].face == stands_on) continue;
    const Model::Facet& front = model.facets[faces_us[e.facet[0]] ? e.facet[0] : e.facet[1]];
    const Vec3 &a = model.corners[e.a], &b = model.corners[e.b];
    const Vec3 inside = seen[front.corner[0]] + seen[front.corner[1]] + seen[front.corner[2]];
    const double length = (b - a).norm();
    for (; next < length; next += kSpacing) {
      OutlinePoint p{c, s, a + next / length * (b - a), (b - a) / length, {}, {}, {}, {}, false};
      for (const int k : {0, 1}) {
        const Model::Facet& f = model.facets[e.facet[k]];
        p.face[k] = f.face, p.normal[k] = f.face < int(model.faces.size()) ? outward(model.faces[f.face], p.x) : f.normal;
      }
      const Eigen::Vector2d there = pixel_of(p.x), along = (pixel_of(p.x + 0.1 * p.along) - pixel_of(p.x - 0.1 * p.along)).normalized();
      if (!cv::Rect2d(20, 20, photo.cols - 40, photo.rows - 40).contains(cv::Point2d(there[0], there[1]))) continue;
      p.across = Eigen::Vector2d(-along[1], along[0]);
      if (p.across.dot(inside.head<2>() / 3 - there) > 0) p.across = -p.across;
      // The model must cover the inner side and nothing the outer side, also a little further along the edge. This leaves
      // out corners, which look rounder than they are, and edges behind another part of the model.
      const double here = (p.x - eye).dot(axis);
      bool clear = true;
      for (const double t : {-kStraight, 0., kStraight}) {
        const auto depth_at = [&](const Eigen::Vector2d& q) { return depth(int(std::lround(q[1])), int(std::lround(q[0]))); };
        clear &= depth_at(there + t * along - 2 * p.across) < here + 1 && depth_at(there + t * along + 2 * p.across) > here + 1;
      }
      if (!clear) continue;

      // Look for the edge where the faces are now, not where the CAD model has them.
      const Vec3 sight = (p.x - eye).normalized();
      Vec3 m = sight.cross(p.along).normalized();
      if ((pixel_of(p.x + 0.1 * m) - there).dot(p.across) < 0) m = -m;
      const double moved = effect(p, m).dot(Eigen::Vector2d(at.offset[p.face[0]], at.offset[p.face[1]]));
      const Eigen::Vector2d expected = pixel_of(place(model, p, m) + moved * m);
      if (const auto found = find_edge(read_profile(photo, expected, p.across), tone)) p.pixel = expected + *found * p.across, p.found = true;
      points.push_back(p);
    }
    next -= length;
  }
  return points;
}

EdgeFit fit_to_outline(const Model& model, Placement& at, const Rig& rig, const std::vector<OutlinePoint>& points) {
  const int n = 6 + int(at.offset.size());
  Vec3 middle = Vec3::Zero();
  for (const Vec3& x : model.corners) middle += x / double(model.corners.size());
  EdgeFit fit;
  std::vector<Line> lines;
  for (const OutlinePoint& p : points) lines.push_back(line_of_sight(rig, p.camera, p.step, p.pixel));
  double spread = 1;
  Eigen::MatrixXd inverse, pull, weight;  // the last two by face and camera
  for (int round = 0; round < 10; ++round) {
    const Eigen::Isometry3d cad_from_table = at.table_from_cad.inverse();
    Eigen::MatrixXd A = Eigen::MatrixXd::Zero(n, n);
    Eigen::VectorXd b = Eigen::VectorXd::Zero(n);
    pull = weight = Eigen::MatrixXd::Zero(at.offset.size(), rig.camera.size());
    std::vector<double> size;
    for (size_t i = 0; i < points.size(); ++i) {
      const OutlinePoint& p = points[i];
      // The found edge and the eye span a plane. m is its normal, pointing away from the part.
      const Vec3 eye = cad_from_table * lines[i].origin(), sight = cad_from_table.linear() * lines[i].direction();
      Vec3 m = sight.cross(p.along).normalized();
      const Line outside = line_of_sight(rig, p.camera, p.step, p.pixel + 10 * p.across);
      if (m.dot(cad_from_table.linear() * outside.direction()) < 0) m = -m;
      const Vec3 x = place(model, p, m);
      const Eigen::Vector2d e = effect(p, m);
      const double r = m.dot(eye - x) - e[0] * at.offset[p.face[0]] - e[1] * at.offset[p.face[1]];
      const double w = 1 / (1 + r * r / (4 * spread * spread));  // robust: wrong edges count little
      // Eight unknowns matter for this point: turn and move of the part, and the offsets of two faces.
      const std::array<int, 8> at_row = {0, 1, 2, 3, 4, 5, 6 + p.face[0], 6 + p.face[1]};
      Eigen::Matrix<double, 8, 1> row;
      row << (x - middle).cross(m), m, e;
      for (int i = 0; i < 8; ++i) {
        b[at_row[i]] += w * r * row[i];
        for (int j = 0; j < 8; ++j) A(at_row[i], at_row[j]) += w * row[i] * row[j];
      }
      for (const int k : {0, 1}) pull(p.face[k], p.camera) += w * e[k] * r, weight(p.face[k], p.camera) += w * e[k] * e[k];
      size.push_back(std::abs(r));
    }
    for (int f = 6; f < n; ++f) A(f, f) += std::pow(kNoise / kLoose, 2), b[f] -= std::pow(kNoise / kLoose, 2) * at.offset[f - 6];
    for (int k = 0; k < 6; ++k) A(k, k) += 1e-3;  // holds a round part that could turn freely about its axis
    inverse = A.inverse();
    const Eigen::VectorXd step = inverse * b;
    const Vec3 turn = step.head<3>(), move = step.segment<3>(3);
    Eigen::Isometry3d T = Eigen::Isometry3d::Identity();
    T.translate(middle + move);
    if (turn.norm() > 0) T.rotate(Eigen::AngleAxisd(turn.norm(), turn.normalized()));
    T.translate(-middle);
    at.table_from_cad = at.table_from_cad * T;
    for (int f = 6; f < n; ++f) at.offset[f - 6] += step[f];
    std::nth_element(size.begin(), size.begin() + size.size() / 2, size.end());
    spread = std::max(1.4826 * size[size.size() / 2], 0.005);
  }
  fit.distance = spread / 1.4826;
  for (int f = 0; f < int(at.offset.size()); ++f) {
    fit.scatter.push_back(spread * std::sqrt(inverse(6 + f, 6 + f)));
    std::vector<double> off;  // where each camera alone would put this face, as seen from the common solution
    for (int c = 0; c < int(rig.camera.size()); ++c)
      if (weight(f, c) > 100) off.push_back(pull(f, c) / weight(f, c));
    double mean = 0, square = 0;
    for (const double o : off) mean += o / double(off.size());
    for (const double o : off) square += (o - mean) * (o - mean);
    fit.by_cameras.push_back(off.size() < 2 ? 0 : std::sqrt(square / double((off.size() - 1) * off.size())));
  }
  return fit;
}

}  // namespace mvi
