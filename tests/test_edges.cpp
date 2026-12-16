// Fitting a CAD model to made-up photos of a part that differs from it by known amounts.
#include "edges.hpp"

#include <gtest/gtest.h>

#include <cstdint>
#include <fstream>
#include <map>
#include <opencv2/core/utility.hpp>
#include <opencv2/imgproc.hpp>

#include "made_up_rig.hpp"

using namespace mvi;

namespace {

constexpr double kTone = 1.8;  // the made-up camera's tone curve

// A flange with a tube beside its middle, and a hole through both. The tube is off-centre, so the part has no symmetry.
struct Part {
  double flange, tube, hole;  // diameters
  double step, top;           // heights of the flange and of the tube's end
};
constexpr Part kCad = {40, 24, 10, 8, 20}, kReal = {40.10, 23.85, 10.12, 8.08, 19.90};
constexpr double kBeside = 3;

std::string write_stl(const Part& p) {
  std::vector<Triangle> triangles;
  const auto quad = [&](const Vec3& a, const Vec3& b, const Vec3& c, const Vec3& d) {
    triangles.push_back({a, b, c});
    triangles.push_back({a, c, d});
  };
  const auto pipe = [&](double x, double outer, double z0, double z1, bool underside) {
    constexpr int n = 120;
    for (int i = 0; i < n; ++i) {
      const auto ring = [&](int k, double x0, double d, double z) {
        return Vec3(x0 + d / 2 * std::cos(2 * M_PI * k / n), d / 2 * std::sin(2 * M_PI * k / n), z);
      };
      const Vec3 a = ring(i, x, outer, z0), b = ring(i + 1, x, outer, z0), c = ring(i + 1, x, outer, z1), d = ring(i, x, outer, z1);
      const Vec3 e = ring(i, 0, p.hole, z0), f = ring(i + 1, 0, p.hole, z0), g = ring(i + 1, 0, p.hole, z1), h = ring(i, 0, p.hole, z1);
      quad(a, b, c, d), quad(f, e, h, g), quad(d, c, g, h);  // outside, inside, top
      if (underside) quad(b, a, e, f);
    }
  };
  pipe(0, p.flange, 0, p.step, true);
  pipe(kBeside, p.tube, p.step, p.top, false);  // it stands on the flange
  const std::string path = testing::TempDir() + "flange.stl";
  std::ofstream out(path, std::ios::binary);
  const uint32_t n = uint32_t(triangles.size());
  out << std::string(80, ' ');
  out.write(reinterpret_cast<const char*>(&n), 4);
  for (const Triangle& t : triangles) {
    float v[12] = {};
    for (int k = 0; k < 9; ++k) v[3 + k] = float(t[k / 3][k % 3]);
    out.write(reinterpret_cast<const char*>(v), 48);
    out.write("\0\0", 2);
  }
  return path;
}

// Does a line hit the part? Along the line, the part is what lies inside the outer cylinders but not inside the hole.
bool hits(const Part& p, const Vec3& o, const Vec3& d) {
  const auto inside = [&](double x, double diameter, double z0, double z1) -> std::pair<double, double> {
    const double a = d.head<2>().squaredNorm(), b = (o[0] - x) * d[0] + o[1] * d[1];
    const double c = (o[0] - x) * (o[0] - x) + o[1] * o[1] - diameter * diameter / 4, root = b * b - a * c;
    if (root <= 0) return {1, 0};
    const double s = (z0 - o[2]) / d[2], t = (z1 - o[2]) / d[2];
    return {std::max((-b - std::sqrt(root)) / a, std::min(s, t)), std::min((-b + std::sqrt(root)) / a, std::max(s, t))};
  };
  const auto hole = inside(0, p.hole, -1, 100);
  for (const auto& [from, to] : {inside(0, p.flange, 0, p.step), inside(kBeside, p.tube, p.step, p.top)})
    if (from < to && (hole.first >= hole.second || from < hole.first || to > hole.second)) return true;
  return false;
}

// A white part before a dark turntable: brightness by coverage, blurred, and stored with the camera's tone curve.
cv::Mat1b photo_of(const Part& p, const Eigen::Isometry3d& table_from_part, const Rig& rig, int c, int s) {
  cv::Mat1f light(800, 800);
  const Eigen::Isometry3d back = table_from_part.inverse();
  for (int v = 0; v < light.rows; ++v)
    for (int u = 0; u < light.cols; ++u) {
      int hit = 0;
      for (const double dv : {-0.25, 0.25})
        for (const double du : {-0.25, 0.25}) {
          const Line l = line_of_sight(rig, c, s, {u + du, v + dv});
          hit += hits(p, back * l.origin(), back.linear() * l.direction());
        }
      light(v, u) = 0.02f + 0.7f * float(hit) / 4;
    }
  cv::GaussianBlur(light, light, {}, 1.3);
  cv::Mat1b photo(light.size());
  for (int i = 0; i < int(light.total()); ++i) {
    const double b = std::pow(light(i / light.cols, i % light.cols), 1 / kTone);  // on the standard sRGB curve
    photo(i / light.cols, i % light.cols) = cv::saturate_cast<uchar>(255 * (1.055 * std::pow(b, 1 / 2.4) - 0.055));
  }
  return photo;
}

}  // namespace

TEST(Edges, FindPositionAndSizesOfAPart) {
  Rig rig = ideal_rig();
  for (Lens& l : rig.lens) l = {14100, 400, 400, 0.3, 0.7};  // photos of 800 x 800 pixels are enough here
  Eigen::Isometry3d truth = Eigen::Isometry3d::Identity();
  truth.translate(Vec3(2, -1, 0.05));
  truth.rotate(Eigen::AngleAxisd(0.4, Vec3::UnitZ()) * Eigen::AngleAxisd(0.005, Vec3::UnitX()));
  std::vector<cv::Mat1b> photos(40);
  cv::parallel_for_(cv::Range(0, 40), [&](const cv::Range& r) {
    for (int i = r.start; i < r.end; ++i) photos[i] = photo_of(kReal, truth, rig, i / 8, i % 8 * 9);
  });

  const std::string stl = write_stl(kCad);
  const std::vector<Face> faces = find_faces(sample_stl(stl, 200000), 0.01);
  const Model model = load_model(stl, faces);
  Placement at{truth, std::vector<double>(model.face_count)};
  at.table_from_cad.translate(Vec3(0.3, -0.2, 0.2));
  at.table_from_cad.rotate(Eigen::AngleAxisd(0.015, Vec3(1, 1, 2).normalized()));
  EdgeFit fit;
  for (int round = 0; round < 6; ++round) {
    std::vector<OutlinePoint> points;
    for (int i = 0; i < 40; ++i)
      for (const OutlinePoint& p : find_outline(model, at, -1, photos[i], rig, i / 8, i % 8 * 9, kTone))
        if (p.found) points.push_back(p);
    fit = fit_to_outline(model, at, rig, points);
    printf("round %d: %zu edge points, typically %.4f mm from the model\n", round + 1, points.size(), fit.distance);
  }
  EXPECT_LT(fit.distance, 0.01);

  std::vector<Face> now = faces;
  for (size_t f = 0; f < faces.size(); ++f)
    if (faces[f].round) now[f].radius += (faces[f].hole ? -1 : 1) * at.offset[f];
    else now[f].centre += at.offset[f] * faces[f].direction;
  std::map<double, double> real = {{40, kReal.flange}, {24, kReal.tube}, {10, kReal.hole}, {8, kReal.step}, {20, kReal.top}, {12, kReal.top - kReal.step}};
  for (const Dimension& d : list_dimensions(faces)) {
    const double v = value(d, now, faces), expected = real.at(std::round(d.nominal));
    printf("%-13s CAD %5.2f, real %6.3f, measured %6.3f mm\n", d.name.c_str(), d.nominal, expected, v);
    EXPECT_NEAR(v, expected, 0.01);
  }
  // Its position: the middle of the flange, and the direction of its axis.
  const Eigen::Isometry3d error = truth.inverse() * at.table_from_cad;
  printf("position off by %.4f mm sideways, turned by %.3f degrees\n", error.translation().head<2>().norm(),
         Eigen::AngleAxisd(error.linear()).angle() * 180 / M_PI);
  EXPECT_LT(error.translation().head<2>().norm(), 0.01);
  EXPECT_LT(Eigen::AngleAxisd(error.linear()).angle(), 0.001);
}
