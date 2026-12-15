// Builds the dense cloud of a part from the photos of a solved scan.
//
//   dense <folder with rig.json> <folder with the photos> <radius> <height> [first step: 0, 1 or 2]
//
// Radius and height of the part in mm, seen from the turntable's centre. Every third turntable step is used, from all
// five cameras: 120 photos at half resolution. Another first step gives another 120 photos. Writes dense.ply (points
// with surface directions, mm).
#include <Eigen/Geometry>
#include <algorithm>
#include <chrono>
#include <cstdio>
#include <fstream>
#include <opencv2/imgcodecs.hpp>
#include <opencv2/imgproc.hpp>

#include "mv_inspect.hpp"
#include "stereo.hpp"

using namespace mvi;
using Eigen::Vector3f;

namespace {

constexpr float kScale = 0.5f;

Eigen::Isometry3d isometry(const Pose& p) {
  const Vec3 r(p[0], p[1], p[2]);
  return Eigen::Translation3d(p[3], p[4], p[5]) * Eigen::AngleAxisd(r.norm(), r.norm() > 0 ? Vec3(r.normalized()) : Vec3::UnitZ());
}

// The part of a photo that shows a cylinder around the part, without lens distortion and at half resolution.
View cut_out(const Rig& rig, int c, int s, const std::string& photos, double radius, double height) {
  const Eigen::Isometry3d T = isometry(rig.camera[c]) * isometry(rig.step[s]);
  const Lens& l = rig.lens[c];
  const double f = l[0], cx = l[1] + rig.shake[c][s][0], cy = l[2] + rig.shake[c][s][1];
  Eigen::AlignedBox2d box;
  for (double a = 0; a < 2 * M_PI; a += 0.2)
    for (const double z : {0., height}) {
      const Vec3 x = T * Vec3(radius * std::cos(a), radius * std::sin(a), z);
      box.extend(Eigen::Vector2d(f * x[0] / x[2] + cx, f * x[1] / x[2] + cy));
    }
  const Eigen::Vector2i corner = (box.min().array() - 20).floor().cast<int>();
  const cv::Size size(int(box.sizes()[0]) / 2 * 2 + 40, int(box.sizes()[1]) / 2 * 2 + 40);

  // For every pixel of the cut-out: where it is in the photo, with lens distortion.
  cv::Mat2f where(size);
  for (int y = 0; y < size.height; ++y)
    for (int x = 0; x < size.width; ++x) {
      const double u = (x + corner[0] - cx) / f, v = (y + corner[1] - cy) / f, r2 = u * u + v * v;
      const double d = 1 + r2 * (l[3] + r2 * l[4]);
      where(y, x) = {float(f * d * u + cx), float(f * d * v + cy)};
    }
  char name[32];
  snprintf(name, sizeof name, "/cam%d_%03d_img.jpg", c + 1, s * 5);
  const cv::Mat photo = cv::imread(photos + name, cv::IMREAD_GRAYSCALE);
  if (photo.empty()) throw std::runtime_error("cannot read " + photos + name);
  cv::Mat straight, small;
  cv::remap(photo, straight, where, cv::noArray(), cv::INTER_CUBIC);
  cv::resize(straight, small, {}, kScale, kScale, cv::INTER_AREA);

  View view;
  small.convertTo(view.image, CV_32F);
  view.K << float(f * kScale), 0, float((cx - corner[0] + 0.5) * kScale - 0.5), 0, float(f * kScale),
      float((cy - corner[1] + 0.5) * kScale - 0.5), 0, 0, 1;
  view.R = T.linear().cast<float>();
  view.t = T.translation().cast<float>();
  return view;
}

// The photos to compare each photo with: those that see the part from a direction 7 to 35 degrees apart, preferably
// about 15. Closer ones say little about depth, farther ones look too different.
std::vector<std::vector<int>> choose_others(const std::vector<View>& views, float height) {
  const Vector3f middle(0, 0, height / 2);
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

void write_ply(const std::string& path, const std::vector<SurfacePoint>& points) {
  std::ofstream out(path, std::ios::binary);
  out << "ply\nformat binary_little_endian 1.0\nelement vertex " << points.size();
  for (const char* p : {"x", "y", "z", "nx", "ny", "nz"}) out << "\nproperty float " << p;
  out << "\nend_header\n";
  out.write(reinterpret_cast<const char*>(points.data()), std::streamsize(points.size() * sizeof(SurfacePoint)));
}

}  // namespace

int main(int argc, char** argv) {
  if (argc != 5 && argc != 6) {
    fprintf(stderr, "usage: dense <folder with rig.json> <folder with the photos> <radius> <height> [first step]\n");
    return 1;
  }
  const std::string dir = std::string(argv[1]) + "/";
  const float radius = std::stof(argv[3]), height = std::stof(argv[4]);
  const int first = argc > 5 ? std::stoi(argv[5]) : 0;
  const Rig rig = load_rig(dir + "rig.json");
  const auto start = std::chrono::steady_clock::now();
  const auto seconds = [&] { return std::chrono::duration<double>(std::chrono::steady_clock::now() - start).count(); };

  std::vector<View> views(5 * 24);
  cv::parallel_for_(cv::Range(0, int(views.size())), [&](const cv::Range& r) {
    for (int i = r.start; i < r.end; ++i) views[i] = cut_out(rig, i / 24, first + i % 24 * 3, argv[2], radius, height);
  });
  const std::vector<std::vector<int>> others = choose_others(views, height);
  printf("%zu photos read, %.0f s\n", views.size(), seconds());

  std::vector<DepthMap> maps;
  double filled = 0;
  const float reach = std::hypot(radius, height);
  for (size_t i = 0; i < views.size(); ++i) {
    std::vector<const View*> list;
    for (int j : others[i]) list.push_back(&views[j]);
    const float middle = views[i].t[2];  // distance to the turntable's centre along the viewing axis
    maps.push_back(match_views(views[i], list, middle - reach, middle + reach));
    filled += double(cv::countNonZero(maps.back().depth)) / double(maps.back().depth.total()) / double(views.size());
  }
  printf("depth found for %.0f %% of the pixels, %.0f s\n", 100 * filled, seconds());

  std::vector<SurfacePoint> cloud = thin_out(confirm(views, maps, others, 3, 0.2f), 0.15f);
  cloud = drop_seen_through(cloud, views, maps, 0.2f);
  std::erase_if(cloud, [&](const SurfacePoint& p) { return p.x.head<2>().norm() > radius || p.x[2] > height; });
  write_ply(dir + "dense.ply", cloud);
  printf("%zu points in dense.ply, %.0f s\n", cloud.size(), seconds());
}
