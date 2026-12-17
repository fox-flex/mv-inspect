// Builds the dense cloud of an object of the DTU benchmark, to compare it with a precise 3D scan.
//
//   dense_dtu <data/dtu, from tools/download_dtu.py> <object: 1 or 6> <cloud.ply>
//
// The same stereo as build/dense. Here a robot arm held one camera at 49 known places, and the photos show the object with
// its surroundings.
#include <Eigen/Dense>
#include <chrono>
#include <cstdio>
#include <fstream>
#include <opencv2/imgcodecs.hpp>

#include "stereo.hpp"

using namespace mvi;

int main(int argc, char** argv) {
  if (argc != 4) {
    fprintf(stderr, "usage: dense_dtu <data/dtu> <object> <cloud.ply>\n");
    return 1;
  }
  const auto start = std::chrono::steady_clock::now();
  std::vector<View> views;
  for (int i = 1; i <= 49; ++i) {
    char photo[64], camera[64];
    snprintf(photo, sizeof photo, "/Rectified/scan%s/rect_%03d_3_r5000.png", argv[2], i);
    snprintf(camera, sizeof camera, "/Calibration/cal18/pos_%03d.txt", i);
    cv::Mat1f grey;
    cv::imread(std::string(argv[1]) + photo, cv::IMREAD_GRAYSCALE).convertTo(grey, CV_32F);
    std::ifstream in(std::string(argv[1]) + camera);
    Eigen::Matrix<double, 3, 4> P;
    for (int k = 0; k < 12; ++k) in >> P(k / 4, k % 4);
    if (grey.empty() || !in) throw std::runtime_error("cannot read photo or camera " + std::to_string(i));
    views.push_back(view_from_projection(grey, P));
  }

  // All cameras look at the same spot: the point closest to their viewing axes. What they see around it is reconstructed.
  Eigen::Matrix3f A = Eigen::Matrix3f::Zero();
  Eigen::Vector3f b = Eigen::Vector3f::Zero();
  for (const View& v : views) {
    const Eigen::Vector3f axis = v.R.row(2);
    const Eigen::Matrix3f across = Eigen::Matrix3f::Identity() - axis * axis.transpose();
    A += across, b += across * v.centre();
  }
  const Eigen::Vector3f centre = A.ldlt().solve(b);
  const float distance = (views[0].centre() - centre).norm(), mm_per_px = distance / views[0].K(0, 0);
  const float reach = float(views[0].image.cols) / 2 * mm_per_px;

  const auto cloud = reconstruct(views, choose_others(views, centre), centre, reach, 1.5f * mm_per_px);
  write_ply(argv[3], cloud);
  printf("object %s: %.0f mm away, %.2f mm per pixel, %zu points, %.0f s\n", argv[2], distance, mm_per_px, cloud.size(),
         std::chrono::duration<double>(std::chrono::steady_clock::now() - start).count());
}
