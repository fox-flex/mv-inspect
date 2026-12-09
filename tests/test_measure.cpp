// The checkerboard fit and the face finder on made-up points with known answers.
#include <gtest/gtest.h>

#include <Eigen/Geometry>
#include <random>

#include "mv_inspect.hpp"

using namespace mvi;

TEST(Checkerboard, FindsTheSquareSizeOfAStretchedPrintDespiteFalseCorners) {
  std::mt19937 rng(1);
  std::normal_distribution<double> noise(0, 0.03);
  std::uniform_real_distribution<double> anywhere(-290, 290);
  const Eigen::Rotation2Dd turn(0.07);
  std::vector<Vec3> corners;
  for (int i = -12; i <= 12; ++i)
    for (int j = -12; j <= 12; ++j) {
      const Eigen::Vector2d p = turn * Eigen::Vector2d(25.4 * 1.0015 * i + 3, 25.4 * 0.9985 * j - 8);
      if (p.norm() > 230 && p.norm() < 295) corners.push_back({p[0] + noise(rng), p[1] + noise(rng), 0.1});
    }
  const int real = int(corners.size());
  for (int i = 0; i < 15; ++i) corners.push_back({anywhere(rng), anywhere(rng), 0});

  const Checkerboard board = fit_checkerboard(corners);
  printf("%d of %zu corners on the grid, square %.4f mm, stretched by %.3f %%\n", board.corners, corners.size(),
         board.square, 100 * board.stretch);
  EXPECT_NEAR(board.square, 25.4, 0.001);
  EXPECT_NEAR(board.stretch, 0.0015, 0.0001);
  EXPECT_NEAR(board.corners, real, 3);
  EXPECT_NEAR(board.spread, 0.03, 0.005);
}

TEST(Planes, MeasuresABoxDespiteStrayPoints) {
  std::mt19937 rng(2);
  std::normal_distribution<double> noise(0, 0.05);
  std::uniform_real_distribution<double> u(-0.5, 0.5);
  const Eigen::Matrix3d R = Eigen::AngleAxisd(0.4, Vec3(1, 2, 3).normalized()).toRotationMatrix();
  const Vec3 size(16, 10, 50);
  std::vector<Vec3> points;
  for (int axis = 0; axis < 3; ++axis)
    for (const double side : {-0.5, 0.5})
      for (int i = 0; i < 400; ++i) {
        Vec3 p(u(rng), u(rng), u(rng));
        p[axis] = side;
        p = p.cwiseProduct(size);
        p[axis] += noise(rng);
        points.push_back(R * p);
      }
  for (int i = 0; i < 300; ++i) points.push_back(R * (1.3 * Vec3(u(rng), u(rng), u(rng)).cwiseProduct(size)));

  const std::vector<Plane> planes = find_planes(points, 0.15, 200);
  ASSERT_EQ(planes.size(), 6u);
  std::vector<double> found;
  for (size_t i = 0; i < 6; ++i)
    for (size_t j = i + 1; j < 6; ++j)
      if (const double t = thickness(planes[i], planes[j]); t > 0) found.push_back(t);
  std::sort(found.begin(), found.end());
  ASSERT_EQ(found.size(), 3u);
  printf("box of 10 x 16 x 50 mm measured as %.3f x %.3f x %.3f mm\n", found[0], found[1], found[2]);
  EXPECT_NEAR(found[0], 10, 0.02);
  EXPECT_NEAR(found[1], 16, 0.02);
  EXPECT_NEAR(found[2], 50, 0.02);
}
