#include <ceres/ceres.h>
#include <ceres/rotation.h>

#include "mv_inspect.hpp"

namespace mvi {
namespace {

template <class T>
void transform(const T* pose, const T* x, T* out) {
  ceres::AngleAxisRotatePoint(pose, x, out);
  for (int i = 0; i < 3; ++i) out[i] += pose[3 + i];
}

template <class T>
void project(const T* lens, const T* camera, const T* step, const T* shake, const T* point, T* uv) {
  T world[3], c[3];
  transform(step, point, world);
  transform(camera, world, c);
  const T x = c[0] / c[2], y = c[1] / c[2], r2 = x * x + y * y;
  const T d = 1.0 + r2 * (lens[3] + r2 * lens[4]);
  uv[0] = lens[0] * d * x + lens[1] + shake[0];
  uv[1] = lens[0] * d * y + lens[2] + shake[1];
}

struct Reprojection {
  Eigen::Vector2d pixel;
  double noise;
  template <class T>
  bool operator()(const T* lens, const T* camera, const T* step, const T* shake, const T* point, T* res) const {
    project(lens, camera, step, shake, point, res);
    for (int i = 0; i < 2; ++i) res[i] = (res[i] - pixel[i]) / noise;
    return true;
  }
  static ceres::CostFunction* cost(const Eigen::Vector2d& pixel, double noise) {
    return new ceres::AutoDiffCostFunction<Reprojection, 2, 5, 6, 6, 2, 3>(new Reprojection{pixel, noise});
  }
};

// Seen from straight above, a longer focal length looks the same as a larger distance. So the last camera takes its
// focal length from the others, which are the same lens model at the same zoom stop.
struct SameFocalLength {
  double sigma;
  template <class T>
  bool operator()(const T* a, const T* b, const T* c, const T* d, const T* last, T* res) const {
    res[0] = (last[0] - (a[0] + b[0] + c[0] + d[0]) / 4.0) / sigma;
    return true;
  }
};

template <int N>
struct Prior {
  std::array<double, N> start, sigma;
  template <class T>
  bool operator()(const T* x, T* res) const {
    for (int i = 0; i < N; ++i) res[i] = (x[i] - start[i]) / sigma[i];
    return true;
  }
  static ceres::CostFunction* cost(std::array<double, N> start, std::array<double, N> sigma) {
    return new ceres::AutoDiffCostFunction<Prior, N, N>(new Prior{start, sigma});
  }
};

}  // namespace

Eigen::Vector2d project(const Rig& rig, int camera, int step, const Vec3& point) {
  Eigen::Vector2d uv;
  project(rig.lens[camera].data(), rig.camera[camera].data(), rig.step[step].data(), rig.shake[camera][step].data(),
          point.data(), uv.data());
  return uv;
}

BundleResult bundle_adjust(Rig& rig, std::vector<Vec3>& points, size_t n_table, const std::vector<Observation>& all,
                           double noise_px, const Priors& p, int threads) {
  const Rig start = rig;
  const std::vector<Vec3> start_points = points;
  std::vector<Observation> obs = all;
  BundleResult result;

  // First pass: every observation, with a robust loss. Second pass: outliers removed, plain least squares.
  for (const bool robust : {true, false}) {
    ceres::Problem problem;
    for (const Observation& o : obs)
      problem.AddResidualBlock(Reprojection::cost(o.pixel, noise_px), robust ? new ceres::HuberLoss(3.0) : nullptr,
                               rig.lens[o.camera].data(), rig.camera[o.camera].data(), rig.step[o.step].data(),
                               rig.shake[o.camera][o.step].data(), points[o.point].data());
    for (size_t c = 0; c < rig.lens.size(); ++c) {
      problem.AddResidualBlock(
          Prior<5>::cost(start.lens[c], {p.f * start.lens[c][0], p.centre, p.centre, p.k1, p.k2}), nullptr,
          rig.lens[c].data());
      for (Shake& s : rig.shake[c])
        problem.AddResidualBlock(Prior<2>::cost({0, 0}, {p.shake, p.shake}), nullptr, s.data());
    }
    problem.AddResidualBlock(
        new ceres::AutoDiffCostFunction<SameFocalLength, 1, 5, 5, 5, 5, 5>(new SameFocalLength{p.same_f}), nullptr,
        rig.lens[0].data(), rig.lens[1].data(), rig.lens[2].data(), rig.lens[3].data(), rig.lens[4].data());
    if (p.last_lens_known) problem.SetParameterBlockConstant(rig.lens.back().data());
    for (size_t i = 0; i < points.size(); ++i) {
      const Vec3& x = start_points[i];
      problem.AddResidualBlock(
          Prior<3>::cost({x[0], x[1], x[2]}, {p.loose, p.loose, i < n_table ? p.flat : p.loose}), nullptr,
          points[i].data());
    }
    // The turntable moves relative to the first step that has photos.
    const auto earlier = [](const Observation& a, const Observation& b) { return a.step < b.step; };
    problem.SetParameterBlockConstant(rig.step[std::min_element(obs.begin(), obs.end(), earlier)->step].data());

    ceres::Solver::Options options;
    options.linear_solver_type = ceres::DENSE_SCHUR;  // points are eliminated first, about 1200 unknowns remain
    options.max_num_iterations = 100;
    options.function_tolerance = 1e-7;
    options.num_threads = threads;
    ceres::Solver::Summary summary;
    ceres::Solve(options, &problem, &summary);
    result.converged = summary.termination_type == ceres::CONVERGENCE;

    if (robust) std::erase_if(obs, [&](const Observation& o) {
      return (project(rig, o.camera, o.step, points[o.point]) - o.pixel).norm() > 5 * noise_px;
    });
  }

  double sum = 0;
  for (const Observation& o : obs) sum += (project(rig, o.camera, o.step, points[o.point]) - o.pixel).squaredNorm();
  result.rms = std::sqrt(sum / (2 * obs.size()));
  result.outliers = int(all.size() - obs.size());
  return result;
}

Vec3 triangulate(const Rig& rig, const std::vector<Observation>& views) {
  Rig fixed = rig;
  Vec3 x = Vec3::Zero();  // the turntable's centre is a good enough start for anything standing on it
  ceres::Problem problem;
  for (const Observation& o : views) {
    double* blocks[] = {fixed.lens[o.camera].data(), fixed.camera[o.camera].data(), fixed.step[o.step].data(),
                        fixed.shake[o.camera][o.step].data()};
    problem.AddResidualBlock(Reprojection::cost(o.pixel, 1), nullptr, blocks[0], blocks[1], blocks[2], blocks[3],
                             x.data());
    for (double* block : blocks) problem.SetParameterBlockConstant(block);
  }
  ceres::Solver::Options options;
  options.linear_solver_type = ceres::DENSE_QR;
  options.function_tolerance = 1e-12;
  ceres::Solver::Summary summary;
  ceres::Solve(options, &problem, &summary);
  return x;
}

}  // namespace mvi
