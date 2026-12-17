// Synthetic check of the point-line visual factor: two poses and projected 3-D points, one pose fixed
// and the other estimated from a perturbed initialisation.

#include <cmath>
#include <cstdio>
#include <vector>

#include <Eigen/Geometry>
#include <g2o/core/base_unary_edge.h>
#include <g2o/core/block_solver.h>
#include <g2o/core/optimization_algorithm_levenberg.h>
#include <g2o/core/sparse_optimizer.h>
#include <g2o/solvers/linear_solver_eigen.h>

#include "G2oTypes.h"
#include "vio/vio_point_line_edge.h"

namespace {

using ORB_SLAM3::ImuCamPose;
using ORB_SLAM3::VertexPose;

class EdgePosePrior : public g2o::BaseUnaryEdge<6, ImuCamPose, VertexPose> {
 public:
  EIGEN_MAKE_ALIGNED_OPERATOR_NEW
  bool read(std::istream&) override { return false; }
  bool write(std::ostream&) const override { return false; }

  void computeError() override {
    const auto* v = static_cast<const VertexPose*>(_vertices[0]);
    const ImuCamPose& E = v->estimate();
    _error.head<3>() = ORB_SLAM3::LogSO3(_measurement.Rwb.transpose() * E.Rwb);
    _error.tail<3>() = _measurement.twb - E.twb;
  }

  void linearizeOplus() override {
    auto* v = const_cast<VertexPose*>(static_cast<const VertexPose*>(_vertices[0]));
    computeError();
    const Eigen::Matrix<double, 6, 1> base = _error;
    const ImuCamPose saved = v->estimate();
    const double h = 1e-6;
    for (int k = 0; k < 6; ++k) {
      double update[6] = {0.0, 0.0, 0.0, 0.0, 0.0, 0.0};
      update[k] = h;
      v->setEstimate(saved);
      v->oplus(update);
      computeError();
      for (int r = 0; r < 6; ++r) {
        _jacobianOplusXi(r, k) = (_error(r) - base(r)) / h;
      }
    }
    v->setEstimate(saved);
    _error = base;
  }
};

ImuCamPose MakePose(const Eigen::Matrix3d& Rwc, const Eigen::Vector3d& twc) {
  ImuCamPose p;
  const std::vector<Eigen::Matrix3d> Rcw{Rwc.transpose()};
  const std::vector<Eigen::Vector3d> tcw{-Rwc.transpose() * twc};
  const std::vector<Eigen::Matrix3d> Rbc{Eigen::Matrix3d::Identity()};
  const std::vector<Eigen::Vector3d> tbc{Eigen::Vector3d::Zero()};
  p.SetParam(Rcw, tcw, Rbc, tbc, 0.0);
  return p;
}

Eigen::Vector2d Project(const Eigen::Matrix3d& Rwc, const Eigen::Vector3d& twc, const Eigen::Matrix3d& K,
                        const Eigen::Vector3d& Xw) {
  const Eigen::Vector3d Xc = Rwc.transpose() * (Xw - twc);
  return Eigen::Vector2d(K(0, 0) * Xc.x() / Xc.z() + K(0, 2),
                         K(1, 1) * Xc.y() / Xc.z() + K(1, 2));
}

}  // namespace

int main() {
  Eigen::Matrix3d K;
  K << 500.0, 0.0, 400.0, 0.0, 500.0, 300.0, 0.0, 0.0, 1.0;

  const Eigen::Matrix3d Rwc_i = Eigen::Matrix3d::Identity();
  const Eigen::Vector3d twc_i = Eigen::Vector3d::Zero();
  const Eigen::Matrix3d Rwc_j =
      Eigen::AngleAxisd(0.10, Eigen::Vector3d::UnitY()).toRotationMatrix();
  const Eigen::Vector3d twc_j(0.8, 0.05, 0.10);
  const ImuCamPose truth_i = MakePose(Rwc_i, twc_i);
  const ImuCamPose truth_j = MakePose(Rwc_j, twc_j);

  std::vector<Eigen::Vector4d> measurements;
  for (int ix = -2; ix <= 2; ++ix) {
    for (int iy = -1; iy <= 1; ++iy) {
      for (int iz = 6; iz <= 9; iz += 1) {
        const Eigen::Vector3d Xw(1.0 + 0.4 * ix, 0.3 * iy, 1.0 * iz);
        const Eigen::Vector2d a = Project(Rwc_i, twc_i, K, Xw);
        const Eigen::Vector2d b = Project(Rwc_j, twc_j, K, Xw);
        if (a.x() < 10 || a.x() > 790 || a.y() < 10 || a.y() > 590 ||
            b.x() < 10 || b.x() > 790 || b.y() < 10 || b.y() > 590) {
          continue;
        }
        measurements.emplace_back(a.x(), a.y(), b.x(), b.y());
      }
    }
  }
  std::printf("measurements %zu\n", measurements.size());
  if (measurements.size() < 15) {
    std::printf("FAIL: not enough points\n");
    return 1;
  }

  // Residual at the truth.
  gio::EdgePointLine probe(K);
  probe.setMeasurement(measurements.front());
  VertexPose vi_truth;
  vi_truth.setEstimate(truth_i);
  VertexPose vj_truth;
  vj_truth.setEstimate(truth_j);
  probe.setVertex(0, &vi_truth);
  probe.setVertex(1, &vj_truth);
  probe.computeError();
  const double truth_residual = probe.error().norm();
  std::printf("truth residual %.3e px\n", truth_residual);
  if (!(truth_residual < 1e-6)) {
    std::printf("FAIL: residual at truth\n");
    return 1;
  }

  // Estimate the j pose from a perturbed initialisation, with a prior on j.
  g2o::SparseOptimizer optimizer;
  auto* linear = new g2o::LinearSolverEigen<g2o::BlockSolverX::PoseMatrixType>();
  auto* solver = new g2o::OptimizationAlgorithmLevenberg(new g2o::BlockSolverX(linear));
  optimizer.setAlgorithm(solver);

  auto* vi = new VertexPose();
  vi->setId(0);
  vi->setEstimate(truth_i);
  vi->setFixed(true);
  optimizer.addVertex(vi);

  auto* vj = new VertexPose();
  vj->setId(1);
  ImuCamPose init = truth_j;
  init.Rwb = truth_j.Rwb * ORB_SLAM3::ExpSO3(0.03, -0.02, 0.04);
  init.twb += Eigen::Vector3d(0.06, -0.04, 0.03);
  vj->setEstimate(init);
  optimizer.addVertex(vj);

  auto* prior = new EdgePosePrior();
  prior->setVertex(0, vj);
  prior->setMeasurement(truth_j);
  Eigen::Matrix<double, 6, 6> info = Eigen::Matrix<double, 6, 6>::Zero();
  info.diagonal() << 1e4, 1e4, 1e4, 1e4, 1e4, 1e4;
  prior->setInformation(info);
  optimizer.addEdge(prior);

  for (const Eigen::Vector4d& m : measurements) {
    auto* e = new gio::EdgePointLine(K);
    e->setVertex(0, vi);
    e->setVertex(1, vj);
    e->setMeasurement(m);
    e->setInformation(Eigen::Matrix2d::Identity());
    optimizer.addEdge(e);
  }
  optimizer.initializeOptimization();
  optimizer.optimize(30);

  const ImuCamPose& est = vj->estimate();
  const double rot_err = ORB_SLAM3::LogSO3(truth_j.Rwb.transpose() * est.Rwb).norm();
  const double trans_err = (est.twb - truth_j.twb).norm();
  double max_residual = 0.0;
  for (const Eigen::Vector4d& m : measurements) {
    gio::EdgePointLine e(K);
    e.setMeasurement(m);
    e.setVertex(0, vi);
    e.setVertex(1, vj);
    e.computeError();
    max_residual = std::max(max_residual, e.error().norm());
  }
  std::printf("recovered: rot %.4f rad, trans %.4f m, max edge residual %.4f px\n", rot_err, trans_err,
              max_residual);
  const bool ok = rot_err < 0.02 && trans_err < 0.05 && max_residual < 0.05;
  std::printf(ok ? "PASS\n" : "FAIL\n");
  return ok ? 0 : 1;
}
