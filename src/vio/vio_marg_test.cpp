// Unit checks for the sliding-window marginalization module: prior edge error/Jacobian on one pose,
// and Schur complement, gradient and shift on a two-bias linear system.

#include <cmath>
#include <cstdio>

#include <Eigen/Geometry>
#include <g2o/core/optimizable_graph.h>

#include "G2oTypes.h"
#include "MarginalizationInfo.h"

namespace {

bool close(double a, double b, double tolerance) { return std::fabs(a - b) <= tolerance; }

double priorCost(const ORB_SLAM3::EdgeMarginalizationPrior& edge) {
  return 0.5 * edge.error().dot(edge.information() * edge.error());
}

}  // namespace

int main() {
  int failures = 0;

  // 1. One pose: error and Jacobian on the manifold.
  {
    const Eigen::Matrix3d R0 =
        Eigen::AngleAxisd(0.4, Eigen::Vector3d(0.3, -0.5, 0.8).normalized()).toRotationMatrix();
    const Eigen::Vector3d t0(1.0, -2.0, 0.5);
    ORB_SLAM3::ImuCamPose pose;
    pose.SetParam({R0.transpose()}, {-R0.transpose() * t0}, {Eigen::Matrix3d::Identity()},
                  {Eigen::Vector3d::Zero()}, 0.0);

    ORB_SLAM3::VertexPose vertex;
    vertex.setEstimate(pose);

    Eigen::Matrix<double, 6, 1> reference;
    reference.head<3>() = ORB_SLAM3::LogSO3(R0);
    reference.tail<3>() = t0;
    Eigen::Matrix<double, 6, 1> shift;
    shift << 0.01, -0.02, 0.03, 0.04, -0.05, 0.06;
    Eigen::Matrix<double, 6, 6> information = Eigen::Matrix<double, 6, 6>::Zero();
    for (int i = 0; i < 6; ++i) information(i, i) = 1.0 + i;

    ORB_SLAM3::EdgeMarginalizationPrior edge(information, shift, reference, {6});
    edge.setVertex(0, &vertex);
    edge.computeError();
    const Eigen::Matrix<double, 6, 1> error_at_reference = edge.error().head<6>();
    if (!(error_at_reference + shift).isZero(1e-12)) {
      std::printf("FAIL: prior edge error at the reference is not -shift\n");
      ++failures;
    }
    const Eigen::MatrixXd jac = edge.computeJacobian();
    if ((jac - Eigen::Matrix<double, 6, 6>::Identity()).cwiseAbs().maxCoeff() > 1e-12) {
      std::printf("FAIL: prior edge Jacobian at the reference is not the identity\n");
      ++failures;
    }

    // Body-frame update: Rwb <- Rwb*Exp(ur), twb <- twb + Rwb*ut.
    double update[6] = {0.05, -0.03, 0.02, 0.10, -0.20, 0.30};
    vertex.oplus(update);
    edge.computeError();
    Eigen::Matrix<double, 6, 1> expected;
    expected << update[0], update[1], update[2], update[3], update[4], update[5];
    expected -= shift;
    const Eigen::Matrix<double, 6, 1> error_moved = edge.error().head<6>();
    if ((error_moved - expected).norm() > 1e-9) {
      std::printf("FAIL: prior edge error after a body update: got %.6f %.6f %.6f %.6f %.6f %.6f\n",
                  error_moved[0], error_moved[1], error_moved[2], error_moved[3], error_moved[4],
                  error_moved[5]);
      ++failures;
    }

    // After rotation update, the translation Jacobian is R0^T R = Exp(ur).
    const Eigen::Matrix3d R_rel = R0.transpose() * vertex.estimate().Rwb;
    const Eigen::MatrixXd jac_moved = edge.computeJacobian();
    if ((jac_moved.block<3, 3>(3, 3) - R_rel).norm() > 1e-9) {
      std::printf("FAIL: prior edge translation Jacobian is not R_ref' R\n");
      ++failures;
    }
    // Finite-difference one translation column against the analytic block.
    {
      const ORB_SLAM3::ImuCamPose saved = vertex.estimate();
      double probe[6] = {0, 0, 0, 1e-6, 0, 0};
      vertex.oplus(probe);
      edge.computeError();
      const Eigen::Vector3d numeric = edge.error().segment<3>(3) - error_moved.segment<3>(3);
      vertex.setEstimate(saved);
      edge.computeError();
      if ((numeric / 1e-6 - jac_moved.block<3, 3>(3, 3).col(0)).norm() > 1e-6) {
        std::printf("FAIL: prior edge translation Jacobian disagrees with finite differences\n");
        ++failures;
      }
    }
    const double expected_cost = 0.5 * (error_moved.transpose() * information * error_moved)(0, 0);
    if (std::fabs(priorCost(edge) - expected_cost) > 1e-9) {
      std::printf("FAIL: prior edge cost is not 0.5 e' P e\n");
      ++failures;
    }
  }

  // 2. Two biases: Schur complement, gradient and shift.
  {
    ORB_SLAM3::VertexGyroBias bg0;
    bg0.setEstimate(Eigen::Vector3d(1.0, 0.0, 0.0));
    ORB_SLAM3::VertexGyroBias bg1;
    bg1.setEstimate(Eigen::Vector3d(2.0, 0.0, 0.0));

    ORB_SLAM3::EdgePriorGyro prior(Eigen::Vector3f::Zero());
    prior.setVertex(0, &bg0);
    prior.setInformation(4.0 * Eigen::Matrix3d::Identity());

    ORB_SLAM3::EdgeGyroRW random_walk;
    random_walk.setVertex(0, &bg0);
    random_walk.setVertex(1, &bg1);
    random_walk.setInformation(Eigen::Matrix3d::Identity());

    ORB_SLAM3::MarginalizationInfo info;
    info.addEdge(&prior, {});
    info.addEdge(&random_walk, {});
    info.addDropState(ORB_SLAM3::WindowState(0, ORB_SLAM3::WindowStateKind::GyroBias));

    std::vector<ORB_SLAM3::MarginalizationState> states = {
        {ORB_SLAM3::WindowState(0, ORB_SLAM3::WindowStateKind::GyroBias), &bg0},
        {ORB_SLAM3::WindowState(1, ORB_SLAM3::WindowStateKind::GyroBias), &bg1}};
    ORB_SLAM3::MarginalizationPrior frozen;
    if (!info.preMarginalize(states) || !info.marginalize(frozen) || !frozen.usable()) {
      std::printf("FAIL: the two-bias marginalization did not produce a usable prior\n");
      ++failures;
    } else {
      // Closed form for dropping bg0: H_out 0.8, b_out -1.6, shift -2, reference 2.
      const double h_out = frozen.info(0, 0);
      const double b_out = frozen.residual(0);
      const double shift = frozen.shift(0);
      const double reference = frozen.reference(0);
      if (!close(h_out, 0.8, 1e-9) || !close(b_out, -1.6, 1e-9) || !close(shift, -2.0, 1e-9) ||
          !close(reference, 2.0, 1e-9)) {
        std::printf("FAIL: Schur values H %.9f b %.9f shift %.9f ref %.9f (expected 0.8, -1.6, -2, 2)\n",
                    h_out, b_out, shift, reference);
        ++failures;
      }
      if (frozen.dimension() != 3 || frozen.states.size() != 1) {
        std::printf("FAIL: the prior should cover one 3-dof state, got dim %d, %zu states\n",
                    frozen.dimension(), frozen.states.size());
        ++failures;
      }

      // 2b) Feed the prior back with a new random walk and drop its state; bg1 is moved off the prior's
      // reference to exercise the P*delta term.  Closed form: H_out 4/9, b_out -4/3, shift -3, ref 3.
      bg1.setEstimate(Eigen::Vector3d(2.5, 0.0, 0.0));
      ORB_SLAM3::VertexGyroBias bg2;
      bg2.setEstimate(Eigen::Vector3d(3.0, 0.0, 0.0));
      ORB_SLAM3::EdgeGyroRW second_walk;
      second_walk.setVertex(0, &bg1);
      second_walk.setVertex(1, &bg2);
      second_walk.setInformation(Eigen::Matrix3d::Identity());

      ORB_SLAM3::MarginalizationInfo second;
      second.addPriorFactor(frozen, states, true);
      second.addEdge(&second_walk, {});
      second.addDropState(ORB_SLAM3::WindowState(1, ORB_SLAM3::WindowStateKind::GyroBias));

      std::vector<ORB_SLAM3::MarginalizationState> second_states = {
          {ORB_SLAM3::WindowState(1, ORB_SLAM3::WindowStateKind::GyroBias), &bg1},
          {ORB_SLAM3::WindowState(2, ORB_SLAM3::WindowStateKind::GyroBias), &bg2}};
      ORB_SLAM3::MarginalizationPrior frozen2;
      if (!second.preMarginalize(second_states) || !second.marginalize(frozen2) ||
          !frozen2.usable()) {
        std::printf("FAIL: feeding the first prior back did not produce a usable second prior\n");
        ++failures;
      } else {
        const double expected_h = 4.0 / 9.0;
        const double expected_b = -4.0 / 3.0;
        if (!close(frozen2.info(0, 0), expected_h, 1e-9) ||
            !close(frozen2.residual(0), expected_b, 1e-9) ||
            !close(frozen2.shift(0), -3.0, 1e-9) || !close(frozen2.reference(0), 3.0, 1e-9)) {
          std::printf("FAIL: second prior H %.9f b %.9f shift %.9f ref %.9f (expected %.9f, %.9f, -3, 3)\n",
                      frozen2.info(0, 0), frozen2.residual(0), frozen2.shift(0), frozen2.reference(0),
                      expected_h, expected_b);
          ++failures;
        }
      }
    }
  }

  std::printf(failures == 0 ? "PASS\n" : "FAIL: %d check(s)\n", failures);
  return failures == 0 ? 0 : 1;
}
