// LiDAR relative-pose factor between two sensor poses:
// T_pred = T_ci^-1 * T_cj, e_rot = Log(R_meas^T R_pred), e_tr = R_meas^T (t_pred - t_meas).
#pragma once

#include <Eigen/Core>
#include <Eigen/Geometry>
#include <g2o/core/base_binary_edge.h>
#include <g2o/core/base_unary_edge.h>

#include "G2oTypes.h"
#include "vio/vio_point_line_edge.h"

namespace gio {

class EdgeLidarRelative
    : public g2o::BaseBinaryEdge<6, Eigen::Matrix4d, ORB_SLAM3::VertexPose,
                                 ORB_SLAM3::VertexPose> {
 public:
  EIGEN_MAKE_ALIGNED_OPERATOR_NEW
  EdgeLidarRelative() = default;

  explicit EdgeLidarRelative(const Eigen::Matrix4d& T_ci_cj) : T_meas_(T_ci_cj) {
    setMeasurement(T_ci_cj);
  }

  /// When set, the measurement is in the body frame and the vertex poses are used directly, without
  /// the R_bc/t_bc sensor conversion.
  void setBodyRelative(bool value) { body_relative_ = value; }

  bool read(std::istream&) override { return false; }
  bool write(std::ostream&) const override { return false; }

  void computeError() override {
    const auto* vi = static_cast<const ORB_SLAM3::VertexPose*>(_vertices[0]);
    const auto* vj = static_cast<const ORB_SLAM3::VertexPose*>(_vertices[1]);
    Eigen::Matrix3d Rcw_i = Eigen::Matrix3d::Identity();
    Eigen::Matrix3d Rcw_j = Eigen::Matrix3d::Identity();
    Eigen::Vector3d tcw_i = Eigen::Vector3d::Zero();
    Eigen::Vector3d tcw_j = Eigen::Vector3d::Zero();
    if (body_relative_) {
      const ORB_SLAM3::ImuCamPose& pi = vi->estimate();
      const ORB_SLAM3::ImuCamPose& pj = vj->estimate();
      Rcw_i = pi.Rwb.transpose();
      tcw_i = -Rcw_i * pi.twb;
      Rcw_j = pj.Rwb.transpose();
      tcw_j = -Rcw_j * pj.twb;
    } else {
      BodyCameraPose(vi->estimate(), &Rcw_i, &tcw_i);
      BodyCameraPose(vj->estimate(), &Rcw_j, &tcw_j);
    }

    // BodyCameraPose returns world-to-sensor poses (Rcw, tcw); the relative transform T_ij = T_i^-1 T_j
    // is R_ij = Rcw_i * Rcw_j^T and t_ij = tcw_i - R_ij * tcw_j.
    const Eigen::Matrix3d R_pred = Rcw_i * Rcw_j.transpose();
    const Eigen::Vector3d t_pred = tcw_i - R_pred * tcw_j;
    const Eigen::Matrix3d R_meas = T_meas_.block<3, 3>(0, 0);
    const Eigen::Vector3d t_meas = T_meas_.block<3, 1>(0, 3);

    _error.head<3>() = ORB_SLAM3::LogSO3(R_meas.transpose() * R_pred);
    _error.tail<3>() = R_meas.transpose() * (t_pred - t_meas);
  }

  /// Residual Jacobians w.r.t. the two body-pose local updates, matching ImuCamPose::Update.
  void computeJacobians(Eigen::Matrix<double, 6, 6>* Ji, Eigen::Matrix<double, 6, 6>* Jj) {
    computeError();
    const Eigen::Matrix<double, 6, 1> base = _error;
    const double h = 1e-6;
    for (int side = 0; side < 2; ++side) {
      auto* v = const_cast<ORB_SLAM3::VertexPose*>(
          static_cast<const ORB_SLAM3::VertexPose*>(_vertices[side]));
      const ORB_SLAM3::ImuCamPose saved = v->estimate();
      for (int k = 0; k < 6; ++k) {
        double update[6] = {0.0, 0.0, 0.0, 0.0, 0.0, 0.0};
        update[k] = h;
        v->setEstimate(saved);
        v->oplus(update);
        computeError();
        if (side == 0) {
          (*Ji)(0, k) = (_error(0) - base(0)) / h;
          (*Ji)(1, k) = (_error(1) - base(1)) / h;
          (*Ji)(2, k) = (_error(2) - base(2)) / h;
          (*Ji)(3, k) = (_error(3) - base(3)) / h;
          (*Ji)(4, k) = (_error(4) - base(4)) / h;
          (*Ji)(5, k) = (_error(5) - base(5)) / h;
        } else {
          (*Jj)(0, k) = (_error(0) - base(0)) / h;
          (*Jj)(1, k) = (_error(1) - base(1)) / h;
          (*Jj)(2, k) = (_error(2) - base(2)) / h;
          (*Jj)(3, k) = (_error(3) - base(3)) / h;
          (*Jj)(4, k) = (_error(4) - base(4)) / h;
          (*Jj)(5, k) = (_error(5) - base(5)) / h;
        }
      }
      v->setEstimate(saved);
    }
    _error = base;
  }

  void linearizeOplus() override {
    Eigen::Matrix<double, 6, 6> Ji, Jj;
    computeJacobians(&Ji, &Jj);
    _jacobianOplusXi = Ji;
    _jacobianOplusXj = Jj;
  }

 private:
  Eigen::Matrix4d T_meas_ = Eigen::Matrix4d::Identity();
  bool body_relative_ = false;
};

/// One point-to-plane residual: source point and normal in the sensor frame, target map point in the
/// window world.  e = n_lidar . (p_lidar - T_lidar_world * q_world).
class EdgeLidarPlane
    : public g2o::BaseUnaryEdge<1, Eigen::Vector3d, ORB_SLAM3::VertexPose> {
 public:
  EIGEN_MAKE_ALIGNED_OPERATOR_NEW
  EdgeLidarPlane() = default;

  EdgeLidarPlane(const Eigen::Vector3d& source, const Eigen::Vector3d& normal)
      : source_(source), normal_(normal) {}

  /// When set, source point and normal are in the body frame and the LiDAR extrinsic is applied by
  /// the caller.
  void setBodyRelative(bool value) { body_relative_ = value; }

  bool read(std::istream&) override { return false; }
  bool write(std::ostream&) const override { return false; }

  void computeError() override {
    const auto* vertex = static_cast<const ORB_SLAM3::VertexPose*>(_vertices[0]);
    if (body_relative_) {
      const ORB_SLAM3::ImuCamPose& pose = vertex->estimate();
      const Eigen::Vector3d target_in_body = pose.Rwb.transpose() * (_measurement - pose.twb);
      _error(0) = normal_.dot(source_ - target_in_body);
      return;
    }
    Eigen::Matrix3d Rcw;
    Eigen::Vector3d tcw;
    BodyCameraPose(vertex->estimate(), &Rcw, &tcw);
    const Eigen::Vector3d target_in_sensor = Rcw * _measurement + tcw;
    _error(0) = normal_.dot(source_ - target_in_sensor);
  }

  /// Numeric 1x6 Jacobian w.r.t. the body-pose local update.
  void computeJacobian(Eigen::Matrix<double, 1, 6>* J) {
    computeError();
    const double base = _error(0);
    const double h = 1e-6;
    auto* vertex = const_cast<ORB_SLAM3::VertexPose*>(
        static_cast<const ORB_SLAM3::VertexPose*>(_vertices[0]));
    const ORB_SLAM3::ImuCamPose saved = vertex->estimate();
    for (int k = 0; k < 6; ++k) {
      double update[6] = {0.0, 0.0, 0.0, 0.0, 0.0, 0.0};
      update[k] = h;
      vertex->setEstimate(saved);
      vertex->oplus(update);
      computeError();
      (*J)(0, k) = (_error(0) - base) / h;
    }
    vertex->setEstimate(saved);
    _error(0) = base;
  }

  void linearizeOplus() override {
    Eigen::Matrix<double, 1, 6> J;
    computeJacobian(&J);
    _jacobianOplusXi = J;
  }

 private:
  Eigen::Vector3d source_ = Eigen::Vector3d::Zero();
  Eigen::Vector3d normal_ = Eigen::Vector3d::UnitZ();
  bool body_relative_ = false;
};


/// One point-to-plane residual of the joint trajectory map: `source_` is in the body frame,
/// `_measurement` and `normal_` are in the window world.
class EdgeBodyPlane
    : public g2o::BaseUnaryEdge<1, Eigen::Vector3d, ORB_SLAM3::VertexPose> {
 public:
  EIGEN_MAKE_ALIGNED_OPERATOR_NEW
  EdgeBodyPlane() = default;

  EdgeBodyPlane(const Eigen::Vector3d& source, const Eigen::Vector3d& normal)
      : source_(source), normal_(normal) {}

  bool read(std::istream&) override { return false; }
  bool write(std::ostream&) const override { return false; }

  void computeError() override {
    const auto* vertex = static_cast<const ORB_SLAM3::VertexPose*>(_vertices[0]);
    const ORB_SLAM3::ImuCamPose& pose = vertex->estimate();
    const Eigen::Vector3d world = pose.Rwb * source_ + pose.twb;
    _error(0) = normal_.dot(world - _measurement);
  }

  void computeJacobian(Eigen::Matrix<double, 1, 6>* J) {
    computeError();
    const double base = _error(0);
    const double h = 1e-6;
    auto* vertex = const_cast<ORB_SLAM3::VertexPose*>(
        static_cast<const ORB_SLAM3::VertexPose*>(_vertices[0]));
    const ORB_SLAM3::ImuCamPose saved = vertex->estimate();
    for (int k = 0; k < 6; ++k) {
      double update[6] = {0.0, 0.0, 0.0, 0.0, 0.0, 0.0};
      update[k] = h;
      vertex->setEstimate(saved);
      vertex->oplus(update);
      computeError();
      (*J)(0, k) = (_error(0) - base) / h;
    }
    vertex->setEstimate(saved);
    _error(0) = base;
  }

  void linearizeOplus() override {
    Eigen::Matrix<double, 1, 6> J;
    computeJacobian(&J);
    _jacobianOplusXi = J;
  }

 private:
  Eigen::Vector3d source_ = Eigen::Vector3d::Zero();
  Eigen::Vector3d normal_ = Eigen::Vector3d::UnitZ();
};

}  // namespace gio
