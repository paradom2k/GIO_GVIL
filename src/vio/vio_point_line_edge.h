// Point-to-epipolar-line visual factor as a g2o binary edge between two body poses.
// r_j = x_j^T (F x_i) / |F x_i|, r_i = x_i^T (F^T x_j) / |F^T x_j|, with F = K^-T [t_ji]x R_ji K^-1.
#pragma once

#include <algorithm>
#include <cmath>
#include <Eigen/Core>
#include <Eigen/Geometry>
#include <g2o/core/base_binary_edge.h>

#include "G2oTypes.h"

namespace gio {

inline Eigen::Matrix3d Skew(const Eigen::Vector3d& v) {
  Eigen::Matrix3d m;
  m << 0.0, -v.z(), v.y(), v.z(), 0.0, -v.x(), -v.y(), v.x(), 0.0;
  return m;
}

/// Camera-from-world pose of the left camera of an ImuCamPose, mirroring ImuCamPose::Update:
///   Rcw = Rcb * Rbw, tcw = Rcb * tbw + tcb, with Rcb = Rbc^T, tcb = -Rcb*tbc.
inline void BodyCameraPose(const ORB_SLAM3::ImuCamPose& p, Eigen::Matrix3d* Rcw, Eigen::Vector3d* tcw) {
  const Eigen::Matrix3d Rbc = p.Rbc.empty() ? Eigen::Matrix3d::Identity() : p.Rbc.front();
  const Eigen::Vector3d tbc = p.tbc.empty() ? Eigen::Vector3d::Zero() : p.tbc.front();
  const Eigen::Matrix3d Rcb = Rbc.transpose();
  const Eigen::Vector3d tcb = -Rcb * tbc;
  const Eigen::Matrix3d Rbw = p.Rwb.transpose();
  const Eigen::Vector3d tbw = -Rbw * p.twb;
  *Rcw = Rcb * Rbw;
  *tcw = Rcb * tbw + tcb;
}

class EdgePointLine : public g2o::BaseBinaryEdge<2, Eigen::Vector4d, ORB_SLAM3::VertexPose,
                                                ORB_SLAM3::VertexPose> {
 public:
  EIGEN_MAKE_ALIGNED_OPERATOR_NEW
  EdgePointLine() = default;

  explicit EdgePointLine(const Eigen::Matrix3d& K) { setK(K); }

  void setK(const Eigen::Matrix3d& K) {
    K_ = K;
    K_inv_ = K.inverse();
  }

  /// Camera <- sensor transform applied before forming the epipolar line; identity when the states
  /// are already camera poses.
  void setSensorToCamera(const Eigen::Matrix4d& T) { T_sc_ = T; }

  bool read(std::istream&) override { return false; }
  bool write(std::ostream&) const override { return false; }

  void computeError() override {
    const auto* vi = static_cast<const ORB_SLAM3::VertexPose*>(_vertices[0]);
    const auto* vj = static_cast<const ORB_SLAM3::VertexPose*>(_vertices[1]);
    Eigen::Matrix3d Rcw_i, Rcw_j;
    Eigen::Vector3d tcw_i, tcw_j;
    BodyCameraPose(vi->estimate(), &Rcw_i, &tcw_i);
    BodyCameraPose(vj->estimate(), &Rcw_j, &tcw_j);
    const Eigen::Matrix3d R_sc = T_sc_.block<3, 3>(0, 0);
    const Eigen::Vector3d t_sc = T_sc_.block<3, 1>(0, 3);
    Rcw_i = R_sc * Rcw_i;
    tcw_i = R_sc * tcw_i + t_sc;
    Rcw_j = R_sc * Rcw_j;
    tcw_j = R_sc * tcw_j + t_sc;
    const Eigen::Matrix3d R_ji = Rcw_j * Rcw_i.transpose();
    const Eigen::Vector3d t_ji = tcw_j - R_ji * tcw_i;
    const Eigen::Matrix3d E = Skew(t_ji) * R_ji;
    const Eigen::Matrix3d F = K_inv_.transpose() * E * K_inv_;
    const Eigen::Vector3d x_i(_measurement[0], _measurement[1], 1.0);
    const Eigen::Vector3d x_j(_measurement[2], _measurement[3], 1.0);
    const Eigen::Vector3d l_j = F * x_i;
    const Eigen::Vector3d l_i = F.transpose() * x_j;
    const double n_j = std::sqrt(l_j.x() * l_j.x() + l_j.y() * l_j.y());
    const double n_i = std::sqrt(l_i.x() * l_i.x() + l_i.y() * l_i.y());
    _error(0) = n_j > 1e-12 ? x_j.dot(l_j) / n_j : 0.0;
    _error(1) = n_i > 1e-12 ? x_i.dot(l_i) / n_i : 0.0;
    line_norm_ = std::min(n_j, n_i) / std::max(F.norm(), 1e-12);
  }

  double lineNorm() const { return line_norm_; }

  /// Numeric residual Jacobians w.r.t. the two body-frame 6-DoF pose updates.
  void computeJacobians(Eigen::Matrix<double, 2, 6>* Ji, Eigen::Matrix<double, 2, 6>* Jj) {
    computeError();
    const Eigen::Vector2d base = _error;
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
        } else {
          (*Jj)(0, k) = (_error(0) - base(0)) / h;
          (*Jj)(1, k) = (_error(1) - base(1)) / h;
        }
      }
      v->setEstimate(saved);
    }
    const_cast<EdgePointLine*>(this)->_error = base;
  }

  void linearizeOplus() override {
    Eigen::Matrix<double, 2, 6> Ji, Jj;
    computeJacobians(&Ji, &Jj);
    _jacobianOplusXi = Ji;
    _jacobianOplusXj = Jj;
  }

 private:
  Eigen::Matrix3d K_ = Eigen::Matrix3d::Identity();
  Eigen::Matrix3d K_inv_ = Eigen::Matrix3d::Identity();
  Eigen::Matrix4d T_sc_ = Eigen::Matrix4d::Identity();
  mutable double line_norm_ = 1.0;
};

/// Point-line factors for 20 Hz observations over 10 Hz states.  Camera poses are interpolated from
/// the bracketing states; two vertices within an interval, three when the match crosses a boundary.
inline ORB_SLAM3::ImuCamPose InterpolatePointLinePose(const ORB_SLAM3::ImuCamPose& a,
                                                      const ORB_SLAM3::ImuCamPose& b, double r) {
  ORB_SLAM3::ImuCamPose out = a;
  const double t = std::min(1.0, std::max(0.0, r));
  out.twb = (1.0 - t) * a.twb + t * b.twb;
  out.Rwb = a.Rwb * ORB_SLAM3::ExpSO3(t * ORB_SLAM3::LogSO3(a.Rwb.transpose() * b.Rwb));
  return out;
}

class EdgePointLineInterp2
    : public g2o::BaseBinaryEdge<2, Eigen::Vector4d, ORB_SLAM3::VertexPose,
                                 ORB_SLAM3::VertexPose> {
 public:
  EIGEN_MAKE_ALIGNED_OPERATOR_NEW
  EdgePointLineInterp2() = default;
  EdgePointLineInterp2(const Eigen::Matrix3d& K, const Eigen::Vector4d& match, double prev_ratio,
                       double curr_ratio)
      : prev_ratio_(prev_ratio), curr_ratio_(curr_ratio) {
    setK(K);
    setMeasurement(match);
  }

  void setK(const Eigen::Matrix3d& K) {
    K_ = K;
    K_inv_ = K.inverse();
  }
  void setSensorToCamera(const Eigen::Matrix4d& T) { T_sc_ = T; }

  bool read(std::istream&) override { return false; }
  bool write(std::ostream&) const override { return false; }

  double lineNorm() const { return line_norm_; }

  void computeError() override {
    const auto* vi = static_cast<const ORB_SLAM3::VertexPose*>(_vertices[0]);
    const auto* vj = static_cast<const ORB_SLAM3::VertexPose*>(_vertices[1]);
    const ORB_SLAM3::ImuCamPose pi =
        InterpolatePointLinePose(vi->estimate(), vj->estimate(), prev_ratio_);
    const ORB_SLAM3::ImuCamPose pj =
        InterpolatePointLinePose(vi->estimate(), vj->estimate(), curr_ratio_);
    _error = Residual(pi, pj);
  }

  void computeJacobians(Eigen::Matrix<double, 2, 6>* Ji, Eigen::Matrix<double, 2, 6>* Jj) {
    Jacobians(0, Ji);
    Jacobians(1, Jj);
  }

  void linearizeOplus() override {
    Eigen::Matrix<double, 2, 6> Ji, Jj;
    computeJacobians(&Ji, &Jj);
    _jacobianOplusXi = Ji;
    _jacobianOplusXj = Jj;
  }

 private:
  Eigen::Vector2d Residual(const ORB_SLAM3::ImuCamPose& pi,
                           const ORB_SLAM3::ImuCamPose& pj) const {
    Eigen::Matrix3d Rcw_i, Rcw_j;
    Eigen::Vector3d tcw_i, tcw_j;
    BodyCameraPose(pi, &Rcw_i, &tcw_i);
    BodyCameraPose(pj, &Rcw_j, &tcw_j);
    const Eigen::Matrix3d R_sc = T_sc_.block<3, 3>(0, 0);
    const Eigen::Vector3d t_sc = T_sc_.block<3, 1>(0, 3);
    Rcw_i = R_sc * Rcw_i;
    tcw_i = R_sc * tcw_i + t_sc;
    Rcw_j = R_sc * Rcw_j;
    tcw_j = R_sc * tcw_j + t_sc;
    const Eigen::Matrix3d R_ji = Rcw_j * Rcw_i.transpose();
    const Eigen::Vector3d t_ji = tcw_j - R_ji * tcw_i;
    const Eigen::Matrix3d E = Skew(t_ji) * R_ji;
    const Eigen::Matrix3d F = K_inv_.transpose() * E * K_inv_;
    const Eigen::Vector3d x_i(_measurement[0], _measurement[1], 1.0);
    const Eigen::Vector3d x_j(_measurement[2], _measurement[3], 1.0);
    const Eigen::Vector3d l_j = F * x_i;
    const Eigen::Vector3d l_i = F.transpose() * x_j;
    const double n_j = std::sqrt(l_j.x() * l_j.x() + l_j.y() * l_j.y());
    const double n_i = std::sqrt(l_i.x() * l_i.x() + l_i.y() * l_i.y());
    Eigen::Vector2d e;
    e(0) = n_j > 1e-12 ? x_j.dot(l_j) / n_j : 0.0;
    e(1) = n_i > 1e-12 ? x_i.dot(l_i) / n_i : 0.0;
    line_norm_ = std::min(n_j, n_i) / std::max(F.norm(), 1e-12);
    return e;
  }

  void Jacobians(int side, Eigen::Matrix<double, 2, 6>* J) {
    computeError();
    const Eigen::Vector2d base = _error;
    const double h = 1e-6;
    auto* v = const_cast<ORB_SLAM3::VertexPose*>(
        static_cast<const ORB_SLAM3::VertexPose*>(_vertices[side]));
    const ORB_SLAM3::ImuCamPose saved = v->estimate();
    for (int k = 0; k < 6; ++k) {
      double update[6] = {0.0, 0.0, 0.0, 0.0, 0.0, 0.0};
      update[k] = h;
      v->setEstimate(saved);
      v->oplus(update);
      computeError();
      (*J)(0, k) = (_error(0) - base(0)) / h;
      (*J)(1, k) = (_error(1) - base(1)) / h;
    }
    v->setEstimate(saved);
    _error = base;
  }

  Eigen::Matrix3d K_ = Eigen::Matrix3d::Identity();
  Eigen::Matrix3d K_inv_ = Eigen::Matrix3d::Identity();
  Eigen::Matrix4d T_sc_ = Eigen::Matrix4d::Identity();
  double prev_ratio_ = 0.0;
  double curr_ratio_ = 1.0;
  mutable double line_norm_ = 1.0;
};

class EdgePointLineInterp3 : public g2o::BaseMultiEdge<2, Eigen::Vector4d> {
 public:
  EIGEN_MAKE_ALIGNED_OPERATOR_NEW
  EdgePointLineInterp3() = default;
  EdgePointLineInterp3(const Eigen::Matrix3d& K, const Eigen::Vector4d& match, double prev_ratio,
                       double curr_ratio)
      : prev_ratio_(prev_ratio), curr_ratio_(curr_ratio) {
    resize(3);
    setK(K);
    setMeasurement(match);
  }

  void setK(const Eigen::Matrix3d& K) {
    K_ = K;
    K_inv_ = K.inverse();
  }
  void setSensorToCamera(const Eigen::Matrix4d& T) { T_sc_ = T; }

  bool read(std::istream&) override { return false; }
  bool write(std::ostream&) const override { return false; }

  double lineNorm() const { return line_norm_; }

  void computeError() override {
    const auto* v0 = static_cast<const ORB_SLAM3::VertexPose*>(_vertices[0]);
    const auto* v1 = static_cast<const ORB_SLAM3::VertexPose*>(_vertices[1]);
    const auto* v2 = static_cast<const ORB_SLAM3::VertexPose*>(_vertices[2]);
    const ORB_SLAM3::ImuCamPose pi =
        InterpolatePointLinePose(v0->estimate(), v1->estimate(), prev_ratio_);
    const ORB_SLAM3::ImuCamPose pj =
        InterpolatePointLinePose(v1->estimate(), v2->estimate(), curr_ratio_);
    _error = Residual(pi, pj);
  }

  void computeJacobians(Eigen::Matrix<double, 2, 6>* J0, Eigen::Matrix<double, 2, 6>* J1,
                        Eigen::Matrix<double, 2, 6>* J2) {
    Jacobians(0, J0);
    Jacobians(1, J1);
    Jacobians(2, J2);
  }

  void linearizeOplus() override {
    Eigen::Matrix<double, 2, 6> J0, J1, J2;
    computeJacobians(&J0, &J1, &J2);
    _jacobianOplus[0] = J0;
    _jacobianOplus[1] = J1;
    _jacobianOplus[2] = J2;
  }

 private:
  Eigen::Vector2d Residual(const ORB_SLAM3::ImuCamPose& pi,
                           const ORB_SLAM3::ImuCamPose& pj) const {
    Eigen::Matrix3d Rcw_i, Rcw_j;
    Eigen::Vector3d tcw_i, tcw_j;
    BodyCameraPose(pi, &Rcw_i, &tcw_i);
    BodyCameraPose(pj, &Rcw_j, &tcw_j);
    const Eigen::Matrix3d R_sc = T_sc_.block<3, 3>(0, 0);
    const Eigen::Vector3d t_sc = T_sc_.block<3, 1>(0, 3);
    Rcw_i = R_sc * Rcw_i;
    tcw_i = R_sc * tcw_i + t_sc;
    Rcw_j = R_sc * Rcw_j;
    tcw_j = R_sc * tcw_j + t_sc;
    const Eigen::Matrix3d R_ji = Rcw_j * Rcw_i.transpose();
    const Eigen::Vector3d t_ji = tcw_j - R_ji * tcw_i;
    const Eigen::Matrix3d E = Skew(t_ji) * R_ji;
    const Eigen::Matrix3d F = K_inv_.transpose() * E * K_inv_;
    const Eigen::Vector3d x_i(_measurement[0], _measurement[1], 1.0);
    const Eigen::Vector3d x_j(_measurement[2], _measurement[3], 1.0);
    const Eigen::Vector3d l_j = F * x_i;
    const Eigen::Vector3d l_i = F.transpose() * x_j;
    const double n_j = std::sqrt(l_j.x() * l_j.x() + l_j.y() * l_j.y());
    const double n_i = std::sqrt(l_i.x() * l_i.x() + l_i.y() * l_i.y());
    Eigen::Vector2d e;
    e(0) = n_j > 1e-12 ? x_j.dot(l_j) / n_j : 0.0;
    e(1) = n_i > 1e-12 ? x_i.dot(l_i) / n_i : 0.0;
    line_norm_ = std::min(n_j, n_i) / std::max(F.norm(), 1e-12);
    return e;
  }

  void Jacobians(int side, Eigen::Matrix<double, 2, 6>* J) {
    computeError();
    const Eigen::Vector2d base = _error;
    const double h = 1e-6;
    auto* v = const_cast<ORB_SLAM3::VertexPose*>(
        static_cast<const ORB_SLAM3::VertexPose*>(_vertices[side]));
    const ORB_SLAM3::ImuCamPose saved = v->estimate();
    for (int k = 0; k < 6; ++k) {
      double update[6] = {0.0, 0.0, 0.0, 0.0, 0.0, 0.0};
      update[k] = h;
      v->setEstimate(saved);
      v->oplus(update);
      computeError();
      (*J)(0, k) = (_error(0) - base(0)) / h;
      (*J)(1, k) = (_error(1) - base(1)) / h;
    }
    v->setEstimate(saved);
    _error = base;
  }

  Eigen::Matrix3d K_ = Eigen::Matrix3d::Identity();
  Eigen::Matrix3d K_inv_ = Eigen::Matrix3d::Identity();
  Eigen::Matrix4d T_sc_ = Eigen::Matrix4d::Identity();
  double prev_ratio_ = 0.0;
  double curr_ratio_ = 1.0;
  mutable double line_norm_ = 1.0;
};

}  // namespace gio
