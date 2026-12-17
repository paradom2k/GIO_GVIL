// Double-difference GNSS factors for the GIO sliding window.  Residuals are unary on the body pose:
// r = (value - model(antenna) - ambiguity) / sigma, with ambiguity only for carrier phase.
#pragma once

#include <Eigen/Core>
#include <Eigen/Geometry>
#include <cmath>
#include <cstdint>
#include <g2o/core/base_binary_edge.h>
#include <string>
#include <g2o/core/base_multi_edge.h>
#include <g2o/core/base_unary_edge.h>
#include <g2o/core/base_vertex.h>

#include "G2oTypes.h"
#include "vio/vio_point_line_edge.h"

namespace gio {

struct VioGnssCode {
  Eigen::Vector3d satellite_position = Eigen::Vector3d::Zero();
  Eigen::Vector3d reference_position = Eigen::Vector3d::Zero();
  double base_range = 0.0;
  double base_reference_range = 0.0;
  double value = 0.0;
  double sigma = 0.6;
  /// Signal identity (satellite|reference|code) for pairing code and phase DDs.
  std::string key;
};

struct VioGnssPhase {
  Eigen::Vector3d satellite_position = Eigen::Vector3d::Zero();
  Eigen::Vector3d reference_position = Eigen::Vector3d::Zero();
  double base_range = 0.0;
  double base_reference_range = 0.0;
  double value = 0.0;
  /// Carrier wavelength in metres per cycle.
  double wavelength = 0.0;
  /// Prior DD ambiguity in metres for the phase factor.
  double ambiguity = 0.0;
  /// True when this epoch's ambiguity is integer-fixed and held constant.
  bool ambiguity_fixed = false;
  /// Float ambiguity standard deviation in metres, used as its prior sigma.
  double ambiguity_sigma = 0.0;
  double sigma = 0.01;
  /// DD Doppler (Hz) and RINEX LLI, used by the slip test.
  double doppler = 0.0;
  bool has_doppler = false;
  std::uint8_t lli = 0;
  /// Continuous carrier arc identity (satellite|reference|code|arc).
  std::string key;
  /// SD ambiguity state keys for the DD phase factor (sat|code, ref|code).
  std::string sat_key;
  std::string ref_key;
  /// Per-SD carrier-arc identifiers (satellite|code, reference|code).
  std::string sat_arc;
  std::string ref_arc;
};

/// One GNSS epoch inside an existing interval: `ratio` is 0 at the previous frame and 1 at the
/// carrying frame.  DD factors interpolate the two bracketing body poses.
struct VioInterpGnss {
  double ratio = 1.0;
  std::vector<VioGnssCode> code;
  std::vector<VioGnssPhase> phase;
};

/// One-dimensional DD phase ambiguity state, in metres.
class VertexAmbiguity : public g2o::BaseVertex<1, double> {
 public:
  EIGEN_MAKE_ALIGNED_OPERATOR_NEW
  void setToOriginImpl() override { _estimate = 0.0; }
  void oplusImpl(const double* update) override { _estimate += update[0]; }
  bool read(std::istream&) override { return false; }
  bool write(std::ostream&) const override { return false; }
};

/// Prior on one ambiguity vertex (metres), used by the float-ambiguity path.
class EdgeAmbiguityPrior : public g2o::BaseUnaryEdge<1, double, VertexAmbiguity> {
 public:
  EIGEN_MAKE_ALIGNED_OPERATOR_NEW
  explicit EdgeAmbiguityPrior(double prior) : prior_(prior) { setMeasurement(prior); }
  void computeError() override {
    _error(0) = prior_ - static_cast<const VertexAmbiguity*>(_vertices[0])->estimate();
  }
  void linearizeOplus() override { _jacobianOplusXi(0, 0) = -1.0; }
  bool read(std::istream&) override { return false; }
  bool write(std::ostream&) const override { return false; }
 private:
  double prior_ = 0.0;
};

namespace detail {
inline double gnssModel(const Eigen::Vector3d& antenna, const Eigen::Vector3d& satellite,
                        const Eigen::Vector3d& reference, double base_range,
                        double base_reference_range) {
  return (satellite - antenna).norm() - (reference - antenna).norm() -
         (base_range - base_reference_range);
}

inline Eigen::Vector3d gnssAntenna(const ORB_SLAM3::ImuCamPose& pose,
                                   const Eigen::Vector3d& lever,
                                   const Eigen::Matrix4d& T_ECEF_G) {
  const Eigen::Vector3d body = pose.twb + pose.Rwb * lever;
  return T_ECEF_G.block<3, 3>(0, 0) * body + T_ECEF_G.block<3, 1>(0, 3);
}

/// Body pose at a fraction `ratio` of the interval [a, b].  Translation is linear; rotation is the
/// geodesic.
inline ORB_SLAM3::ImuCamPose interpolateBodyPose(const ORB_SLAM3::ImuCamPose& a,
                                                 const ORB_SLAM3::ImuCamPose& b,
                                                 double ratio) {
  ORB_SLAM3::ImuCamPose out = a;
  const double r = std::min(1.0, std::max(0.0, ratio));
  out.twb = (1.0 - r) * a.twb + r * b.twb;
  out.Rwb = a.Rwb * ORB_SLAM3::ExpSO3(r * ORB_SLAM3::LogSO3(a.Rwb.transpose() * b.Rwb));
  return out;
}
}  // namespace detail

class EdgeGnssCode : public g2o::BaseUnaryEdge<1, Eigen::Vector3d, ORB_SLAM3::VertexPose> {
 public:
  EIGEN_MAKE_ALIGNED_OPERATOR_NEW
  EdgeGnssCode() = default;
  EdgeGnssCode(const VioGnssCode& measurement, const Eigen::Matrix4d& T_ECEF_G,
               const Eigen::Vector3d& lever)
      : measurement_(measurement), T_ECEF_G_(T_ECEF_G), lever_(lever) {
    setMeasurement(measurement.satellite_position);
  }

  bool read(std::istream&) override { return false; }
  bool write(std::ostream&) const override { return false; }

  void computeError() override {
    const auto* vertex = static_cast<const ORB_SLAM3::VertexPose*>(_vertices[0]);
    const Eigen::Vector3d antenna = detail::gnssAntenna(vertex->estimate(), lever_, T_ECEF_G_);
    const double model = detail::gnssModel(antenna, measurement_.satellite_position,
                                           measurement_.reference_position,
                                           measurement_.base_range,
                                           measurement_.base_reference_range);
    // Residual in metres; the window applies the information (1/sigma^2).
    _error(0) = measurement_.value - model;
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
  VioGnssCode measurement_;
  Eigen::Matrix4d T_ECEF_G_ = Eigen::Matrix4d::Identity();
  Eigen::Vector3d lever_ = Eigen::Vector3d::Zero();
};

class EdgeGnssPhase : public g2o::BaseMultiEdge<1, Eigen::Vector3d> {
 public:
  EIGEN_MAKE_ALIGNED_OPERATOR_NEW
  EdgeGnssPhase() = default;
  EdgeGnssPhase(const VioGnssPhase& measurement, const Eigen::Matrix4d& T_ECEF_G,
                const Eigen::Vector3d& lever)
      : measurement_(measurement), T_ECEF_G_(T_ECEF_G), lever_(lever) {
    resize(3);
    setMeasurement(measurement.satellite_position);
  }

  bool read(std::istream&) override { return false; }
  bool write(std::ostream&) const override { return false; }

  void computeError() override {
    const auto* vertex = static_cast<const ORB_SLAM3::VertexPose*>(_vertices[0]);
    const auto* ambiguity_sat = static_cast<const VertexAmbiguity*>(_vertices[1]);
    const auto* ambiguity_ref = static_cast<const VertexAmbiguity*>(_vertices[2]);
    const Eigen::Vector3d antenna = detail::gnssAntenna(vertex->estimate(), lever_, T_ECEF_G_);
    const double model = detail::gnssModel(antenna, measurement_.satellite_position,
                                           measurement_.reference_position,
                                           measurement_.base_range,
                                           measurement_.base_reference_range);
    // Residual in metres; DD ambiguity is ambiguity_sat - ambiguity_ref.
    _error(0) = measurement_.value - model -
                (ambiguity_sat->estimate() - ambiguity_ref->estimate());
  }

  /// Pose block of the Jacobian, without the ambiguity blocks.
  void computePoseJacobian(Eigen::Matrix<double, 1, 6>* J) {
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

  /// Alias for computePoseJacobian.
  void computeJacobian(Eigen::Matrix<double, 1, 6>* J) { computePoseJacobian(J); }

  void linearizeOplus() override {
    Eigen::Matrix<double, 1, 6> J;
    computePoseJacobian(&J);
    _jacobianOplus[0] = J;
    _jacobianOplus[1](0, 0) = -1.0;  // d/d(amb_sat)
    _jacobianOplus[2](0, 0) = 1.0;   // d/d(amb_ref)
  }

  /// Measurement sigma in metres.
  double sigma() const { return measurement_.sigma; }

  const VioGnssPhase& measurement() const { return measurement_; }
  const Eigen::Matrix4d& T_ECEF_G() const { return T_ECEF_G_; }
  const Eigen::Vector3d& lever() const { return lever_; }

 private:
  VioGnssPhase measurement_;
  Eigen::Matrix4d T_ECEF_G_ = Eigen::Matrix4d::Identity();
  Eigen::Vector3d lever_ = Eigen::Vector3d::Zero();
};

/// DD code factor on the two body poses bracketing the epoch.  `ratio` runs from the first vertex (0)
/// to the second (1); the residual is evaluated at the interpolated antenna position.
class EdgeGnssCodeInterp
    : public g2o::BaseBinaryEdge<1, Eigen::Vector3d, ORB_SLAM3::VertexPose,
                                 ORB_SLAM3::VertexPose> {
 public:
  EIGEN_MAKE_ALIGNED_OPERATOR_NEW
  EdgeGnssCodeInterp() = default;
  EdgeGnssCodeInterp(const VioGnssCode& measurement, const Eigen::Matrix4d& T_ECEF_G,
                     const Eigen::Vector3d& lever, double ratio)
      : measurement_(measurement), T_ECEF_G_(T_ECEF_G), lever_(lever), ratio_(ratio) {
    setMeasurement(measurement.satellite_position);
  }

  bool read(std::istream&) override { return false; }
  bool write(std::ostream&) const override { return false; }

  void computeError() override {
    const auto* first = static_cast<const ORB_SLAM3::VertexPose*>(_vertices[0]);
    const auto* second = static_cast<const ORB_SLAM3::VertexPose*>(_vertices[1]);
    const ORB_SLAM3::ImuCamPose pose =
        detail::interpolateBodyPose(first->estimate(), second->estimate(), ratio_);
    const Eigen::Vector3d antenna = detail::gnssAntenna(pose, lever_, T_ECEF_G_);
    const double model = detail::gnssModel(antenna, measurement_.satellite_position,
                                           measurement_.reference_position,
                                           measurement_.base_range,
                                           measurement_.base_reference_range);
    _error(0) = measurement_.value - model;
  }

  /// Numeric Jacobian blocks w.r.t. the two pose vertices.
  void computeJacobians(Eigen::Matrix<double, 1, 6>* first,
                        Eigen::Matrix<double, 1, 6>* second) {
    computeError();
    const double base = _error(0);
    const double h = 1e-6;
    for (int v = 0; v < 2; ++v) {
      auto* vertex = const_cast<ORB_SLAM3::VertexPose*>(
          static_cast<const ORB_SLAM3::VertexPose*>(_vertices[v]));
      const ORB_SLAM3::ImuCamPose saved = vertex->estimate();
      for (int k = 0; k < 6; ++k) {
        double update[6] = {0.0, 0.0, 0.0, 0.0, 0.0, 0.0};
        update[k] = h;
        vertex->setEstimate(saved);
        vertex->oplus(update);
        computeError();
        if (v == 0) {
          (*first)(0, k) = (_error(0) - base) / h;
        } else {
          (*second)(0, k) = (_error(0) - base) / h;
        }
      }
      vertex->setEstimate(saved);
    }
    _error(0) = base;
  }

  void linearizeOplus() override {
    Eigen::Matrix<double, 1, 6> first;
    Eigen::Matrix<double, 1, 6> second;
    computeJacobians(&first, &second);
    _jacobianOplusXi = first;
    _jacobianOplusXj = second;
  }

  double ratio() const { return ratio_; }

 private:
  VioGnssCode measurement_;
  Eigen::Matrix4d T_ECEF_G_ = Eigen::Matrix4d::Identity();
  Eigen::Vector3d lever_ = Eigen::Vector3d::Zero();
  double ratio_ = 1.0;
};

/// DD phase counterpart of EdgeGnssCodeInterp; the ambiguity is a shared vertex.
class EdgeGnssPhaseInterp : public g2o::BaseMultiEdge<1, Eigen::Vector3d> {
 public:
  EIGEN_MAKE_ALIGNED_OPERATOR_NEW
  EdgeGnssPhaseInterp() = default;
  EdgeGnssPhaseInterp(const VioGnssPhase& measurement, const Eigen::Matrix4d& T_ECEF_G,
                      const Eigen::Vector3d& lever, double ratio)
      : measurement_(measurement), T_ECEF_G_(T_ECEF_G), lever_(lever), ratio_(ratio) {
    resize(4);
    setMeasurement(measurement.satellite_position);
  }

  bool read(std::istream&) override { return false; }
  bool write(std::ostream&) const override { return false; }

  void computeError() override {
    const auto* first = static_cast<const ORB_SLAM3::VertexPose*>(_vertices[0]);
    const auto* second = static_cast<const ORB_SLAM3::VertexPose*>(_vertices[1]);
    const auto* ambiguity_sat = static_cast<const VertexAmbiguity*>(_vertices[2]);
    const auto* ambiguity_ref = static_cast<const VertexAmbiguity*>(_vertices[3]);
    const ORB_SLAM3::ImuCamPose pose =
        detail::interpolateBodyPose(first->estimate(), second->estimate(), ratio_);
    const Eigen::Vector3d antenna = detail::gnssAntenna(pose, lever_, T_ECEF_G_);
    const double model = detail::gnssModel(antenna, measurement_.satellite_position,
                                           measurement_.reference_position,
                                           measurement_.base_range,
                                           measurement_.base_reference_range);
    _error(0) = measurement_.value - model -
                (ambiguity_sat->estimate() - ambiguity_ref->estimate());
  }

  /// Pose blocks of the Jacobian for the two pose vertices.
  void computePoseJacobians(Eigen::Matrix<double, 1, 6>* first,
                            Eigen::Matrix<double, 1, 6>* second) {
    computeError();
    const double base = _error(0);
    const double h = 1e-6;
    for (int v = 0; v < 2; ++v) {
      auto* vertex = const_cast<ORB_SLAM3::VertexPose*>(
          static_cast<const ORB_SLAM3::VertexPose*>(_vertices[v]));
      const ORB_SLAM3::ImuCamPose saved = vertex->estimate();
      for (int k = 0; k < 6; ++k) {
        double update[6] = {0.0, 0.0, 0.0, 0.0, 0.0, 0.0};
        update[k] = h;
        vertex->setEstimate(saved);
        vertex->oplus(update);
        computeError();
        if (v == 0) {
          (*first)(0, k) = (_error(0) - base) / h;
        } else {
          (*second)(0, k) = (_error(0) - base) / h;
        }
      }
      vertex->setEstimate(saved);
    }
    _error(0) = base;
  }

  void linearizeOplus() override {
    Eigen::Matrix<double, 1, 6> first;
    Eigen::Matrix<double, 1, 6> second;
    computePoseJacobians(&first, &second);
    _jacobianOplus[0] = first;
    _jacobianOplus[1] = second;
    _jacobianOplus[2](0, 0) = -1.0;
    _jacobianOplus[3](0, 0) = 1.0;
  }

  double sigma() const { return measurement_.sigma; }

  const VioGnssPhase& measurement() const { return measurement_; }
  const Eigen::Matrix4d& T_ECEF_G() const { return T_ECEF_G_; }
  const Eigen::Vector3d& lever() const { return lever_; }
  double ratio() const { return ratio_; }

 private:
  VioGnssPhase measurement_;
  Eigen::Matrix4d T_ECEF_G_ = Eigen::Matrix4d::Identity();
  Eigen::Vector3d lever_ = Eigen::Vector3d::Zero();
  double ratio_ = 1.0;
};

/// Pose-only DD phase factor with a fixed DD ambiguity, used as a shadow factor for Schur
/// marginalization when both ambiguity vertices are fixed.
class EdgeGnssPhaseFixed : public g2o::BaseUnaryEdge<1, Eigen::Vector3d, ORB_SLAM3::VertexPose> {
 public:
  EIGEN_MAKE_ALIGNED_OPERATOR_NEW
  EdgeGnssPhaseFixed() = default;
  EdgeGnssPhaseFixed(const VioGnssPhase& measurement, const Eigen::Matrix4d& T_ECEF_G,
                     const Eigen::Vector3d& lever, double dd_ambiguity)
      : measurement_(measurement), T_ECEF_G_(T_ECEF_G), lever_(lever), dd_ambiguity_(dd_ambiguity) {
    setMeasurement(measurement.satellite_position);
  }

  bool read(std::istream&) override { return false; }
  bool write(std::ostream&) const override { return false; }

  void computeError() override {
    const auto* vertex = static_cast<const ORB_SLAM3::VertexPose*>(_vertices[0]);
    const Eigen::Vector3d antenna = detail::gnssAntenna(vertex->estimate(), lever_, T_ECEF_G_);
    const double model = detail::gnssModel(antenna, measurement_.satellite_position,
                                           measurement_.reference_position,
                                           measurement_.base_range,
                                           measurement_.base_reference_range);
    _error(0) = measurement_.value - model - dd_ambiguity_;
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
  VioGnssPhase measurement_;
  Eigen::Matrix4d T_ECEF_G_ = Eigen::Matrix4d::Identity();
  Eigen::Vector3d lever_ = Eigen::Vector3d::Zero();
  double dd_ambiguity_ = 0.0;
};

/// Interpolated pose-only counterpart of EdgeGnssPhaseInterp.
class EdgeGnssPhaseInterpFixed
    : public g2o::BaseBinaryEdge<1, Eigen::Vector3d, ORB_SLAM3::VertexPose,
                                 ORB_SLAM3::VertexPose> {
 public:
  EIGEN_MAKE_ALIGNED_OPERATOR_NEW
  EdgeGnssPhaseInterpFixed() = default;
  EdgeGnssPhaseInterpFixed(const VioGnssPhase& measurement, const Eigen::Matrix4d& T_ECEF_G,
                           const Eigen::Vector3d& lever, double ratio, double dd_ambiguity)
      : measurement_(measurement), T_ECEF_G_(T_ECEF_G), lever_(lever), ratio_(ratio),
        dd_ambiguity_(dd_ambiguity) {
    setMeasurement(measurement.satellite_position);
  }

  bool read(std::istream&) override { return false; }
  bool write(std::ostream&) const override { return false; }

  void computeError() override {
    const auto* first = static_cast<const ORB_SLAM3::VertexPose*>(_vertices[0]);
    const auto* second = static_cast<const ORB_SLAM3::VertexPose*>(_vertices[1]);
    const ORB_SLAM3::ImuCamPose pose =
        detail::interpolateBodyPose(first->estimate(), second->estimate(), ratio_);
    const Eigen::Vector3d antenna = detail::gnssAntenna(pose, lever_, T_ECEF_G_);
    const double model = detail::gnssModel(antenna, measurement_.satellite_position,
                                           measurement_.reference_position,
                                           measurement_.base_range,
                                           measurement_.base_reference_range);
    _error(0) = measurement_.value - model - dd_ambiguity_;
  }

  void computeJacobians(Eigen::Matrix<double, 1, 6>* first,
                        Eigen::Matrix<double, 1, 6>* second) {
    computeError();
    const double base = _error(0);
    const double h = 1e-6;
    for (int v = 0; v < 2; ++v) {
      auto* vertex = const_cast<ORB_SLAM3::VertexPose*>(
          static_cast<const ORB_SLAM3::VertexPose*>(_vertices[v]));
      const ORB_SLAM3::ImuCamPose saved = vertex->estimate();
      for (int k = 0; k < 6; ++k) {
        double update[6] = {0.0, 0.0, 0.0, 0.0, 0.0, 0.0};
        update[k] = h;
        vertex->setEstimate(saved);
        vertex->oplus(update);
        computeError();
        if (v == 0) {
          (*first)(0, k) = (_error(0) - base) / h;
        } else {
          (*second)(0, k) = (_error(0) - base) / h;
        }
      }
      vertex->setEstimate(saved);
    }
    _error(0) = base;
  }

  void linearizeOplus() override {
    Eigen::Matrix<double, 1, 6> first;
    Eigen::Matrix<double, 1, 6> second;
    computeJacobians(&first, &second);
    _jacobianOplusXi = first;
    _jacobianOplusXj = second;
  }

 private:
  VioGnssPhase measurement_;
  Eigen::Matrix4d T_ECEF_G_ = Eigen::Matrix4d::Identity();
  Eigen::Vector3d lever_ = Eigen::Vector3d::Zero();
  double ratio_ = 1.0;
  double dd_ambiguity_ = 0.0;
};

/// Absolute ECEF antenna-position factor (3 rows):
/// r = T_ECEF_G * (p_body + R_body * lever) - p_antenna_ecef.
class EdgeGnssPosition
    : public g2o::BaseUnaryEdge<3, Eigen::Vector3d, ORB_SLAM3::VertexPose> {
 public:
  EIGEN_MAKE_ALIGNED_OPERATOR_NEW
  EdgeGnssPosition() = default;
  EdgeGnssPosition(const Eigen::Matrix4d& T_ECEF_G, const Eigen::Vector3d& lever)
      : T_ECEF_G_(T_ECEF_G), lever_(lever) {}

  bool read(std::istream&) override { return false; }
  bool write(std::ostream&) const override { return false; }

  void computeError() override {
    const auto* vertex = static_cast<const ORB_SLAM3::VertexPose*>(_vertices[0]);
    const Eigen::Vector3d antenna =
        detail::gnssAntenna(vertex->estimate(), lever_, T_ECEF_G_);
    _error = antenna - _measurement;
  }

  void computeJacobian(Eigen::Matrix<double, 3, 6>* J) {
    computeError();
    const Eigen::Vector3d base = _error;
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
      J->col(k) = (_error - base) / h;
    }
    vertex->setEstimate(saved);
    _error = base;
  }

  void linearizeOplus() override {
    Eigen::Matrix<double, 3, 6> J;
    computeJacobian(&J);
    _jacobianOplusXi = J;
  }

 private:
  Eigen::Matrix4d T_ECEF_G_ = Eigen::Matrix4d::Identity();
  Eigen::Vector3d lever_ = Eigen::Vector3d::Zero();
};

/// Yaw-only prior in the local gravity-aligned world; body forward axis is +y.
class EdgePriorYaw : public g2o::BaseUnaryEdge<1, double, ORB_SLAM3::VertexPose> {
 public:
  EIGEN_MAKE_ALIGNED_OPERATOR_NEW
  EdgePriorYaw() = default;
  explicit EdgePriorYaw(double reference_yaw) : reference_(reference_yaw) {}

  bool read(std::istream&) override { return false; }
  bool write(std::ostream&) const override { return false; }

  static double yawOf(const ORB_SLAM3::ImuCamPose& pose) {
    return std::atan2(pose.Rwb(0, 1), pose.Rwb(1, 1));
  }

  static double wrap(double angle) {
    constexpr double kPi = 3.14159265358979323846;
    while (angle > kPi) angle -= 2.0 * kPi;
    while (angle < -kPi) angle += 2.0 * kPi;
    return angle;
  }

  void computeError() override {
    const auto* vertex = static_cast<const ORB_SLAM3::VertexPose*>(_vertices[0]);
    _error(0) = wrap(yawOf(vertex->estimate()) - reference_);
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

  double reference() const { return reference_; }

 private:
  double reference_ = 0.0;
};

}  // namespace gio
