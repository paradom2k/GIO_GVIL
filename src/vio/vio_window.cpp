#include "vio/vio_window.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdio>
#include <map>
#include <memory>
#include <set>
#include <utility>

#include <Eigen/Cholesky>
#include <Eigen/Eigenvalues>
#include <g2o/core/block_solver.h>
#include <g2o/core/optimization_algorithm_gauss_newton.h>
#include <g2o/core/optimization_algorithm_levenberg.h>
#include <g2o/core/robust_kernel_impl.h>
#include <g2o/core/sparse_optimizer.h>
#include <g2o/solvers/linear_solver_eigen.h>

#include "MarginalizationInfo.h"
#include "vio/vio_lidar_edge.h"
#include "vio/vio_point_line_edge.h"

namespace gio {
namespace {
using ORB_SLAM3::ImuCamPose;
using ORB_SLAM3::VertexAccBias;
using ORB_SLAM3::VertexGyroBias;
using ORB_SLAM3::VertexPose;
using ORB_SLAM3::VertexVelocity;
using ORB_SLAM3::WindowState;
using ORB_SLAM3::WindowStateKind;

/// IRLS weight of the robust kernel; computeError must be called first.
double robustWeight(g2o::OptimizableGraph::Edge* edge) {
  if (edge->robustKernel() == nullptr) {
    return 1.0;
  }
  Eigen::Vector3d rho;
  edge->robustKernel()->robustify(edge->chi2(), rho);
  return rho[1];
}

class EdgePriorVelocityBias
    : public g2o::BaseBinaryEdge<6, Eigen::Matrix<double, 6, 1>, ORB_SLAM3::VertexVelocity,
                                 ORB_SLAM3::VertexAccBias> {
 public:
  EIGEN_MAKE_ALIGNED_OPERATOR_NEW
  explicit EdgePriorVelocityBias(const Eigen::Matrix<double, 6, 1>& prior) { setMeasurement(prior); }
  bool read(std::istream&) override { return false; }
  bool write(std::ostream&) const override { return false; }
  void computeError() override {
    const auto* v = static_cast<const ORB_SLAM3::VertexVelocity*>(_vertices[0]);
    const auto* ba = static_cast<const ORB_SLAM3::VertexAccBias*>(_vertices[1]);
    _error.head<3>() = v->estimate() - _measurement.head<3>();
    _error.tail<3>() = ba->estimate() - _measurement.tail<3>();
  }
  void linearizeOplus() override {
    _jacobianOplusXi.setZero();
    _jacobianOplusXj.setZero();
    _jacobianOplusXi.topRows<3>() = Eigen::Matrix3d::Identity();
    _jacobianOplusXj.bottomRows<3>() = Eigen::Matrix3d::Identity();
  }
};

class VertexGyroScale : public g2o::BaseVertex<3, Eigen::Vector3d> {
 public:
  EIGEN_MAKE_ALIGNED_OPERATOR_NEW
  void setToOriginImpl() override { _estimate = Eigen::Vector3d::Ones(); }
  void oplusImpl(const double* update) override {
    _estimate += Eigen::Vector3d(update[0], update[1], update[2]);
  }
  bool read(std::istream&) override { return false; }
  bool write(std::ostream&) const override { return false; }
};

class VertexAccScale : public g2o::BaseVertex<3, Eigen::Vector3d> {
 public:
  EIGEN_MAKE_ALIGNED_OPERATOR_NEW
  void setToOriginImpl() override { _estimate = Eigen::Vector3d::Ones(); }
  void oplusImpl(const double* update) override {
    _estimate += Eigen::Vector3d(update[0], update[1], update[2]);
  }
  bool read(std::istream&) override { return false; }
  bool write(std::ostream&) const override { return false; }
};

class EdgePriorGyroScale : public g2o::BaseUnaryEdge<3, Eigen::Vector3d, VertexGyroScale> {
 public:
  EIGEN_MAKE_ALIGNED_OPERATOR_NEW
  explicit EdgePriorGyroScale(const Eigen::Vector3d& prior) : prior_(prior) {
    setMeasurement(prior);
  }
  bool read(std::istream&) override { return false; }
  bool write(std::ostream&) const override { return false; }
  void computeError() override {
    const auto* vertex = static_cast<const VertexGyroScale*>(_vertices[0]);
    _error = vertex->estimate() - prior_;
  }
  void linearizeOplus() override { _jacobianOplusXi = Eigen::Matrix3d::Identity(); }
 private:
  Eigen::Vector3d prior_ = Eigen::Vector3d::Ones();
};

class EdgePriorAccScale : public g2o::BaseUnaryEdge<3, Eigen::Vector3d, VertexAccScale> {
 public:
  EIGEN_MAKE_ALIGNED_OPERATOR_NEW
  explicit EdgePriorAccScale(const Eigen::Vector3d& prior) : prior_(prior) {
    setMeasurement(prior);
  }
  bool read(std::istream&) override { return false; }
  bool write(std::ostream&) const override { return false; }
  void computeError() override {
    const auto* vertex = static_cast<const VertexAccScale*>(_vertices[0]);
    _error = vertex->estimate() - prior_;
  }
  void linearizeOplus() override { _jacobianOplusXi = Eigen::Matrix3d::Identity(); }
 private:
  Eigen::Vector3d prior_ = Eigen::Vector3d::Ones();
};

/// Inertial factor with online per-axis gyro/accel scale vertices.
class EdgeInertialScale : public g2o::BaseMultiEdge<9, Eigen::Matrix<double, 9, 1>> {
 public:
  EIGEN_MAKE_ALIGNED_OPERATOR_NEW
  explicit EdgeInertialScale(ORB_SLAM3::IMU::Preintegrated* pre) : pre_(pre), dt_(pre->dT) {
    resize(8);
    g_ << 0.0, 0.0, -ORB_SLAM3::IMU::GRAVITY_VALUE;
    Eigen::Matrix<double, 9, 9> info = pre->C.block<9, 9>(0, 0).cast<double>().inverse();
    info = (info + info.transpose()) * 0.5;
    Eigen::SelfAdjointEigenSolver<Eigen::Matrix<double, 9, 9>> eigen(info);
    Eigen::Matrix<double, 9, 1> values = eigen.eigenvalues();
    for (int k = 0; k < 9; ++k) {
      if (values(k) < 1e-12) values(k) = 0.0;
    }
    info = eigen.eigenvectors() * values.asDiagonal() * eigen.eigenvectors().transpose();
    setInformation(info);
  }
  bool read(std::istream&) override { return false; }
  bool write(std::ostream&) const override { return false; }
  void computeError() override {
    const auto* p1 = static_cast<const ORB_SLAM3::VertexPose*>(_vertices[0]);
    const auto* v1 = static_cast<const ORB_SLAM3::VertexVelocity*>(_vertices[1]);
    const auto* bg1 = static_cast<const ORB_SLAM3::VertexGyroBias*>(_vertices[2]);
    const auto* ba1 = static_cast<const ORB_SLAM3::VertexAccBias*>(_vertices[3]);
    const auto* p2 = static_cast<const ORB_SLAM3::VertexPose*>(_vertices[4]);
    const auto* v2 = static_cast<const ORB_SLAM3::VertexVelocity*>(_vertices[5]);
    const auto* gs = static_cast<const VertexGyroScale*>(_vertices[6]);
    const auto* as = static_cast<const VertexAccScale*>(_vertices[7]);
    const ORB_SLAM3::IMU::Bias bias(static_cast<float>(ba1->estimate()[0]),
                                    static_cast<float>(ba1->estimate()[1]),
                                    static_cast<float>(ba1->estimate()[2]),
                                    static_cast<float>(bg1->estimate()[0]),
                                    static_cast<float>(bg1->estimate()[1]),
                                    static_cast<float>(bg1->estimate()[2]));
    const Eigen::Vector3d gyro_scale = gs->estimate();
    const Eigen::Vector3d accel_scale = as->estimate();
    Eigen::Matrix3d dRd;
    Eigen::Vector3d dVd;
    Eigen::Vector3d dPd;
    if ((gyro_scale - Eigen::Vector3d::Ones()).norm() < 1e-9 &&
        (accel_scale - Eigen::Vector3d::Ones()).norm() < 1e-9) {
      // At unit scale, match the stock EdgeInertial deltas.
      dRd = pre_->GetDeltaRotation(bias).cast<double>();
      dVd = pre_->GetDeltaVelocity(bias).cast<double>();
      dPd = pre_->GetDeltaPosition(bias).cast<double>();
    } else {
      Eigen::Matrix3f dR;
      Eigen::Vector3f dV;
      Eigen::Vector3f dP;
      pre_->GetScaledDeltas(bias, gyro_scale.cast<float>(), accel_scale.cast<float>(), &dR, &dV,
                            &dP);
      dRd = dR.cast<double>();
      dVd = dV.cast<double>();
      dPd = dP.cast<double>();
    }
    const ORB_SLAM3::ImuCamPose& pose1 = p1->estimate();
    const ORB_SLAM3::ImuCamPose& pose2 = p2->estimate();
    _error.head<3>() =
        ORB_SLAM3::LogSO3(dRd.transpose() * pose1.Rwb.transpose() * pose2.Rwb);
    _error.segment<3>(3) =
        pose1.Rwb.transpose() * (v2->estimate() - v1->estimate() - g_ * dt_) - dVd;
    _error.tail<3>() =
        pose1.Rwb.transpose() * (pose2.twb - pose1.twb - v1->estimate() * dt_ -
                                 0.5 * g_ * dt_ * dt_) -
        dPd;
  }
  void linearizeOplus() override {
    // Use the stock EdgeInertial analytic Jacobian for the pose/velocity/bias blocks; keep numeric
    // blocks for the scale vertices.
    BaseMultiEdge<9, Eigen::Matrix<double, 9, 1>>::linearizeOplus();
    ORB_SLAM3::EdgeInertial stock(pre_);
    for (int k = 0; k < 6; ++k) {
      stock.setVertex(k, _vertices[k]);
    }
    const Eigen::Matrix<double, 9, 24> J = stock.EstimateJacobian();
    _jacobianOplus[0] = J.block<9, 6>(0, 0);
    _jacobianOplus[1] = J.block<9, 3>(0, 6);
    _jacobianOplus[2] = J.block<9, 3>(0, 9);
    _jacobianOplus[3] = J.block<9, 3>(0, 12);
    _jacobianOplus[4] = J.block<9, 6>(0, 15);
    _jacobianOplus[5] = J.block<9, 3>(0, 21);
  }
 private:
  ORB_SLAM3::IMU::Preintegrated* pre_ = nullptr;
  double dt_ = 0.0;
  Eigen::Vector3d g_ = Eigen::Vector3d::Zero();
};

struct Var {
  int offset = 0;
  int dim = 0;
};

/// H += J^T (weight * information) J, with J's columns in `vars` order.
void addFactor(Eigen::MatrixXd* H, const Eigen::MatrixXd& J, const Eigen::MatrixXd& information,
               double weight, const std::vector<Var>& vars) {
  const Eigen::MatrixXd Hf = J.transpose() * (information * weight) * J;
  int row = 0;
  for (const Var& a : vars) {
    int col = 0;
    for (const Var& b : vars) {
      H->block(a.offset, b.offset, a.dim, b.dim) += Hf.block(row, col, a.dim, b.dim);
      col += b.dim;
    }
    row += a.dim;
  }
}

int stateOffset(WindowStateKind kind) {
  switch (kind) {
    case WindowStateKind::Pose: return 0;
    case WindowStateKind::Velocity: return 6;
    case WindowStateKind::GyroBias: return 9;
    case WindowStateKind::AccBias: return 12;
  }
  return 0;
}

int stateSize(WindowStateKind kind) { return kind == WindowStateKind::Pose ? 6 : 3; }

}  // namespace

VioWindow::VioWindow(const VioOptions& options) : options_(options) {
  // A Schur prior is a fixed-size g2o edge of at most 126 rows, limiting the window to 8 frames unless
  // `allow_large_marginalize_window` is set.
  options_.window = std::max(2, options_.window);
  gyro_scale_ = options_.initial_gyro_scale;
  accel_scale_ = options_.initial_accel_scale;
  if ((options_.marginalize || options_.full_slide) &&
      !options_.allow_large_marginalize_window) {
    options_.window = std::min(options_.window, 8);
  }
}

ImuCamPose VioWindow::makePose(const Eigen::Matrix4d& T_wc) const {
  ImuCamPose pose;
  const Eigen::Matrix3d Rcw = T_wc.block<3, 3>(0, 0).transpose();
  const Eigen::Vector3d tcw = -Rcw * T_wc.block<3, 1>(0, 3);
  pose.SetParam({Rcw}, {tcw}, {options_.R_bc}, {options_.t_bc}, options_.bf);
  return pose;
}

void VioWindow::addFrame(const VioInput& input, const std::vector<VioImuSample>& imu,
                         bool run_solver) {
  if (input.stationary) {
    moving_frames_ = 0;
    follows_stationary_ = true;
  } else {
    ++moving_frames_;
  }
  Frame frame;
  frame.serial = next_serial_++;
  frame.stamp = input.stamp;
  frame.pose = makePose(input.T_wc);
  frame.vo_pose = frame.pose;
  if (input.stationary) {
    motion_distance_ = 0.0;
  } else if (!frames_.empty()) {
    motion_distance_ += (frame.vo_pose.twb - frames_.back().vo_pose.twb).norm();
  }
  frame.matches = input.matches;
  frame.visual_interp = input.visual_interp;
  frame.stationary = input.stationary;
  frame.disable_regular_imu = input.disable_regular_imu;
  frame.auxiliary_state_prior = input.auxiliary_state_prior;
  frame.is_epoch_state = input.is_epoch_state;
  frame.epoch_start_stamp = input.epoch_start_stamp;
  frame.epoch_prev_serial = input.is_epoch_state ? last_epoch_serial_ : -1;
  if (input.is_epoch_state && !input.epoch_imu_samples.empty()) {
    Eigen::Vector3d epoch_bg = frame.bg;
    Eigen::Vector3d epoch_ba = frame.ba;
    if (last_epoch_serial_ >= 0) {
      for (const Frame& previous_frame : frames_) {
        if (previous_frame.serial == last_epoch_serial_) {
          epoch_bg = previous_frame.bg;
          epoch_ba = previous_frame.ba;
          break;
        }
      }
    }
    const ORB_SLAM3::IMU::Bias bias(static_cast<float>(epoch_ba.x()), static_cast<float>(epoch_ba.y()),
                                   static_cast<float>(epoch_ba.z()), static_cast<float>(epoch_bg.x()),
                                   static_cast<float>(epoch_bg.y()), static_cast<float>(epoch_bg.z()));
    frame.epoch_pre = std::make_shared<ORB_SLAM3::IMU::Preintegrated>(bias, options_.calib);
    double previous = input.epoch_start_stamp;
    for (const VioImuSample& sample : input.epoch_imu_samples) {
      const double dt = sample.stamp - previous;
      if (dt > 1e-9) {
        frame.epoch_pre->IntegrateNewMeasurement(sample.accel.cast<float>(),
                                                 sample.gyro.cast<float>(),
                                                 static_cast<float>(dt));
      }
      previous = sample.stamp;
    }
  }
  if (input.is_epoch_state) {
    last_epoch_serial_ = frame.serial;
  }
  frame.has_velocity_bias_prior = input.has_velocity_bias_prior;
  frame.velocity_bias_prior = input.velocity_bias_prior;
  frame.velocity_bias_information = input.velocity_bias_information;
  frame.has_lidar_relative = input.has_lidar_relative;
  frame.lidar_relative = input.lidar_relative;
  frame.lidar_relative_trans_sigma = input.lidar_relative_trans_sigma;
  frame.lidar_relative_rot_sigma = input.lidar_relative_rot_sigma;
  frame.lidar_points = input.lidar_points;
  frame.lidar_scan_body = input.lidar_scan_body;
  frame.lidar_scan_intensity = input.lidar_scan_intensity;
  frame.has_visual_relative = input.has_visual_relative;
  frame.visual_relative = input.visual_relative;
  frame.visual_relative_trans_sigma = input.visual_relative_trans_sigma;
  frame.visual_relative_rot_sigma = input.visual_relative_rot_sigma;
  frame.gnss_code = input.gnss_code;
  frame.gnss_phase = input.gnss_phase;
  frame.gnss_interp = input.gnss_interp;
  frame.has_gnss_position = input.has_gnss_position;
  frame.gnss_position_ecef = input.gnss_position_ecef;
  frame.bg = (options_.fix_biases || frames_.empty()) ? options_.initial_bg : frames_.back().bg;
  frame.ba = (options_.fix_biases || frames_.empty()) ? options_.initial_ba : frames_.back().ba;
  if (frames_.empty() && options_.use_initial_velocity) {
    frame.v = options_.initial_velocity;
  }
  if (!options_.visual_only && !frames_.empty() && !input.disable_regular_imu &&
      !input.is_epoch_state) {
    if (frames_.size() == 2 && !options_.use_initial_velocity) {
      // Fallback for a bad first-pair finite difference: if the first step is much larger than the
      // second, use the second step's velocity for both frames.
      const double first_span = frames_[1].stamp - frames_[0].stamp;
      const double second_span = input.stamp - frames_[1].stamp;
      if (first_span > 1e-6 && second_span > 1e-6) {
        const Eigen::Vector3d first_v =
            (frames_[1].pose.twb - frames_[0].pose.twb) / first_span;
        const Eigen::Vector3d second_v = (frame.pose.twb - frames_[1].pose.twb) / second_span;
        if (first_v.norm() > std::max(3.0 * second_v.norm(), 6.0)) {
          frames_[0].v = second_v;
          frames_[1].v = second_v;
          frames_[0].first_v = second_v;
          frames_[1].first_v = second_v;
        }
      }
    }
    const ORB_SLAM3::IMU::Bias bias(static_cast<float>(frame.ba.x()), static_cast<float>(frame.ba.y()),
                         static_cast<float>(frame.ba.z()), static_cast<float>(frame.bg.x()),
                         static_cast<float>(frame.bg.y()), static_cast<float>(frame.bg.z()));
    frame.pre = std::make_shared<ORB_SLAM3::IMU::Preintegrated>(bias, options_.calib);
    // Integrate over (previous stamp, this stamp], holding the last sample over a trailing gap.
    double previous = frames_.back().stamp;
    const double end_stamp = input.stamp;
    for (const VioImuSample& sample : imu) {
      if (sample.stamp <= previous + 1e-9) {
        continue;
      }
      const double end = std::min(sample.stamp, end_stamp);
      const double dt = end - previous;
      if (dt <= 1e-9) {
        break;
      }
      frame.pre->IntegrateNewMeasurement(sample.accel.cast<float>(), sample.gyro.cast<float>(),
                                         static_cast<float>(dt));
      previous = end;
      if (end >= end_stamp - 1e-9) {
        break;
      }
    }
    if (previous < end_stamp - 1e-9) {
      const VioImuSample* last = nullptr;
      for (const VioImuSample& sample : imu) {
        if (sample.stamp <= end_stamp + 1e-9) {
          last = &sample;
        }
      }
      if (last != nullptr) {
        frame.pre->IntegrateNewMeasurement(last->accel.cast<float>(), last->gyro.cast<float>(),
                                           static_cast<float>(end_stamp - previous));
      }
    }

    const double span = input.stamp - frames_.back().stamp;
    if (span > 1e-6) {
      if (frames_.size() == 1 && !options_.use_initial_velocity) {
        // First pair has no inertial prediction: difference the two poses and give both frames the same
        // velocity.
        frame.v = (frame.pose.twb - frames_.back().pose.twb) / span;
        frames_.front().v = frame.v;
        frames_.front().first_v = frame.v;
      } else {
        // Later frames start from the IMU-predicted velocity: v_j = v_i + g dt + R_i dV.
        const Eigen::Vector3d dv = frame.pre->GetDeltaVelocity(bias).cast<double>();
        frame.v = frames_.back().v + frames_.back().pose.Rwb * dv +
                  Eigen::Vector3d(0.0, 0.0, -ORB_SLAM3::IMU::GRAVITY_VALUE) * span;
      }
    }
  }
  frame.first_pose = frame.pose;
  frame.first_v = frame.v;
  frame.first_bg = frame.bg;
  frame.first_ba = frame.ba;
  frames_.push_back(std::move(frame));
  if (!options_.marginalize && static_cast<int>(frames_.size()) > std::max(2, options_.window)) {
    // Drop the oldest frame without a prior; optionally carry its velocity/bias to the new front.
    if (options_.carry_slide_velocity_bias_prior) {
      const Frame& popped = frames_.front();
      slide_v_ = popped.v;
      slide_bg_ = popped.bg;
      slide_ba_ = popped.ba;
      slide_prior_valid_ = true;
    }
    frames_.pop_front();
  }
  if (run_solver) {
    optimise();
  }
}

bool VioWindow::interpolatedState(double ratio, VioState* out) const {
  if (out == nullptr || frames_.size() < 2) {
    return false;
  }
  const Frame& first = frames_[frames_.size() - 2];
  const Frame& second = frames_.back();
  const double r = std::min(1.0, std::max(0.0, ratio));
  const ORB_SLAM3::ImuCamPose pose = detail::interpolateBodyPose(first.pose, second.pose, r);
  Eigen::Matrix3d Rcw;
  Eigen::Vector3d tcw;
  BodyCameraPose(pose, &Rcw, &tcw);
  out->valid = true;
  out->T_wc = Eigen::Matrix4d::Identity();
  out->T_wc.block<3, 3>(0, 0) = Rcw.transpose();
  out->T_wc.block<3, 1>(0, 3) = -Rcw.transpose() * tcw;
  out->v_wb = (1.0 - r) * first.v + r * second.v;
  out->bg = (1.0 - r) * first.bg + r * second.bg;
  out->ba = (1.0 - r) * first.ba + r * second.ba;
  out->pose_cov = state_.pose_cov;
  out->vel_cov = state_.vel_cov;
  out->bg_cov = state_.bg_cov;
  out->ba_cov = state_.ba_cov;
  out->state_cov = state_.state_cov;
  return true;
}

void VioWindow::optimise() {
  if (frames_.empty()) {
    state_.valid = false;
    return;
  }
  if (frames_.size() == 1) {
    const Frame& f = frames_.front();
    Eigen::Matrix3d Rcw;
    Eigen::Vector3d tcw;
    BodyCameraPose(f.pose, &Rcw, &tcw);
    state_.valid = true;
    state_.T_wc = Eigen::Matrix4d::Identity();
    state_.T_wc.block<3, 3>(0, 0) = Rcw.transpose();
    state_.T_wc.block<3, 1>(0, 3) = -Rcw.transpose() * tcw;
    state_.v_wb = f.v;
    state_.bg = f.bg;
    state_.ba = f.ba;
    return;
  }

  const int n = static_cast<int>(frames_.size());
  const int window = std::max(2, options_.window);
  const bool transition = options_.marginalize && (n > window);
  // Warm-up: use the plain full-window solve until the window has moved enough for a Schur prior to
  // describe motion.
  const bool warmup = options_.marginalize && !options_.high_rate_block_schur &&
                      (follows_stationary_ || options_.warmup_moving_start) &&
                      (moving_frames_ <= window ||
                       motion_distance_ < std::max(0.0, options_.marginalize_warmup_distance));
  if (warmup && has_prior_) {
    has_prior_ = false;
    prior_ = ORB_SLAM3::MarginalizationPrior();
  }

  // Drop the prior if any referenced frame left the window.
  if (has_prior_) {
    for (const ORB_SLAM3::PriorStateHeader& header : prior_.states) {
      bool found = false;
      for (const Frame& frame : frames_) {
        if (frame.serial == header.kf_id) {
          found = true;
          break;
        }
      }
      if (!found) {
        has_prior_ = false;
        break;
      }
    }
    if (!prior_.usable()) {
      has_prior_ = false;
    }
  }
  const bool prior_active = has_prior_;

  g2o::SparseOptimizer optimizer;
  auto* linear = new g2o::LinearSolverEigen<g2o::BlockSolverX::PoseMatrixType>();
  if (options_.solver_gauss_newton) {
    optimizer.setAlgorithm(
        new g2o::OptimizationAlgorithmGaussNewton(new g2o::BlockSolverX(linear)));
  } else {
    optimizer.setAlgorithm(
        new g2o::OptimizationAlgorithmLevenberg(new g2o::BlockSolverX(linear)));
  }

  struct Refs {
    VertexPose* pose = nullptr;
    VertexVelocity* velocity = nullptr;
    VertexGyroBias* bg = nullptr;
    VertexAccBias* ba = nullptr;
  };
  std::vector<Refs> refs;
  refs.reserve(static_cast<std::size_t>(n));
  for (int i = 0; i < n; ++i) {
    const int id = 4 * i;
    auto* pose = new VertexPose();
    pose->setId(id);
    pose->setEstimate(frames_[static_cast<std::size_t>(i)].pose);
    optimizer.addVertex(pose);
    auto* velocity = new VertexVelocity();
    velocity->setId(id + 1);
    velocity->setEstimate(frames_[static_cast<std::size_t>(i)].v);
    optimizer.addVertex(velocity);
    auto* bg = new VertexGyroBias();
    bg->setId(id + 2);
    bg->setEstimate(frames_[static_cast<std::size_t>(i)].bg);
    optimizer.addVertex(bg);
    auto* ba = new VertexAccBias();
    ba->setId(id + 3);
    ba->setEstimate(frames_[static_cast<std::size_t>(i)].ba);
    optimizer.addVertex(ba);
    if (options_.fix_biases) {
      bg->setFixed(true);
      ba->setFixed(true);
    }
    if (i == 0) {
      // Oldest frame gauge: outside GNSS mode it is fixed at the frame's VO pose; in GNSS mode it is
      // left free with a weak gauge prior.
      const bool gnss_gauge =
          options_.gnss && frames_[static_cast<std::size_t>(i)].has_gnss_position;
      if ((options_.marginalize || options_.vo_anchor) && !gnss_gauge) {
        pose->setEstimate(frames_[static_cast<std::size_t>(i)].vo_pose);
      }
      const bool stationary_gauge =
          options_.fix_oldest_stationary && frames_[static_cast<std::size_t>(i)].stationary;
      if ((options_.fix_oldest || stationary_gauge) && !gnss_gauge) {
        pose->setFixed(true);
      }
    }
    refs.push_back({pose, velocity, bg, ba});
  }

  VertexGyroScale* gyro_scale_vertex = nullptr;
  VertexAccScale* accel_scale_vertex = nullptr;
  if (options_.imu_scale_states) {
    gyro_scale_vertex = new VertexGyroScale();
    gyro_scale_vertex->setId(4 * n + 20);
    gyro_scale_vertex->setEstimate(options_.initial_gyro_scale);
    if (options_.imu_scale_fixed) gyro_scale_vertex->setFixed(true);
    optimizer.addVertex(gyro_scale_vertex);
    accel_scale_vertex = new VertexAccScale();
    accel_scale_vertex->setId(4 * n + 21);
    accel_scale_vertex->setEstimate(options_.initial_accel_scale);
    if (options_.imu_scale_fixed) accel_scale_vertex->setFixed(true);
    optimizer.addVertex(accel_scale_vertex);
    const double scale_info = 1.0 / std::max(1e-6, options_.imu_scale_prior_sigma *
                                                       options_.imu_scale_prior_sigma);
    auto* gyro_prior = new EdgePriorGyroScale(options_.initial_gyro_scale);
    gyro_prior->setVertex(0, gyro_scale_vertex);
    gyro_prior->setInformation(scale_info * Eigen::Matrix3d::Identity());
    optimizer.addEdge(gyro_prior);
    auto* accel_prior = new EdgePriorAccScale(options_.initial_accel_scale);
    accel_prior->setVertex(0, accel_scale_vertex);
    accel_prior->setInformation(scale_info * Eigen::Matrix3d::Identity());
    optimizer.addEdge(accel_prior);
  }

  if (has_high_rate_prior_) {
    int prior_index = -1;
    for (int i = 0; i < n; ++i) {
      if (frames_[static_cast<std::size_t>(i)].serial == high_rate_prior_serial_) {
        prior_index = i;
        break;
      }
    }
    if (prior_index >= 0) {
      auto* constraint = new ORB_SLAM3::ConstraintPoseImu(
          high_rate_prior_R_, high_rate_prior_t_, high_rate_prior_v_, high_rate_prior_bg_,
          high_rate_prior_ba_, high_rate_prior_info_);
      auto* prior = new ORB_SLAM3::EdgePriorPoseImu(constraint);
      prior->setVertex(0, refs[static_cast<std::size_t>(prior_index)].pose);
      prior->setVertex(1, refs[static_cast<std::size_t>(prior_index)].velocity);
      prior->setVertex(2, refs[static_cast<std::size_t>(prior_index)].bg);
      prior->setVertex(3, refs[static_cast<std::size_t>(prior_index)].ba);
      optimizer.addEdge(prior);
    } else {
      has_high_rate_prior_ = false;
    }
  }

  const auto vertexFor = [&](int frame_index, WindowStateKind kind) -> g2o::OptimizableGraph::Vertex* {
    const Refs& r = refs[static_cast<std::size_t>(frame_index)];
    switch (kind) {
      case WindowStateKind::Pose: return r.pose;
      case WindowStateKind::Velocity: return r.velocity;
      case WindowStateKind::GyroBias: return r.bg;
      case WindowStateKind::AccBias: return r.ba;
    }
    return nullptr;
  };
  const auto frameIndexBySerial = [&](int serial) {
    for (int i = 0; i < n; ++i) {
      if (frames_[static_cast<std::size_t>(i)].serial == serial) {
        return i;
      }
    }
    return -1;
  };

  // Previous slide's Schur prior, addressed by (frame serial, state kind); it replaces the factors of
  // the frames it covers.
  ORB_SLAM3::EdgeMarginalizationPrior* prior_edge = nullptr;
  if (prior_active) {
    std::vector<int> local_sizes;
    std::vector<g2o::OptimizableGraph::Vertex*> vertices;
    bool ok = true;
    for (const ORB_SLAM3::PriorStateHeader& header : prior_.states) {
      const int index = frameIndexBySerial(header.kf_id);
      if (index < 0) {
        ok = false;
        break;
      }
      local_sizes.push_back(header.local_size);
      vertices.push_back(vertexFor(index, header.kind));
    }
    if (ok && !vertices.empty()) {
      prior_edge = new ORB_SLAM3::EdgeMarginalizationPrior(prior_.info, prior_.shift, prior_.reference,
                                                           local_sizes);
      for (std::size_t k = 0; k < vertices.size(); ++k) {
        prior_edge->setVertex(static_cast<int>(k), vertices[k]);
      }
      optimizer.addEdge(prior_edge);
    } else {
      has_prior_ = false;
    }
  }
  const bool use_prior = has_prior_ && prior_edge != nullptr;
  const bool full_slide = options_.full_slide;

  std::vector<std::pair<ORB_SLAM3::EdgeInertial*, int>> inertials;
  std::vector<std::pair<ORB_SLAM3::EdgeGyroRW*, int>> gyro_rws;
  std::vector<std::pair<ORB_SLAM3::EdgeAccRW*, int>> acc_rws;
  std::vector<std::pair<EdgePointLine*, int>> visual_edges;
  std::vector<std::pair<EdgePointLineInterp2*, int>> visual_interp2_edges;
  std::vector<std::pair<EdgePointLineInterp3*, int>> visual_interp3_edges;
  std::vector<std::pair<EdgeLidarRelative*, int>> lidar_edges;
  std::vector<std::pair<EdgeGnssCode*, int>> gnss_code_edges;
  std::vector<std::pair<EdgeGnssPhase*, int>> gnss_phase_edges;
  std::vector<std::pair<EdgeGnssCodeInterp*, int>> gnss_code_interp_edges;
  std::vector<std::pair<EdgeGnssPhaseInterp*, int>> gnss_phase_interp_edges;
  std::vector<std::pair<EdgeGnssPosition*, int>> gnss_position_edges;
  std::vector<std::pair<EdgePriorYaw*, int>> gnss_yaw_edges;

  // Retained intervals keep their factors; the partial prior carries only the dropped frame's
  // velocity/bias information.
  const int first_interval = (full_slide && use_prior) ? n - 1 : 1;
  const double sigma = std::max(0.1, options_.visual_sigma);
  const double visual_delta =
      options_.visual_huber_delta > 0.0 ? options_.visual_huber_delta / sigma : 1.345;
  // Skip near-epipole matches whose epipolar line direction is ill-conditioned.
  const double min_line_ratio = 0.15;
  for (int i = std::max(1, first_interval); i < n; ++i) {
    const Frame& frame = frames_[static_cast<std::size_t>(i)];
    // Skip zero-length preintegration; inverting its zero covariance would produce inf/nan.
    if (frame.pre && frame.pre->dT > static_cast<float>(options_.min_imu_dt)) {
      if (options_.imu_scale_states && gyro_scale_vertex != nullptr &&
          accel_scale_vertex != nullptr) {
        auto* inertial = new EdgeInertialScale(frame.pre.get());
        inertial->setVertex(0, refs[static_cast<std::size_t>(i - 1)].pose);
        inertial->setVertex(1, refs[static_cast<std::size_t>(i - 1)].velocity);
        inertial->setVertex(2, refs[static_cast<std::size_t>(i - 1)].bg);
        inertial->setVertex(3, refs[static_cast<std::size_t>(i - 1)].ba);
        inertial->setVertex(4, refs[static_cast<std::size_t>(i)].pose);
        inertial->setVertex(5, refs[static_cast<std::size_t>(i)].velocity);
        inertial->setVertex(6, gyro_scale_vertex);
        inertial->setVertex(7, accel_scale_vertex);
        auto* robust = new g2o::RobustKernelHuber();
        robust->setDelta(options_.imu_huber_delta > 0.0 ? options_.imu_huber_delta
                                                        : std::sqrt(16.92));
        inertial->setRobustKernel(robust);
        optimizer.addEdge(inertial);
      } else {
        auto* inertial = new ORB_SLAM3::EdgeInertial(frame.pre.get());
        inertial->setVertex(0, refs[static_cast<std::size_t>(i - 1)].pose);
        inertial->setVertex(1, refs[static_cast<std::size_t>(i - 1)].velocity);
        inertial->setVertex(2, refs[static_cast<std::size_t>(i - 1)].bg);
        inertial->setVertex(3, refs[static_cast<std::size_t>(i - 1)].ba);
        inertial->setVertex(4, refs[static_cast<std::size_t>(i)].pose);
        inertial->setVertex(5, refs[static_cast<std::size_t>(i)].velocity);
        if (options_.imu_information_scale != 1.0) {
          inertial->setInformation(inertial->information() *
                                   options_.imu_information_scale);
        }
        if (options_.imu_rotation_noise_scale != 1.0 ||
            options_.imu_velocity_noise_scale != 1.0 ||
            options_.imu_position_noise_scale != 1.0) {
          Eigen::Matrix<double, 9, 9> whitening = Eigen::Matrix<double, 9, 9>::Identity();
          const double sr = std::max(1e-6, options_.imu_rotation_noise_scale);
          const double sv = std::max(1e-6, options_.imu_velocity_noise_scale);
          const double sp = std::max(1e-6, options_.imu_position_noise_scale);
          for (int k = 0; k < 3; ++k) {
            whitening(k, k) = 1.0 / sr;
            whitening(3 + k, 3 + k) = 1.0 / sv;
            whitening(6 + k, 6 + k) = 1.0 / sp;
          }
          inertial->setInformation(whitening * inertial->information() * whitening);
        }
        if (options_.imu_huber_delta > 0.0) {
          auto* robust = new g2o::RobustKernelHuber();
          robust->setDelta(options_.imu_huber_delta);
          inertial->setRobustKernel(robust);
        }
        optimizer.addEdge(inertial);
        inertials.emplace_back(inertial, i);
      }

      auto* gyro_rw = new ORB_SLAM3::EdgeGyroRW();
      gyro_rw->setVertex(0, refs[static_cast<std::size_t>(i - 1)].bg);
      gyro_rw->setVertex(1, refs[static_cast<std::size_t>(i)].bg);
      const Eigen::Matrix3d info_gyro =
          frame.pre->C.block<3, 3>(9, 9).cast<double>().inverse() *
          options_.imu_information_scale;
      gyro_rw->setInformation((info_gyro + info_gyro.transpose()) * 0.5);
      optimizer.addEdge(gyro_rw);
      gyro_rws.emplace_back(gyro_rw, i);

      auto* acc_rw = new ORB_SLAM3::EdgeAccRW();
      acc_rw->setVertex(0, refs[static_cast<std::size_t>(i - 1)].ba);
      acc_rw->setVertex(1, refs[static_cast<std::size_t>(i)].ba);
      const Eigen::Matrix3d info_acc =
          frame.pre->C.block<3, 3>(12, 12).cast<double>().inverse() *
          options_.imu_information_scale;
      acc_rw->setInformation((info_acc + info_acc.transpose()) * 0.5);
      optimizer.addEdge(acc_rw);
      acc_rws.emplace_back(acc_rw, i);
    }
    // Point-to-plane factors are the LiDAR measurement; use the relative pose only as fallback.
    if (options_.lidar && frame.lidar_points.empty() && frame.has_lidar_relative) {
      auto* edge = new EdgeLidarRelative(frame.lidar_relative);
      edge->setBodyRelative(options_.lidar_relative_body);
      edge->setVertex(0, refs[static_cast<std::size_t>(i - 1)].pose);
      edge->setVertex(1, refs[static_cast<std::size_t>(i)].pose);
      const double rot_sigma = frame.lidar_relative_rot_sigma > 0.0
                                   ? frame.lidar_relative_rot_sigma
                                   : options_.lidar_relative_rot_sigma;
      const double trans_sigma = frame.lidar_relative_trans_sigma > 0.0
                                     ? frame.lidar_relative_trans_sigma
                                     : options_.lidar_relative_trans_sigma;
      Eigen::Matrix<double, 6, 6> information = Eigen::Matrix<double, 6, 6>::Zero();
      information.block<3, 3>(0, 0) =
          Eigen::Matrix3d::Identity() / std::max(1e-8, rot_sigma * rot_sigma);
      information.block<3, 3>(3, 3) =
          Eigen::Matrix3d::Identity() / std::max(1e-8, trans_sigma * trans_sigma);
      edge->setInformation(information);
      auto* robust = new g2o::RobustKernelHuber();
      robust->setDelta(options_.lidar_huber_delta);
      edge->setRobustKernel(robust);
      optimizer.addEdge(edge);
      lidar_edges.emplace_back(edge, i);
    }
    if (!options_.lidar || options_.lvi_visual) {
      for (const Eigen::Vector4d& match : frame.matches) {
        auto* edge = new EdgePointLine(options_.K);
        edge->setSensorToCamera(options_.T_sc);
        edge->setVertex(0, refs[static_cast<std::size_t>(i - 1)].pose);
        edge->setVertex(1, refs[static_cast<std::size_t>(i)].pose);
        edge->setMeasurement(match);
        edge->setInformation(Eigen::Matrix2d::Identity() / (sigma * sigma));
        auto* robust = new g2o::RobustKernelHuber();
        robust->setDelta(visual_delta);
        edge->setRobustKernel(robust);
        edge->computeError();
        if (!edge->error().allFinite() || edge->lineNorm() < min_line_ratio) {
          delete edge;
          continue;
        }
        optimizer.addEdge(edge);
        visual_edges.emplace_back(edge, i);
      }
    }
    // 20 Hz image observations interpolated from bracketing 10 Hz states, keeping point-line
    // information in the graph without image states.
    for (const VioVisualInterp& obs : frame.visual_interp) {
      if (obs.prev_in_previous_interval && i < 2) continue;  // no i-2 state yet
      for (const Eigen::Vector4d& match : obs.matches) {
        if (obs.prev_in_previous_interval && i >= 2) {
          auto* edge = new EdgePointLineInterp3(options_.K, match, obs.prev_ratio, obs.curr_ratio);
          edge->setSensorToCamera(options_.T_sc);
          edge->setVertex(0, refs[static_cast<std::size_t>(i - 2)].pose);
          edge->setVertex(1, refs[static_cast<std::size_t>(i - 1)].pose);
          edge->setVertex(2, refs[static_cast<std::size_t>(i)].pose);
          edge->setInformation(Eigen::Matrix2d::Identity() / (sigma * sigma));
          auto* robust = new g2o::RobustKernelHuber();
          robust->setDelta(visual_delta);
          edge->setRobustKernel(robust);
          edge->computeError();
          if (!edge->error().allFinite() || edge->lineNorm() < min_line_ratio) {
            delete edge;
            continue;
          }
          optimizer.addEdge(edge);
          visual_interp3_edges.emplace_back(edge, i);
        } else {
          auto* edge = new EdgePointLineInterp2(options_.K, match, obs.prev_ratio, obs.curr_ratio);
          edge->setSensorToCamera(options_.T_sc);
          edge->setVertex(0, refs[static_cast<std::size_t>(i - 1)].pose);
          edge->setVertex(1, refs[static_cast<std::size_t>(i)].pose);
          edge->setInformation(Eigen::Matrix2d::Identity() / (sigma * sigma));
          auto* robust = new g2o::RobustKernelHuber();
          robust->setDelta(visual_delta);
          edge->setRobustKernel(robust);
          edge->computeError();
          if (!edge->error().allFinite() || edge->lineNorm() < min_line_ratio) {
            delete edge;
            continue;
          }
          optimizer.addEdge(edge);
          visual_interp2_edges.emplace_back(edge, i);
        }
      }
    }
  }

  // Direct 1 Hz inertial edges between epoch frames; intermediate scan frames remain pose-only.
  for (int i = 1; i < n; ++i) {
    const Frame& frame = frames_[static_cast<std::size_t>(i)];
    if (!frame.epoch_pre || frame.epoch_prev_serial < 0) {
      continue;
    }
    int prev = -1;
    for (int j = 0; j < i; ++j) {
      if (frames_[static_cast<std::size_t>(j)].serial == frame.epoch_prev_serial) {
        prev = j;
        break;
      }
    }
    if (prev < 0) {
      continue;
    }
    if (options_.imu_scale_states && gyro_scale_vertex != nullptr &&
        accel_scale_vertex != nullptr) {
      auto* inertial = new EdgeInertialScale(frame.epoch_pre.get());
      inertial->setVertex(0, refs[static_cast<std::size_t>(prev)].pose);
      inertial->setVertex(1, refs[static_cast<std::size_t>(prev)].velocity);
      inertial->setVertex(2, refs[static_cast<std::size_t>(prev)].bg);
      inertial->setVertex(3, refs[static_cast<std::size_t>(prev)].ba);
      inertial->setVertex(4, refs[static_cast<std::size_t>(i)].pose);
      inertial->setVertex(5, refs[static_cast<std::size_t>(i)].velocity);
      inertial->setVertex(6, gyro_scale_vertex);
      inertial->setVertex(7, accel_scale_vertex);
      auto* robust = new g2o::RobustKernelHuber();
      robust->setDelta(options_.imu_huber_delta > 0.0 ? options_.imu_huber_delta
                                                      : std::sqrt(16.92));
      inertial->setRobustKernel(robust);
      optimizer.addEdge(inertial);
    } else {
      auto* inertial = new ORB_SLAM3::EdgeInertial(frame.epoch_pre.get());
      inertial->setVertex(0, refs[static_cast<std::size_t>(prev)].pose);
      inertial->setVertex(1, refs[static_cast<std::size_t>(prev)].velocity);
      inertial->setVertex(2, refs[static_cast<std::size_t>(prev)].bg);
      inertial->setVertex(3, refs[static_cast<std::size_t>(prev)].ba);
      inertial->setVertex(4, refs[static_cast<std::size_t>(i)].pose);
      inertial->setVertex(5, refs[static_cast<std::size_t>(i)].velocity);
      auto* robust = new g2o::RobustKernelHuber();
      robust->setDelta(options_.imu_huber_delta > 0.0 ? options_.imu_huber_delta
                                                      : std::sqrt(16.92));
      inertial->setRobustKernel(robust);
      optimizer.addEdge(inertial);
    }

    auto* gyro_rw = new ORB_SLAM3::EdgeGyroRW();
    gyro_rw->setVertex(0, refs[static_cast<std::size_t>(prev)].bg);
    gyro_rw->setVertex(1, refs[static_cast<std::size_t>(i)].bg);
    const Eigen::Matrix3d info_gyro =
        frame.epoch_pre->C.block<3, 3>(9, 9).cast<double>().inverse();
    gyro_rw->setInformation((info_gyro + info_gyro.transpose()) * 0.5);
    optimizer.addEdge(gyro_rw);

    auto* acc_rw = new ORB_SLAM3::EdgeAccRW();
    acc_rw->setVertex(0, refs[static_cast<std::size_t>(prev)].ba);
    acc_rw->setVertex(1, refs[static_cast<std::size_t>(i)].ba);
    const Eigen::Matrix3d info_acc =
        frame.epoch_pre->C.block<3, 3>(12, 12).cast<double>().inverse();
    acc_rw->setInformation((info_acc + info_acc.transpose()) * 0.5);
    optimizer.addEdge(acc_rw);
  }
  for (int i = 0; i < n; ++i) {
    const Frame& frame = frames_[static_cast<std::size_t>(i)];
    if (!frame.auxiliary_state_prior) {
      continue;
    }
    auto* velocity_prior = new ORB_SLAM3::EdgePriorVelocity(Eigen::Vector3d::Zero());
    velocity_prior->setVertex(0, refs[static_cast<std::size_t>(i)].velocity);
    velocity_prior->setInformation(Eigen::Matrix3d::Identity());
    optimizer.addEdge(velocity_prior);
    auto* gyro_prior = new ORB_SLAM3::EdgePriorGyro(Eigen::Vector3f::Zero());
    gyro_prior->setVertex(0, refs[static_cast<std::size_t>(i)].bg);
    gyro_prior->setInformation(100.0 * Eigen::Matrix3d::Identity());
    optimizer.addEdge(gyro_prior);
    auto* acc_prior = new ORB_SLAM3::EdgePriorAcc(Eigen::Vector3f::Zero());
    acc_prior->setVertex(0, refs[static_cast<std::size_t>(i)].ba);
    acc_prior->setInformation(100.0 * Eigen::Matrix3d::Identity());
    optimizer.addEdge(acc_prior);
  }

  // LiDAR point-to-plane residuals, unary on each frame's pose; frame 0 is fixed and omitted.
  std::vector<std::pair<EdgeLidarPlane*, int>> lidar_plane_edges;
  if (options_.lidar) {
    const double point_sigma = std::max(1e-3, options_.lidar_point_sigma);
    const double point_information = 1.0 / (point_sigma * point_sigma);
    for (int i = 1; i < n; ++i) {
      for (const VioLidarPlanePoint& point : frames_[static_cast<std::size_t>(i)].lidar_points) {
        auto* edge = new EdgeLidarPlane(point.point, point.normal);
        edge->setBodyRelative(options_.lidar_plane_body);
        edge->setMeasurement(point.target);
        edge->setVertex(0, refs[static_cast<std::size_t>(i)].pose);
        edge->setInformation(Eigen::Matrix<double, 1, 1>::Constant(point_information));
        auto* robust = new g2o::RobustKernelHuber();
        robust->setDelta(options_.lidar_point_huber_delta);
        edge->setRobustKernel(robust);
        optimizer.addEdge(edge);
        lidar_plane_edges.emplace_back(edge, i);
      }
    }
  }

  // LVI visual factor: the epipolar VO's LiDAR-relative pose over the scan interval, added alongside
  // the point-to-plane factors.
  if (options_.lidar) {
    for (int i = 1; i < n; ++i) {
      const Frame& frame = frames_[static_cast<std::size_t>(i)];
      if (!frame.has_visual_relative) {
        continue;
      }
      auto* edge = new EdgeLidarRelative(frame.visual_relative);
      edge->setVertex(0, refs[static_cast<std::size_t>(i - 1)].pose);
      edge->setVertex(1, refs[static_cast<std::size_t>(i)].pose);
      const double rot_sigma = frame.visual_relative_rot_sigma > 0.0
                                   ? frame.visual_relative_rot_sigma
                                   : options_.visual_relative_rot_sigma;
      const double trans_sigma = frame.visual_relative_trans_sigma > 0.0
                                     ? frame.visual_relative_trans_sigma
                                     : options_.visual_relative_trans_sigma;
      Eigen::Matrix<double, 6, 6> information = Eigen::Matrix<double, 6, 6>::Zero();
      information.block<3, 3>(0, 0) =
          Eigen::Matrix3d::Identity() / std::max(1e-8, rot_sigma * rot_sigma);
      information.block<3, 3>(3, 3) =
          Eigen::Matrix3d::Identity() / std::max(1e-8, trans_sigma * trans_sigma);
      edge->setInformation(information);
      auto* robust = new g2o::RobustKernelHuber();
      robust->setDelta(options_.visual_relative_huber_delta);
      edge->setRobustKernel(robust);
      optimizer.addEdge(edge);
      // Same edge type and vertices as lidar edges; include it in the covariance list.
      lidar_edges.emplace_back(edge, i);
    }
  }

  // Double-difference GNSS factors, unary on the body pose, added on frames with measurements.
  // Phase ambiguities are fixed values or shared float vertices.
  std::vector<std::pair<EdgeGnssPhase*, int>> pending_phase_edges;
  std::vector<std::pair<EdgeGnssPhaseInterp*, int>> pending_phase_interp_edges;
  // Float-ambiguity vertices for this solve, rebuilt from gnss_ambiguities_ each call.
  std::map<std::string, VertexAmbiguity*> phase_vertices;
  std::map<const VertexAmbiguity*, double> phase_prior_sigma;
  int next_ambiguity_id = 1000000;
  if (options_.gnss) {
    const double gnss_weight = options_.gnss_weight > 0.0 ? options_.gnss_weight : 1.0;
    const auto ensureAmbiguity = [&](const std::string& key, double initial,
                                     double prior_value, double prior_sigma,
                                     bool fixed) -> VertexAmbiguity* {
      auto existing = phase_vertices.find(key);
      if (existing != phase_vertices.end()) return existing->second;
      auto* vertex = new VertexAmbiguity();
      vertex->setId(next_ambiguity_id++);
      vertex->setEstimate(initial);
      if (fixed) vertex->setFixed(true);
      optimizer.addVertex(vertex);
      phase_vertices.emplace(key, vertex);
      if (!fixed) {
        const double sigma = std::max(1e-3, prior_sigma);
        auto* prior = new EdgeAmbiguityPrior(prior_value);
        prior->setVertex(0, vertex);
        prior->setInformation(
            Eigen::Matrix<double, 1, 1>::Constant(1.0 / (sigma * sigma)));
        optimizer.addEdge(prior);
        phase_prior_sigma[vertex] = sigma;
      } else {
        phase_prior_sigma[vertex] = 0.0;
      }
      return vertex;
    };
    VertexAmbiguity* zero_ambiguity = nullptr;
    const auto directAmbiguityFor = [&](const VioGnssPhase& phase)
        -> std::pair<VertexAmbiguity*, VertexAmbiguity*> {
      if (zero_ambiguity == nullptr) {
        zero_ambiguity = new VertexAmbiguity();
        zero_ambiguity->setId(next_ambiguity_id++);
        zero_ambiguity->setEstimate(0.0);
        zero_ambiguity->setFixed(true);
        optimizer.addVertex(zero_ambiguity);
      }
      // Use a separate key suffix for fixed and float epochs so both modes can coexist in one window.
      const bool fixed = phase.ambiguity_fixed;
      const std::string key = phase.key + (fixed ? "|F" : "|A");
      double sigma = phase.ambiguity_sigma > 0.0 ? phase.ambiguity_sigma
                                                 : options_.gnss_ambiguity_prior_sigma;
      if (!(sigma > 0.0) || !std::isfinite(sigma)) sigma = 30.0;
      VertexAmbiguity* amb = ensureAmbiguity(key, phase.ambiguity, phase.ambiguity,
                                             sigma, fixed);
      return {amb, zero_ambiguity};
    };
    const auto ambiguityFor = directAmbiguityFor;
    for (int i = 1; i < n; ++i) {
      const Frame& frame = frames_[static_cast<std::size_t>(i)];
      for (const VioGnssCode& code : frame.gnss_code) {
        auto* edge = new EdgeGnssCode(code, options_.T_ECEF_G, options_.gnss_lever);
        edge->setVertex(0, refs[static_cast<std::size_t>(i)].pose);
        const double sigma = std::max(1e-3, code.sigma);
        edge->setInformation(
            Eigen::Matrix<double, 1, 1>::Constant(gnss_weight / (sigma * sigma)));
        // Use a Huber kernel against multipath code outliers.
        auto* robust = new g2o::RobustKernelHuber();
        robust->setDelta(options_.gnss_code_huber_delta > 0.0
                             ? options_.gnss_code_huber_delta
                             : 3.0);
        edge->setRobustKernel(robust);
        edge->computeError();
        if (std::fabs(edge->errorData()[0]) > options_.gnss_code_max_innovation) {
          delete edge;
          continue;
        }
        optimizer.addEdge(edge);
        gnss_code_edges.emplace_back(edge, i);
      }
      // Optional RTK position factor on a frame with a GNSS position.
      if (options_.gnss_position_sigma > 0.0 && frame.has_gnss_position) {
        const double sigma = std::max(1e-3, options_.gnss_position_sigma);
        auto* edge = new EdgeGnssPosition(options_.T_ECEF_G, options_.gnss_lever);
        edge->setVertex(0, refs[static_cast<std::size_t>(i)].pose);
        edge->setMeasurement(frame.gnss_position_ecef);
        edge->setInformation(
            Eigen::Matrix3d::Identity() * (gnss_weight / (sigma * sigma)));
        // No robust kernel; the position is already outlier-gated.
        optimizer.addEdge(edge);
        gnss_position_edges.emplace_back(edge, i);
      }
      // Yaw-only prior referenced to the VO/LiDAR yaw in the local world.
      if (options_.gnss_yaw_sigma > 0.0 && frame.has_gnss_position) {
        auto* edge = new EdgePriorYaw(EdgePriorYaw::yawOf(frame.vo_pose));
        edge->setVertex(0, refs[static_cast<std::size_t>(i)].pose);
        const double sigma = std::max(1e-4, options_.gnss_yaw_sigma);
        edge->setInformation(Eigen::Matrix<double, 1, 1>::Constant(1.0 / (sigma * sigma)));
        optimizer.addEdge(edge);
        gnss_yaw_edges.emplace_back(edge, i);
      }
      // Hold phase factors for a second pass, after the visual/code solve is close enough for the
      // innovation gate to reject inconsistent phase observations.
      for (const VioGnssPhase& phase : frame.gnss_phase) {
        const auto ambiguity = ambiguityFor(phase);
        auto* edge = new EdgeGnssPhase(phase, options_.T_ECEF_G, options_.gnss_lever);
        edge->setVertex(0, refs[static_cast<std::size_t>(i)].pose);
        edge->setVertex(1, ambiguity.first);
        edge->setVertex(2, ambiguity.second);
        const double sigma = std::max(1e-4, phase.sigma);
        edge->setInformation(
            Eigen::Matrix<double, 1, 1>::Constant(gnss_weight / (sigma * sigma)));
        auto* robust = new g2o::RobustKernelHuber();
        robust->setDelta(3.0);
        edge->setRobustKernel(robust);
        pending_phase_edges.emplace_back(edge, i);
      }
      // GNSS epochs inside (i-1, i], interpolated on the two bracketing poses without extra states.
      for (const VioInterpGnss& epoch : frame.gnss_interp) {
        const double ratio = std::min(1.0, std::max(0.0, epoch.ratio));
        for (const VioGnssCode& code : epoch.code) {
          auto* edge = new EdgeGnssCodeInterp(code, options_.T_ECEF_G, options_.gnss_lever, ratio);
          edge->setVertex(0, refs[static_cast<std::size_t>(i - 1)].pose);
          edge->setVertex(1, refs[static_cast<std::size_t>(i)].pose);
          const double sigma = std::max(1e-3, code.sigma);
          edge->setInformation(
              Eigen::Matrix<double, 1, 1>::Constant(gnss_weight / (sigma * sigma)));
          auto* robust = new g2o::RobustKernelHuber();
          robust->setDelta(options_.gnss_code_huber_delta > 0.0
                               ? options_.gnss_code_huber_delta
                               : 3.0);
          edge->setRobustKernel(robust);
          edge->computeError();
          if (std::fabs(edge->errorData()[0]) > options_.gnss_code_max_innovation) {
            delete edge;
            continue;
          }
          optimizer.addEdge(edge);
          gnss_code_interp_edges.emplace_back(edge, i);
        }
        for (const VioGnssPhase& phase : epoch.phase) {
          const auto ambiguity = ambiguityFor(phase);
          auto* edge =
              new EdgeGnssPhaseInterp(phase, options_.T_ECEF_G, options_.gnss_lever, ratio);
          edge->setVertex(0, refs[static_cast<std::size_t>(i - 1)].pose);
          edge->setVertex(1, refs[static_cast<std::size_t>(i)].pose);
          edge->setVertex(2, ambiguity.first);
          edge->setVertex(3, ambiguity.second);
          const double sigma = std::max(1e-4, phase.sigma);
          edge->setInformation(
              Eigen::Matrix<double, 1, 1>::Constant(gnss_weight / (sigma * sigma)));
          auto* robust = new g2o::RobustKernelHuber();
          robust->setDelta(3.0);
          edge->setRobustKernel(robust);
          if (options_.high_rate_block_schur) {
            // High-rate block Schur needs phase factors in the first solve, not the second pass.
            optimizer.addEdge(edge);
            gnss_phase_interp_edges.emplace_back(edge, i);
          } else {
            pending_phase_interp_edges.emplace_back(edge, i);
          }
        }
      }
    }
  }

  // Joint trajectory map: rebuild the point-to-plane map from current window poses each solve and add
  // residuals for every retained frame.
  std::vector<std::pair<EdgeBodyPlane*, int>> joint_lidar_edges;
  if (options_.joint_lidar_map || options_.joint_lidar_rebuild) {
    struct MapPoint {
      Eigen::Vector3d world;
      int frame = -1;
      float intensity = 0.0f;
    };
    joint_map_xyz_.clear();
    joint_map_intensity_.clear();
    using VoxelKey = std::array<int, 3>;
    const double voxel = std::max(0.10, options_.joint_lidar_voxel);
    std::map<VoxelKey, std::vector<MapPoint>> map;
    const auto addPoint = [&](const Eigen::Vector3d& world, int source, float intensity) {
      const VoxelKey key = {static_cast<int>(std::floor(world.x() / voxel)),
                            static_cast<int>(std::floor(world.y() / voxel)),
                            static_cast<int>(std::floor(world.z() / voxel))};
      // Cap each voxel at 20 points.
      if (map[key].size() < 20) {
        map[key].push_back(MapPoint{world, source, intensity});
      }
    };
    if (options_.joint_lidar_rebuild) {
      for (std::size_t k = 0; k < rebuild_lidar_keyframes_.size(); ++k) {
        const LidarKeyframe& keyframe = rebuild_lidar_keyframes_[k];
        const Eigen::Matrix3d R = keyframe.T_wb.block<3, 3>(0, 0);
        const Eigen::Vector3d t = keyframe.T_wb.block<3, 1>(0, 3);
        for (std::size_t j = 0; j < keyframe.points_body.size(); ++j) {
          const float intensity =
              j < keyframe.intensity.size() ? keyframe.intensity[j] : 0.0f;
          addPoint(R * keyframe.points_body[j] + t, -1 - static_cast<int>(k), intensity);
        }
      }
    }
    for (int i = 0; i < n; ++i) {
      const Frame& frame = frames_[static_cast<std::size_t>(i)];
      if (frame.lidar_scan_body.empty()) {
        continue;
      }
      const ImuCamPose& pose = refs[static_cast<std::size_t>(i)].pose->estimate();
      for (std::size_t k = 0; k < frame.lidar_scan_body.size(); ++k) {
        const Eigen::Vector3d& body = frame.lidar_scan_body[k];
        const Eigen::Vector3d world = pose.Rwb * body + pose.twb;
        const float intensity =
            k < frame.lidar_scan_intensity.size() ? frame.lidar_scan_intensity[k] : 0.0f;
        addPoint(world, i, intensity);
        joint_map_xyz_.push_back(static_cast<float>(world.x()));
        joint_map_xyz_.push_back(static_cast<float>(world.y()));
        joint_map_xyz_.push_back(static_cast<float>(world.z()));
        joint_map_intensity_.push_back(intensity);
      }
    }
    const double sigma = std::max(1e-3, options_.joint_lidar_sigma);
    const double information = 1.0 / (sigma * sigma);
    int max_points = std::max(20, options_.joint_lidar_max_points);
    const int first_frame =
        (options_.joint_lidar_rebuild && options_.fix_oldest) ? 1 : 0;
    for (int i = first_frame; i < n; ++i) {
      const Frame& frame = frames_[static_cast<std::size_t>(i)];
      if (frame.lidar_scan_body.empty()) {
        continue;
      }
      const ImuCamPose& pose = refs[static_cast<std::size_t>(i)].pose->estimate();
      const std::size_t stride =
          std::max<std::size_t>(1, (frame.lidar_scan_body.size() + static_cast<std::size_t>(max_points) - 1) /
                                      static_cast<std::size_t>(max_points));
      int added = 0;
      // One point-plane row per (scan, voxel).
      std::set<VoxelKey> used_voxels;
      for (std::size_t k = 0; k < frame.lidar_scan_body.size() && added < max_points; k += stride) {
        const Eigen::Vector3d& body = frame.lidar_scan_body[k];
        const Eigen::Vector3d world = pose.Rwb * body + pose.twb;
        const int ix = static_cast<int>(std::floor(world.x() / voxel));
        const int iy = static_cast<int>(std::floor(world.y() / voxel));
        const int iz = static_cast<int>(std::floor(world.z() / voxel));
        const VoxelKey key = {ix, iy, iz};
        if (!used_voxels.insert(key).second) {
          continue;
        }
        // Search the voxel and its six face neighbours, keep the nearest points, and require the
        // local plane to be thin.
        struct Candidate {
          double dist_sq = 0.0;
          Eigen::Vector3d point = Eigen::Vector3d::Zero();
        };
        std::vector<Candidate> candidates;
        candidates.reserve(7 * 20);
        static const int kOffsets[7][3] = {{0, 0, 0},  {1, 0, 0},  {0, 1, 0}, {0, 0, 1},
                                           {-1, 0, 0}, {0, -1, 0}, {0, 0, -1}};
        for (const auto& offset : kOffsets) {
          auto it = map.find(VoxelKey{ix + offset[0], iy + offset[1], iz + offset[2]});
          if (it == map.end()) {
            continue;
          }
          for (const MapPoint& p : it->second) {
            if (p.frame == i) {
              continue;  // skip points from this scan
            }
            candidates.push_back(Candidate{(p.world - world).squaredNorm(), p.world});
          }
        }
        if (candidates.size() < 5) {
          continue;
        }
        const std::size_t keep = std::min<std::size_t>(8, candidates.size());
        std::partial_sort(candidates.begin(), candidates.begin() + keep, candidates.end(),
                          [](const Candidate& a, const Candidate& b) {
                            return a.dist_sq < b.dist_sq;
                          });
        if (candidates.front().dist_sq > 1.0) {  // nearest neighbour too far
          continue;
        }
        Eigen::Vector3d mean = Eigen::Vector3d::Zero();
        for (std::size_t j = 0; j < keep; ++j) {
          mean += candidates[j].point;
        }
        mean /= static_cast<double>(keep);
        Eigen::Matrix3d cov = Eigen::Matrix3d::Zero();
        for (std::size_t j = 0; j < keep; ++j) {
          const Eigen::Vector3d d = candidates[j].point - mean;
          cov += d * d.transpose();
        }
        cov /= static_cast<double>(keep);
        Eigen::SelfAdjointEigenSolver<Eigen::Matrix3d> eig(cov);
        if (eig.info() != Eigen::Success) {
          continue;
        }
        const Eigen::Vector3d values = eig.eigenvalues();
        // Reject thick or non-planar neighbourhoods: sqrt(smallest eigenvalue) is the RMS thickness.
        if (values(1) <= 1e-8 || values(0) > 0.10 * values(1) || values(0) > 0.05 * 0.05) {
          continue;
        }
        const Eigen::Vector3d normal = eig.eigenvectors().col(0).normalized();
        if (!normal.allFinite()) {
          continue;
        }
        auto* edge = new EdgeBodyPlane(body, normal);
        // Use the nearest point as the plane measurement.
        edge->setMeasurement(candidates.front().point);
        edge->setVertex(0, refs[static_cast<std::size_t>(i)].pose);
        edge->setInformation(Eigen::Matrix<double, 1, 1>::Constant(information));
        auto* robust = new g2o::RobustKernelHuber();
        robust->setDelta(options_.joint_lidar_huber_delta > 0.0
                             ? options_.joint_lidar_huber_delta
                             : 3.0);
        edge->setRobustKernel(robust);
        optimizer.addEdge(edge);
        joint_lidar_edges.emplace_back(edge, i);
        ++added;
      }
    }
  }

  // Persistent keyframe map: match every retained scan against the map of scans that already left
  // the window.
  if (options_.lidar && options_.joint_lidar_persistent && !persistent_lidar_map_.empty()) {
    const double voxel = std::max(0.10, options_.joint_lidar_voxel);
    const double sigma = std::max(1e-3, options_.joint_lidar_sigma);
    const double information = 1.0 / (sigma * sigma);
    const int max_points = std::max(20, options_.joint_lidar_max_points);
    static const int kOffsets[7][3] = {{0, 0, 0},  {1, 0, 0},  {0, 1, 0}, {0, 0, 1},
                                       {-1, 0, 0}, {0, -1, 0}, {0, 0, -1}};
    for (int i = 1; i < n; ++i) {
      const Frame& frame = frames_[static_cast<std::size_t>(i)];
      if (frame.lidar_scan_body.empty()) {
        continue;
      }
      const ImuCamPose& pose = refs[static_cast<std::size_t>(i)].pose->estimate();
      const std::size_t stride =
          std::max<std::size_t>(1, (frame.lidar_scan_body.size() + static_cast<std::size_t>(max_points) - 1) /
                                      static_cast<std::size_t>(max_points));
      int added = 0;
      std::set<std::array<int, 3>> used_voxels;
      for (std::size_t k = 0; k < frame.lidar_scan_body.size() && added < max_points; k += stride) {
        const Eigen::Vector3d& body = frame.lidar_scan_body[k];
        const Eigen::Vector3d world = pose.Rwb * body + pose.twb;
        const int ix = static_cast<int>(std::floor(world.x() / voxel));
        const int iy = static_cast<int>(std::floor(world.y() / voxel));
        const int iz = static_cast<int>(std::floor(world.z() / voxel));
        const std::array<int, 3> key = {ix, iy, iz};
        if (!used_voxels.insert(key).second) {
          continue;
        }
        struct Candidate {
          double dist_sq = 0.0;
          Eigen::Vector3d point = Eigen::Vector3d::Zero();
        };
        std::vector<Candidate> candidates;
        candidates.reserve(7 * 20);
        for (const auto& offset : kOffsets) {
          auto it = persistent_lidar_map_.find(
              std::array<int, 3>{ix + offset[0], iy + offset[1], iz + offset[2]});
          if (it == persistent_lidar_map_.end()) {
            continue;
          }
          for (const Eigen::Vector4d& p : it->second) {
            candidates.push_back(
                Candidate{(p.head<3>() - world).squaredNorm(), p.head<3>()});
          }
        }
        if (candidates.size() < 5) {
          continue;
        }
        const std::size_t keep = std::min<std::size_t>(8, candidates.size());
        std::partial_sort(candidates.begin(), candidates.begin() + keep, candidates.end(),
                          [](const Candidate& a, const Candidate& b) {
                            return a.dist_sq < b.dist_sq;
                          });
        if (candidates.front().dist_sq > 1.0) {
          continue;
        }
        Eigen::Vector3d mean = Eigen::Vector3d::Zero();
        for (std::size_t j = 0; j < keep; ++j) {
          mean += candidates[j].point;
        }
        mean /= static_cast<double>(keep);
        Eigen::Matrix3d cov = Eigen::Matrix3d::Zero();
        for (std::size_t j = 0; j < keep; ++j) {
          const Eigen::Vector3d d = candidates[j].point - mean;
          cov += d * d.transpose();
        }
        cov /= static_cast<double>(keep);
        Eigen::SelfAdjointEigenSolver<Eigen::Matrix3d> eig(cov);
        if (eig.info() != Eigen::Success) {
          continue;
        }
        const Eigen::Vector3d values = eig.eigenvalues();
        if (values(1) <= 1e-8 || values(0) > 0.10 * values(1) || values(0) > 0.05 * 0.05) {
          continue;
        }
        const Eigen::Vector3d normal = eig.eigenvectors().col(0).normalized();
        if (!normal.allFinite()) {
          continue;
        }
        auto* edge = new EdgeBodyPlane(body, normal);
        edge->setMeasurement(candidates.front().point);
        edge->setVertex(0, refs[static_cast<std::size_t>(i)].pose);
        edge->setInformation(Eigen::Matrix<double, 1, 1>::Constant(information));
        auto* robust = new g2o::RobustKernelHuber();
        robust->setDelta(options_.joint_lidar_huber_delta > 0.0
                             ? options_.joint_lidar_huber_delta
                             : 3.0);
        edge->setRobustKernel(robust);
        optimizer.addEdge(edge);
        joint_lidar_edges.emplace_back(edge, i);
        ++added;
      }
    }
  }

  // Bias priors: applied before the first slide; in visual-only mode every frame gets one to keep the
  // Schur system non-singular.
  ORB_SLAM3::EdgePriorGyro* prior_bg = nullptr;
  ORB_SLAM3::EdgePriorAcc* prior_ba = nullptr;
  std::vector<std::pair<ORB_SLAM3::EdgePriorGyro*, int>> frame_bg_priors;
  std::vector<std::pair<ORB_SLAM3::EdgePriorAcc*, int>> frame_ba_priors;
  const double bias_info = 1.0 / (options_.bias_prior_sigma * options_.bias_prior_sigma);
  if (options_.visual_only) {
    const int first_bias = (full_slide && use_prior) ? n - 1 : 0;
    for (int i = first_bias; i < n; ++i) {
      auto* bg_prior = new ORB_SLAM3::EdgePriorGyro(options_.initial_bg.cast<float>());
      bg_prior->setVertex(0, refs[static_cast<std::size_t>(i)].bg);
      bg_prior->setInformation(bias_info * Eigen::Matrix3d::Identity());
      optimizer.addEdge(bg_prior);
      frame_bg_priors.emplace_back(bg_prior, i);
      auto* ba_prior = new ORB_SLAM3::EdgePriorAcc(options_.initial_ba.cast<float>());
      ba_prior->setVertex(0, refs[static_cast<std::size_t>(i)].ba);
      ba_prior->setInformation(bias_info * Eigen::Matrix3d::Identity());
      optimizer.addEdge(ba_prior);
      frame_ba_priors.emplace_back(ba_prior, i);
    }
  } else if (use_prior || (options_.high_rate_block_schur && options_.high_rate_bias_prior)) {
    // Anchor the newest frame's biases directly; retained frames are covered by the Schur prior.
    const double elapsed = options_.high_rate_bias_prior
                               ? 0.1 * static_cast<double>(std::max(0, marginalized_frames_))
                               : 0.0;
    const double sigma = options_.bias_prior_sigma *
                         (1.0 + std::max(0.0, options_.bias_prior_decay) * elapsed);
    const double newest_bias_info = 1.0 / std::max(1e-12, sigma * sigma);
    auto* bg_prior = new ORB_SLAM3::EdgePriorGyro(options_.initial_bg.cast<float>());
    bg_prior->setVertex(0, refs[static_cast<std::size_t>(n - 1)].bg);
    bg_prior->setInformation(newest_bias_info * Eigen::Matrix3d::Identity());
    optimizer.addEdge(bg_prior);
    frame_bg_priors.emplace_back(bg_prior, n - 1);
    auto* ba_prior = new ORB_SLAM3::EdgePriorAcc(options_.initial_ba.cast<float>());
    ba_prior->setVertex(0, refs[static_cast<std::size_t>(n - 1)].ba);
    ba_prior->setInformation(newest_bias_info * Eigen::Matrix3d::Identity());
    optimizer.addEdge(ba_prior);
    frame_ba_priors.emplace_back(ba_prior, n - 1);
  } else {
    prior_bg = new ORB_SLAM3::EdgePriorGyro(options_.initial_bg.cast<float>());
    prior_bg->setVertex(0, refs[0].bg);
    prior_bg->setInformation(bias_info * Eigen::Matrix3d::Identity());
    optimizer.addEdge(prior_bg);
    prior_ba = new ORB_SLAM3::EdgePriorAcc(options_.initial_ba.cast<float>());
    prior_ba->setVertex(0, refs[0].ba);
    prior_ba->setInformation(bias_info * Eigen::Matrix3d::Identity());
    optimizer.addEdge(prior_ba);
  }

  std::vector<std::pair<ORB_SLAM3::EdgePriorVelocity*, int>> slide_velocity_priors;
  std::vector<std::pair<ORB_SLAM3::EdgePriorGyro*, int>> slide_bg_priors;
  std::vector<std::pair<ORB_SLAM3::EdgePriorAcc*, int>> slide_ba_priors;
  if (options_.carry_slide_velocity_bias_prior && slide_prior_valid_ && !frames_.empty()) {
    auto* velocity_prior = new ORB_SLAM3::EdgePriorVelocity(slide_v_);
    velocity_prior->setVertex(0, refs[0].velocity);
    velocity_prior->setInformation(Eigen::Matrix3d::Identity() /
                                   (options_.slide_velocity_sigma * options_.slide_velocity_sigma));
    optimizer.addEdge(velocity_prior);
    slide_velocity_priors.emplace_back(velocity_prior, 0);
    auto* bg_prior = new ORB_SLAM3::EdgePriorGyro(slide_bg_.cast<float>());
    bg_prior->setVertex(0, refs[0].bg);
    bg_prior->setInformation(Eigen::Matrix3d::Identity() /
                             (options_.slide_bg_sigma * options_.slide_bg_sigma));
    optimizer.addEdge(bg_prior);
    slide_bg_priors.emplace_back(bg_prior, 0);
    auto* ba_prior = new ORB_SLAM3::EdgePriorAcc(slide_ba_.cast<float>());
    ba_prior->setVertex(0, refs[0].ba);
    ba_prior->setInformation(Eigen::Matrix3d::Identity() /
                             (options_.slide_ba_sigma * options_.slide_ba_sigma));
    optimizer.addEdge(ba_prior);
    slide_ba_priors.emplace_back(ba_prior, 0);
  }

  std::vector<std::pair<EdgePriorVelocityBias*, int>> velocity_bias_priors;
  for (int i = 0; i < n; ++i) {
    const Frame& frame = frames_[static_cast<std::size_t>(i)];
    if (!frame.has_velocity_bias_prior) {
      continue;
    }
    auto* edge = new EdgePriorVelocityBias(frame.velocity_bias_prior);
    edge->setVertex(0, refs[static_cast<std::size_t>(i)].velocity);
    edge->setVertex(1, refs[static_cast<std::size_t>(i)].ba);
    edge->setInformation(frame.velocity_bias_information);
    optimizer.addEdge(edge);
    velocity_bias_priors.emplace_back(edge, i);
  }

  // VO absolute-pose anchors for the marginalization path: every frame in warm-up, otherwise the new
  // frame only.
  std::vector<std::pair<ORB_SLAM3::EdgePriorPose*, int>> vo_priors;
  if ((options_.marginalize || options_.vo_anchor) && options_.anchor_per_frame) {
    Eigen::Matrix<double, 6, 6> vo_information = Eigen::Matrix<double, 6, 6>::Zero();
    const double rot_sigma = std::max(1e-4, options_.vo_prior_rot_sigma);
    const double trans_sigma = std::max(1e-4, options_.vo_prior_trans_sigma);
    vo_information.block<3, 3>(0, 0) = Eigen::Matrix3d::Identity() / (rot_sigma * rot_sigma);
    vo_information.block<3, 3>(3, 3) = Eigen::Matrix3d::Identity() / (trans_sigma * trans_sigma);
    // Full slide keeps retained anchors in the Schur prior and adds only the newest.
    const int first_vo = (full_slide && use_prior) ? n - 1 : 1;
    for (int i = first_vo; i < n; ++i) {
      // In GNSS ECEF mode skip the local VO prior so the trajectory is not pinned to the VO.
      if (options_.gnss &&
          frames_[static_cast<std::size_t>(i)].has_gnss_position) {
        continue;
      }
      Eigen::Matrix<double, 6, 1> reference;
      reference.head<3>() = ORB_SLAM3::LogSO3(frames_[static_cast<std::size_t>(i)].vo_pose.Rwb);
      reference.tail<3>() = frames_[static_cast<std::size_t>(i)].vo_pose.twb;
      auto* edge = new ORB_SLAM3::EdgePriorPose(reference);
      edge->setVertex(0, refs[static_cast<std::size_t>(i)].pose);
      edge->setInformation(vo_information);
      optimizer.addEdge(edge);
      vo_priors.emplace_back(edge, i);
    }
  }

  // Weak GNSS gauge prior on the oldest pose, referenced to that frame's VO/LiDAR pose.
  if (options_.gnss && frames_[0].has_gnss_position) {
    Eigen::Matrix<double, 6, 6> gauge_information = Eigen::Matrix<double, 6, 6>::Zero();
    const double rot_sigma = std::max(1e-4, options_.gnss_gauge_rot_sigma);
    const double trans_sigma = std::max(1e-4, options_.gnss_gauge_trans_sigma);
    gauge_information.block<3, 3>(0, 0) = Eigen::Matrix3d::Identity() / (rot_sigma * rot_sigma);
    gauge_information.block<3, 3>(3, 3) = Eigen::Matrix3d::Identity() / (trans_sigma * trans_sigma);
    Eigen::Matrix<double, 6, 1> reference;
    reference.head<3>() = ORB_SLAM3::LogSO3(frames_[0].vo_pose.Rwb);
    reference.tail<3>() = frames_[0].vo_pose.twb;
    auto* edge = new ORB_SLAM3::EdgePriorPose(reference);
    edge->setVertex(0, refs[0].pose);
    edge->setInformation(gauge_information);
    optimizer.addEdge(edge);
    vo_priors.emplace_back(edge, 0);
  }

  // Anchor every frame's rotation to its IMU-propagated gauge orientation.
  if (options_.gnss && options_.gnss_gauge_rot_sigma > 0.0) {
    Eigen::Matrix<double, 6, 6> rot_information = Eigen::Matrix<double, 6, 6>::Zero();
    const double rot_sigma = std::max(1e-4, options_.gnss_gauge_rot_sigma);
    rot_information.block<3, 3>(0, 0) = Eigen::Matrix3d::Identity() / (rot_sigma * rot_sigma);
    for (int i = 1; i < n; ++i) {
      if (!frames_[static_cast<std::size_t>(i)].has_gnss_position) continue;
      Eigen::Matrix<double, 6, 1> reference;
      reference.head<3>() = ORB_SLAM3::LogSO3(frames_[static_cast<std::size_t>(i)].vo_pose.Rwb);
      reference.tail<3>() = frames_[static_cast<std::size_t>(i)].vo_pose.twb;
      auto* edge = new ORB_SLAM3::EdgePriorPose(reference);
      edge->setVertex(0, refs[static_cast<std::size_t>(i)].pose);
      edge->setInformation(rot_information);
      optimizer.addEdge(edge);
      vo_priors.emplace_back(edge, i);
    }
  }

  // Stationary frames get a zero-velocity prior; the full slide adds only the newest frame's prior.
  std::vector<std::pair<ORB_SLAM3::EdgePriorVelocity*, int>> velocity_priors;
  if (options_.visual_only) {
    // Weak velocity prior to keep the Schur complement non-singular; diagnostic only.
    const double sigma = 1.0;  // m/s
    const double info = 1.0 / (sigma * sigma);
    const int first_velocity = (full_slide && use_prior) ? n - 1 : 0;
    for (int i = first_velocity; i < n; ++i) {
      auto* edge = new ORB_SLAM3::EdgePriorVelocity(Eigen::Vector3d::Zero());
      edge->setVertex(0, refs[static_cast<std::size_t>(i)].velocity);
      edge->setInformation(info * Eigen::Matrix3d::Identity());
      optimizer.addEdge(edge);
      velocity_priors.emplace_back(edge, i);
    }
  }
  {
    const double sigma = 0.01;  // m/s
    const double info = 1.0 / (sigma * sigma);
    for (int i = 0; i < n; ++i) {
      if (!frames_[static_cast<std::size_t>(i)].stationary) {
        continue;
      }
      if (full_slide && use_prior && i != n - 1) {
        continue;
      }
      auto* edge = new ORB_SLAM3::EdgePriorVelocity(Eigen::Vector3d::Zero());
      edge->setVertex(0, refs[static_cast<std::size_t>(i)].velocity);
      edge->setInformation(info * Eigen::Matrix3d::Identity());
      optimizer.addEdge(edge);
      velocity_priors.emplace_back(edge, i);
    }
  }

  // Log GNSS pre-fit residuals for selected frames.
  const bool newest_has_gnss = !frames_.back().gnss_code.empty() || !frames_.back().gnss_phase.empty();
  const int serial = frames_.back().serial;
  if (options_.gnss && newest_has_gnss &&
      (serial < 60 || (serial >= 540 && serial <= 580) || serial % 200 == 2)) {
    double code_sq = 0.0, phase_sq = 0.0;
    int code_n = 0, phase_n = 0;
    for (const auto& entry : gnss_code_edges) {
      if (entry.second != n - 1) continue;
      entry.first->computeError();
      code_sq += entry.first->errorData()[0] * entry.first->errorData()[0];
      ++code_n;
    }
    for (const auto& entry : pending_phase_edges) {
      if (entry.second != n - 1) continue;
      entry.first->computeError();
      phase_sq += entry.first->errorData()[0] * entry.first->errorData()[0];
      ++phase_n;
    }
    if (code_n + phase_n > 0) {
      const ORB_SLAM3::ImuCamPose pre = refs[static_cast<std::size_t>(n - 1)].pose->estimate();
      const Eigen::Vector3d antenna =
          detail::gnssAntenna(pre, options_.gnss_lever, options_.T_ECEF_G);
      const double target_distance =
          frames_.back().has_gnss_position
              ? (antenna - frames_.back().gnss_position_ecef).norm()
              : -1.0;
      std::fprintf(stderr,
                   "[GNSS-PRE] serial %d code rms %.2f m (%d), phase rms %.4f m (%d), "
                   "antenna (%.3f %.3f %.3f), target %.2f m\n",
                   frames_.back().serial, code_n ? std::sqrt(code_sq / code_n) : 0.0, code_n,
                   phase_n ? std::sqrt(phase_sq / phase_n) : 0.0, phase_n, antenna.x(),
                   antenna.y(), antenna.z(), target_distance);
    }
  }

  // Pre-fit phase gate; post-fit gate removes inconsistent phase observations.
  std::vector<unsigned char> phase_pre_accept(pending_phase_edges.size(), 0);
  for (std::size_t k = 0; k < pending_phase_edges.size(); ++k) {
    pending_phase_edges[k].first->computeError();
    phase_pre_accept[k] =
        std::fabs(pending_phase_edges[k].first->errorData()[0]) <= options_.gnss_phase_gate ? 1 : 0;
  }
  std::vector<unsigned char> phase_interp_pre_accept(pending_phase_interp_edges.size(), 0);
  for (std::size_t k = 0; k < pending_phase_interp_edges.size(); ++k) {
    pending_phase_interp_edges[k].first->computeError();
    phase_interp_pre_accept[k] =
        std::fabs(pending_phase_interp_edges[k].first->errorData()[0]) <= options_.gnss_phase_gate
            ? 1
            : 0;
  }

  optimizer.initializeOptimization();
  // Solve the window from the previous solution.
  optimizer.optimize(std::max(1, options_.solver_iterations));

  // Second pass: add phase observations accepted by the pre-fit gate to the same graph.
  std::size_t phase_added = 0;
  std::size_t phase_rejected = 0;
  for (std::size_t k = 0; k < pending_phase_edges.size(); ++k) {
    EdgeGnssPhase* edge = pending_phase_edges[k].first;
    edge->computeError();
    // Accept if the observation passed either the pre-fit or the current gate.
    const bool accepted =
        phase_pre_accept[k] ||
        std::fabs(edge->errorData()[0]) <= options_.gnss_phase_gate;
    if (accepted) {
      optimizer.addEdge(edge);
      gnss_phase_edges.push_back(pending_phase_edges[k]);
      ++phase_added;
    } else {
      delete edge;
      ++phase_rejected;
    }
  }
  pending_phase_edges.clear();
  std::size_t phase_interp_added = 0;
  for (std::size_t k = 0; k < pending_phase_interp_edges.size(); ++k) {
    EdgeGnssPhaseInterp* edge = pending_phase_interp_edges[k].first;
    edge->computeError();
    const bool accepted =
        phase_interp_pre_accept[k] ||
        std::fabs(edge->errorData()[0]) <= options_.gnss_phase_gate;
    if (accepted) {
      optimizer.addEdge(edge);
      gnss_phase_interp_edges.push_back(pending_phase_interp_edges[k]);
      ++phase_interp_added;
    } else {
      delete edge;
      ++phase_rejected;
    }
  }
  pending_phase_interp_edges.clear();
  if (phase_added > 0 || phase_interp_added > 0) {
    optimizer.initializeOptimization();
    optimizer.optimize(4);
    // Post-fit outlier removal; remove inconsistent phase edges and solve again.
    std::size_t phase_removed = 0;
    for (auto it = gnss_phase_edges.begin(); it != gnss_phase_edges.end();) {
      EdgeGnssPhase* edge = it->first;
      edge->computeError();
      const double gate = options_.gnss_phase_post_gate > 0.0
                              ? options_.gnss_phase_post_gate
                              : std::max(0.15, 6.0 * edge->sigma());
      if (std::fabs(edge->errorData()[0]) > gate) {
        // removeEdge deletes the edge, so do not delete it again.
        optimizer.removeEdge(edge);
        it = gnss_phase_edges.erase(it);
        ++phase_removed;
      } else {
        ++it;
      }
    }
    for (auto it = gnss_phase_interp_edges.begin(); it != gnss_phase_interp_edges.end();) {
      EdgeGnssPhaseInterp* edge = it->first;
      edge->computeError();
      const double gate = options_.gnss_phase_post_gate > 0.0
                              ? options_.gnss_phase_post_gate
                              : std::max(0.15, 6.0 * edge->sigma());
      if (std::fabs(edge->errorData()[0]) > gate) {
        optimizer.removeEdge(edge);
        it = gnss_phase_interp_edges.erase(it);
        ++phase_removed;
      } else {
        ++it;
      }
    }
    if (phase_removed > 0) {
      optimizer.initializeOptimization();
      optimizer.optimize(4);
    }
  }

  // Carry float ambiguity estimates to the next solve; the map is the persistent state.
  if (options_.gnss_float_ambiguity) {
    for (const auto& entry : phase_vertices) {
      if (entry.second == nullptr) continue;
      gnss_ambiguities_[entry.first] = entry.second->estimate();
    }
  }

  if (options_.gnss && newest_has_gnss &&
      (serial < 60 || (serial >= 540 && serial <= 580) || serial % 200 == 2)) {
    double code_sq = 0.0, phase_sq = 0.0;
    int code_n = 0, phase_n = 0;
    for (const auto& entry : gnss_code_edges) {
      if (entry.second != n - 1) continue;
      entry.first->computeError();
      code_sq += entry.first->errorData()[0] * entry.first->errorData()[0];
      ++code_n;
    }
    for (const auto& entry : gnss_phase_edges) {
      if (entry.second != n - 1) continue;
      entry.first->computeError();
      phase_sq += entry.first->errorData()[0] * entry.first->errorData()[0];
      ++phase_n;
    }
    const ORB_SLAM3::ImuCamPose solved = refs[static_cast<std::size_t>(n - 1)].pose->estimate();
    const double moved = (solved.twb - frames_.back().vo_pose.twb).norm();
    const Eigen::Vector3d solved_antenna =
        detail::gnssAntenna(solved, options_.gnss_lever, options_.T_ECEF_G);
    const double target_distance =
        frames_.back().has_gnss_position
            ? (solved_antenna - frames_.back().gnss_position_ecef).norm()
            : -1.0;
    const double gauge_offset =
        (refs[0].pose->estimate().twb - frames_[0].vo_pose.twb).norm();
    std::fprintf(stderr,
                 "[GNSS-POST] serial %d moved %.2f m from VO, code rms %.2f m (%d), phase rms %.4f m "
                 "(%d), gate +%zu/-%zu, target %.2f m, oldest %.2f m from VO\n",
                 serial, moved, code_n ? std::sqrt(code_sq / code_n) : 0.0, code_n,
                 phase_n ? std::sqrt(phase_sq / phase_n) : 0.0, phase_n, phase_added,
                 phase_rejected, target_distance, gauge_offset);
  }

  for (int i = 0; i < n; ++i) {
    frames_[static_cast<std::size_t>(i)].pose = refs[static_cast<std::size_t>(i)].pose->estimate();
    frames_[static_cast<std::size_t>(i)].v = refs[static_cast<std::size_t>(i)].velocity->estimate();
    frames_[static_cast<std::size_t>(i)].bg = refs[static_cast<std::size_t>(i)].bg->estimate();
    frames_[static_cast<std::size_t>(i)].ba = refs[static_cast<std::size_t>(i)].ba->estimate();
  }

  const Frame& last = frames_.back();
  Eigen::Matrix3d Rcw;
  Eigen::Vector3d tcw;
  BodyCameraPose(last.pose, &Rcw, &tcw);
  state_.valid = true;
  state_.T_wc = Eigen::Matrix4d::Identity();
  state_.T_wc.block<3, 3>(0, 0) = Rcw.transpose();
  state_.T_wc.block<3, 1>(0, 3) = -Rcw.transpose() * tcw;
  state_.v_wb = last.v;
  state_.bg = last.bg;
  state_.ba = last.ba;
  state_.lidar_relative_edges = static_cast<int>(lidar_edges.size());
  state_.lidar_map_edges = static_cast<int>(joint_lidar_edges.size());

  // Interpolated states for epochs attached to the newest interval, using the same poses and ratio as
  // the DD edges.
  solved_interp_states_.clear();
  if (n >= 2) {
    const Frame& previous = frames_[static_cast<std::size_t>(n - 2)];
    const Frame& newest = frames_.back();
    const ORB_SLAM3::ImuCamPose& p0 = refs[static_cast<std::size_t>(n - 2)].pose->estimate();
    const ORB_SLAM3::ImuCamPose& p1 = refs[static_cast<std::size_t>(n - 1)].pose->estimate();
    for (const VioInterpGnss& epoch : newest.gnss_interp) {
      const double r = std::min(1.0, std::max(0.0, epoch.ratio));
      const ORB_SLAM3::ImuCamPose interp = detail::interpolateBodyPose(p0, p1, r);
      VioState state;
      state.valid = true;
      state.T_wc = Eigen::Matrix4d::Identity();
      state.T_wc.block<3, 3>(0, 0) = interp.Rwb;
      state.T_wc.block<3, 1>(0, 3) = interp.twb;
      state.v_wb = (1.0 - r) * previous.v + r * newest.v;
      state.bg = (1.0 - r) * previous.bg + r * newest.bg;
      state.ba = (1.0 - r) * previous.ba + r * newest.ba;
      state.lidar_relative_edges = state_.lidar_relative_edges;
      state.lidar_map_edges = state_.lidar_map_edges;
      solved_interp_states_.push_back(state);
    }
  }

  solved_frame_poses_.clear();
  solved_frame_poses_.reserve(static_cast<std::size_t>(n));
  for (int i = 0; i < n; ++i) {
    const ORB_SLAM3::ImuCamPose& pose = refs[static_cast<std::size_t>(i)].pose->estimate();
    Eigen::Matrix4d T_wb = Eigen::Matrix4d::Identity();
    T_wb.block<3, 3>(0, 0) = pose.Rwb;
    T_wb.block<3, 1>(0, 3) = pose.twb;
    solved_frame_poses_.emplace_back(frames_[static_cast<std::size_t>(i)].stamp, std::move(T_wb));
  }

  if (options_.compute_covariance || options_.debug_residuals) {
  // Marginal covariance of the current state: assemble the 15n x 15n information matrix from the
  // factors' Jacobians, remove the fixed oldest pose, and invert densely.
  const int dim = 15 * n;
  Eigen::MatrixXd H = Eigen::MatrixXd::Zero(dim, dim);
  if (has_high_rate_prior_) {
    for (int i = 0; i < n; ++i) {
      if (frames_[static_cast<std::size_t>(i)].serial == high_rate_prior_serial_) {
        addFactor(&H, Eigen::Matrix<double, 15, 15>::Identity(), high_rate_prior_info_, 1.0,
                  {{15 * i, 15}});
        break;
      }
    }
  }
  for (const auto& entry : inertials) {
    ORB_SLAM3::EdgeInertial* edge = entry.first;
    const int i = entry.second;
    edge->computeError();
    const Eigen::MatrixXd J = edge->EstimateJacobian();
    const std::vector<Var> vars = {{15 * (i - 1), 6},       {15 * (i - 1) + 6, 3},
                                   {15 * (i - 1) + 9, 3},   {15 * (i - 1) + 12, 3},
                                   {15 * i, 6},             {15 * i + 6, 3}};
    addFactor(&H, J, edge->information(), robustWeight(edge), vars);
  }
  for (const auto& entry : gyro_rws) {
    const int i = entry.second;
    Eigen::MatrixXd J = Eigen::MatrixXd::Zero(3, 6);
    J.block<3, 3>(0, 0) = -Eigen::Matrix3d::Identity();
    J.block<3, 3>(0, 3) = Eigen::Matrix3d::Identity();
    const std::vector<Var> vars = {{15 * (i - 1) + 9, 3}, {15 * i + 9, 3}};
    addFactor(&H, J, entry.first->information(), 1.0, vars);
  }
  for (const auto& entry : acc_rws) {
    const int i = entry.second;
    Eigen::MatrixXd J = Eigen::MatrixXd::Zero(3, 6);
    J.block<3, 3>(0, 0) = -Eigen::Matrix3d::Identity();
    J.block<3, 3>(0, 3) = Eigen::Matrix3d::Identity();
    const std::vector<Var> vars = {{15 * (i - 1) + 12, 3}, {15 * i + 12, 3}};
    addFactor(&H, J, entry.first->information(), 1.0, vars);
  }
  const Eigen::MatrixXd neg_identity = -Eigen::Matrix3d::Identity();
  const Eigen::MatrixXd prior_information = bias_info * Eigen::Matrix3d::Identity();
  if (prior_bg != nullptr && prior_ba != nullptr) {
    addFactor(&H, neg_identity, prior_information, 1.0, {{9, 3}});
    addFactor(&H, neg_identity, prior_information, 1.0, {{12, 3}});
  }
  for (const auto& entry : frame_bg_priors) {
    addFactor(&H, neg_identity, prior_information, 1.0, {{15 * entry.second + 9, 3}});
  }
  for (const auto& entry : frame_ba_priors) {
    addFactor(&H, neg_identity, prior_information, 1.0, {{15 * entry.second + 12, 3}});
  }
  for (const auto& entry : vo_priors) {
    const int i = entry.second;
    addFactor(&H, entry.first->computeJacobian(), entry.first->information(), 1.0,
              {{15 * i, 6}});
  }
  for (const auto& entry : velocity_priors) {
    const int i = entry.second;
    addFactor(&H, Eigen::Matrix3d::Identity(), entry.first->information(), 1.0, {{15 * i + 6, 3}});
  }
  for (const auto& entry : visual_edges) {
    EdgePointLine* edge = entry.first;
    const int i = entry.second;
    Eigen::Matrix<double, 2, 6> Ji, Jj;
    edge->computeJacobians(&Ji, &Jj);
    Eigen::MatrixXd J(2, 12);
    J.block<2, 6>(0, 0) = Ji;
    J.block<2, 6>(0, 6) = Jj;
    const std::vector<Var> vars = {{15 * (i - 1), 6}, {15 * i, 6}};
    addFactor(&H, J, edge->information(), robustWeight(edge), vars);
  }
  for (const auto& entry : lidar_edges) {
    EdgeLidarRelative* edge = entry.first;
    const int i = entry.second;
    Eigen::Matrix<double, 6, 6> Ji, Jj;
    edge->computeJacobians(&Ji, &Jj);
    Eigen::MatrixXd J(6, 12);
    J.block<6, 6>(0, 0) = Ji;
    J.block<6, 6>(0, 6) = Jj;
    const std::vector<Var> vars = {{15 * (i - 1), 6}, {15 * i, 6}};
    addFactor(&H, J, edge->information(), robustWeight(edge), vars);
  }
  for (const auto& entry : joint_lidar_edges) {
    const int i = entry.second;
    Eigen::Matrix<double, 1, 6> J;
    entry.first->computeJacobian(&J);
    addFactor(&H, J, entry.first->information(), robustWeight(entry.first), {{15 * i, 6}});
  }
  for (const auto& entry : lidar_plane_edges) {
    EdgeLidarPlane* edge = entry.first;
    const int i = entry.second;
    Eigen::Matrix<double, 1, 6> J;
    edge->computeJacobian(&J);
    Eigen::MatrixXd info = edge->information();
    addFactor(&H, J, info, robustWeight(edge), {{15 * i, 6}});
  }
  for (const auto& entry : gnss_code_edges) {
    EdgeGnssCode* edge = entry.first;
    const int i = entry.second;
    Eigen::Matrix<double, 1, 6> J;
    edge->computeJacobian(&J);
    Eigen::MatrixXd info = edge->information();
    addFactor(&H, J, info, 1.0, {{15 * i, 6}});
  }
  for (const auto& entry : gnss_code_interp_edges) {
    EdgeGnssCodeInterp* edge = entry.first;
    const int i = entry.second;
    Eigen::Matrix<double, 1, 6> Ji, Jj;
    edge->computeJacobians(&Ji, &Jj);
    Eigen::MatrixXd J(1, 12);
    J.block<1, 6>(0, 0) = Ji;
    J.block<1, 6>(0, 6) = Jj;
    Eigen::MatrixXd info = edge->information();
    addFactor(&H, J, info, robustWeight(edge), {{15 * (i - 1), 6}, {15 * i, 6}});
  }
  for (const auto& entry : gnss_position_edges) {
    EdgeGnssPosition* edge = entry.first;
    const int i = entry.second;
    Eigen::Matrix<double, 3, 6> J;
    edge->computeJacobian(&J);
    Eigen::MatrixXd info = edge->information();
    addFactor(&H, J, info, robustWeight(edge), {{15 * i, 6}});
  }
  for (const auto& entry : gnss_yaw_edges) {
    EdgePriorYaw* edge = entry.first;
    const int i = entry.second;
    Eigen::Matrix<double, 1, 6> J;
    edge->computeJacobian(&J);
    addFactor(&H, J, edge->information(), 1.0, {{15 * i, 6}});
  }
  for (const auto& entry : gnss_phase_edges) {
    EdgeGnssPhase* edge = entry.first;
    const int i = entry.second;
    Eigen::Matrix<double, 1, 6> J;
    edge->computeJacobian(&J);
    Eigen::MatrixXd info = edge->information();
    addFactor(&H, J, info, robustWeight(edge), {{15 * i, 6}});
  }
  for (const auto& entry : gnss_phase_interp_edges) {
    EdgeGnssPhaseInterp* edge = entry.first;
    const int i = entry.second;
    Eigen::Matrix<double, 1, 6> Ji, Jj;
    edge->computePoseJacobians(&Ji, &Jj);
    Eigen::MatrixXd J(1, 12);
    J.block<1, 6>(0, 0) = Ji;
    J.block<1, 6>(0, 6) = Jj;
    Eigen::MatrixXd info = edge->information();
    addFactor(&H, J, info, robustWeight(edge), {{15 * (i - 1), 6}, {15 * i, 6}});
  }
  // Add the dense Schur prior information block directly to H.
  if (use_prior) {
    int prior_base = 0;
    for (const ORB_SLAM3::PriorStateHeader& a : prior_.states) {
      const int index_a = frameIndexBySerial(a.kf_id);
      if (index_a < 0) {
        continue;
      }
      const int offset_a = 15 * index_a + stateOffset(a.kind);
      int prior_base_b = 0;
      for (const ORB_SLAM3::PriorStateHeader& b : prior_.states) {
        const int index_b = frameIndexBySerial(b.kf_id);
        if (index_b >= 0) {
          const int offset_b = 15 * index_b + stateOffset(b.kind);
          H.block(offset_a, offset_b, a.local_size, b.local_size) +=
              prior_.info.block(prior_base, prior_base_b, a.local_size, b.local_size);
        }
        prior_base_b += b.local_size;
      }
      prior_base += a.local_size;
    }
  }
  H = (H + H.transpose()) * 0.5;

  std::vector<int> free_indices;
  free_indices.reserve(dim - 6);
  for (int k = 6; k < dim; ++k) {
    free_indices.push_back(k);
  }
  const int free_dim = static_cast<int>(free_indices.size());
  Eigen::MatrixXd H_free(free_dim, free_dim);
  for (int a = 0; a < free_dim; ++a) {
    for (int b = 0; b < free_dim; ++b) {
      H_free(a, b) = H(free_indices[static_cast<std::size_t>(a)],
                       free_indices[static_cast<std::size_t>(b)]);
    }
  }
  Eigen::SelfAdjointEigenSolver<Eigen::MatrixXd> solver(H_free);
  state_.pose_cov.setZero();
  state_.vel_cov.setZero();
  state_.bg_cov.setZero();
  state_.ba_cov.setZero();
  if (solver.info() == Eigen::Success) {
    Eigen::VectorXd values = solver.eigenvalues();
    const double largest = values.cwiseAbs().maxCoeff();
    const double floor = std::max(1e-12, largest * 1e-10);
    for (int k = 0; k < values.size(); ++k) {
      values(k) = 1.0 / std::max(values(k), floor);
    }
    const Eigen::MatrixXd cov_free = solver.eigenvectors() * values.asDiagonal() *
                                     solver.eigenvectors().transpose();
    Eigen::MatrixXd cov = Eigen::MatrixXd::Zero(dim, dim);
    for (int a = 0; a < free_dim; ++a) {
      for (int b = 0; b < free_dim; ++b) {
        cov(free_indices[static_cast<std::size_t>(a)], free_indices[static_cast<std::size_t>(b)]) =
            cov_free(a, b);
      }
    }
    const int last_offset = 15 * (n - 1);
    state_.pose_cov = cov.block<6, 6>(last_offset, last_offset);
    state_.vel_cov = cov.block<3, 3>(last_offset + 6, last_offset + 6);
    state_.bg_cov = cov.block<3, 3>(last_offset + 9, last_offset + 9);
    state_.ba_cov = cov.block<3, 3>(last_offset + 12, last_offset + 12);
    state_.state_cov = cov.block<15, 15>(last_offset, last_offset);
  }

  if (options_.debug_residuals) {
    if (!gnss_code_interp_edges.empty()) {
      EdgeGnssCodeInterp* probe = gnss_code_interp_edges.back().first;
      const int probe_frame = gnss_code_interp_edges.back().second;
      probe->computeError();
      Eigen::Matrix<double, 1, 6> Ji, Jj;
      probe->computeJacobians(&Ji, &Jj);
      const double bracket_dt =
          frames_[static_cast<std::size_t>(probe_frame)].stamp -
          frames_[static_cast<std::size_t>(probe_frame - 1)].stamp;
      const double newest_lag = frames_.back().stamp -
                                frames_[static_cast<std::size_t>(probe_frame)].stamp;
      const auto& p0 = static_cast<const ORB_SLAM3::VertexPose*>(probe->vertex(0))->estimate();
      const auto& p1 = static_cast<const ORB_SLAM3::VertexPose*>(probe->vertex(1))->estimate();
      const ORB_SLAM3::ImuCamPose interp = detail::interpolateBodyPose(p0, p1, probe->ratio());
      const Eigen::Vector3d antenna_body = interp.twb + interp.Rwb * options_.gnss_lever;
      const Eigen::Vector3d antenna_ecef =
          options_.T_ECEF_G.block<3, 3>(0, 0) * antenna_body +
          options_.T_ECEF_G.block<3, 1>(0, 3);
      std::fprintf(stderr,
                   "[GJ] frame %d ratio %.3f dt %.4f lag %.3f err %.3f chi2 %.3f info %.3g "
                   "Ji %.3g Jj %.3g |t0| %.2f |t1| %.2f |ti| %.2f ecef %.3f %.3f %.3f",
                   probe_frame, probe->ratio(), bracket_dt, newest_lag, probe->errorData()[0],
                   probe->chi2(), probe->information()(0, 0), Ji.norm(), Jj.norm(),
                   p0.twb.norm(), p1.twb.norm(), interp.twb.norm(), antenna_ecef.x(),
                   antenna_ecef.y(), antenna_ecef.z());
      std::fputc(10, stderr);
    }
    const auto edgeRms = [](const auto& edges) {
      double sum = 0.0;
      std::size_t values = 0;
      for (const auto& entry : edges) {
        entry.first->computeError();
        for (int k = 0; k < entry.first->dimension(); ++k) {
          const double e = entry.first->errorData()[k];
          sum += e * e;
          ++values;
        }
      }
      return values == 0 ? 0.0 : std::sqrt(sum / static_cast<double>(values));
    };
    const double imu_rms = edgeRms(inertials);
    const double plane_rms = edgeRms(joint_lidar_edges);
    const double code_rms = edgeRms(gnss_code_edges);
    const double phase_rms = edgeRms(gnss_phase_edges);
    const double position_rms = edgeRms(gnss_position_edges);
    const double code_i_rms = edgeRms(gnss_code_interp_edges);
    const double phase_i_rms = edgeRms(gnss_phase_interp_edges);
    double vb_sq = 0.0;
    int vb_n = 0;
    for (const auto& entry : velocity_bias_priors) {
      entry.first->computeError();
      for (int k = 0; k < 3; ++k) {
        const double e = entry.first->errorData()[k];
        vb_sq += e * e;
        ++vb_n;
      }
    }
    const double vb_rms = vb_n ? std::sqrt(vb_sq / vb_n) : 0.0;
    double min_eigen = 0.0;
    double max_eigen = 0.0;
    if (solver.info() == Eigen::Success) {
      const Eigen::VectorXd values = solver.eigenvalues();
      min_eigen = values.minCoeff();
      max_eigen = values.maxCoeff();
    }
    std::fprintf(stderr,
                 "[TRACE] n=%d inertial=%zu imu_rms=%.3g plane=%zu plane_rms=%.3g "
                 "code=%zu code_rms=%.3g phase=%zu phase_rms=%.3g pos=%zu pos_rms=%.3g "
                 "code_i=%zu code_i_rms=%.3g phase_i=%zu phase_i_rms=%.3g vb=%zu vb_rms=%.3g "
                 "Hmin=%.3g Hmax=%.3g cond=%.3g",
                 n, inertials.size(), imu_rms, joint_lidar_edges.size(), plane_rms,
                 gnss_code_edges.size(), code_rms, gnss_phase_edges.size(), phase_rms,
                 gnss_position_edges.size(), position_rms, gnss_code_interp_edges.size(),
                 code_i_rms, gnss_phase_interp_edges.size(), phase_i_rms,
                 velocity_bias_priors.size(), vb_rms, min_eigen, max_eigen,
                 std::fabs(min_eigen) > 1e-18 ? max_eigen / min_eigen : 0.0);
    if (solver.info() == Eigen::Success && solver.eigenvectors().cols() > 0) {
      const Eigen::VectorXd null_vector = solver.eigenvectors().col(0);
      std::vector<double> kind_energy(4, 0.0);
      std::vector<double> frame_energy(static_cast<std::size_t>(n), 0.0);
      for (int a = 0; a < free_dim; ++a) {
        const double w = null_vector(a) * null_vector(a);
        const int original = free_indices[static_cast<std::size_t>(a)];
        const int frame = original / 15;
        const int offset = original % 15;
        const int kind = offset < 6 ? 0 : (offset < 9 ? 1 : (offset < 12 ? 2 : 3));
        kind_energy[static_cast<std::size_t>(kind)] += w;
        if (frame >= 0 && frame < n) {
          frame_energy[static_cast<std::size_t>(frame)] += w;
        }
      }
      int top_frame = 0;
      for (int i = 1; i < n; ++i) {
        if (frame_energy[static_cast<std::size_t>(i)] >
            frame_energy[static_cast<std::size_t>(top_frame)]) {
          top_frame = i;
        }
      }
      const double total = kind_energy[0] + kind_energy[1] + kind_energy[2] + kind_energy[3];
      if (total > 0.0) {
        std::fprintf(stderr,
                     "[NULL] eval=%.3g pose=%.2f vel=%.2f bg=%.2f ba=%.2f top_frame=%d %.2f",
                     solver.eigenvalues().minCoeff(), kind_energy[0] / total,
                     kind_energy[1] / total, kind_energy[2] / total,
                     kind_energy[3] / total, top_frame,
                     frame_energy[static_cast<std::size_t>(top_frame)] / total);
      }
    }
    std::map<g2o::HyperGraph::Vertex*, int> vertex_offsets;
    for (int i = 0; i < n; ++i) {
      vertex_offsets[refs[static_cast<std::size_t>(i)].pose] = 15 * i;
      vertex_offsets[refs[static_cast<std::size_t>(i)].velocity] = 15 * i + 6;
      vertex_offsets[refs[static_cast<std::size_t>(i)].bg] = 15 * i + 9;
      vertex_offsets[refs[static_cast<std::size_t>(i)].ba] = 15 * i + 12;
    }
    const Eigen::VectorXd null_vector = solver.eigenvectors().col(0);
    const auto addNullQuadratic = [&](const Eigen::MatrixXd& J, const Eigen::MatrixXd& info,
                                      const std::vector<g2o::HyperGraph::Vertex*>& vertices,
                                      const std::vector<int>& widths, double robust,
                                      double* total) {
      Eigen::VectorXd Jv = Eigen::VectorXd::Zero(J.rows());
      int column = 0;
      for (std::size_t k = 0; k < vertices.size(); ++k) {
        auto it = vertex_offsets.find(vertices[k]);
        if (it != vertex_offsets.end() && it->second >= 6 &&
            it->second - 6 + widths[k] <= free_dim) {
          Jv += J.block(0, column, J.rows(), widths[k]) *
                null_vector.segment(it->second - 6, widths[k]);
        }
        column += widths[k];
      }
      *total += robust * Jv.dot(info * Jv);
    };
    double q_inertial = 0.0, q_lidar_rel = 0.0, q_lidar_plane = 0.0, q_joint = 0.0;
    double q_code = 0.0, q_phase = 0.0, q_position = 0.0, q_vb = 0.0;
    double h_inertial = 0.0, h_joint = 0.0, h_code = 0.0, h_phase = 0.0, h_position = 0.0;
    double h_rw = 0.0, h_vb = 0.0;
    double c_min = 1e300, c_max = 0.0, info_max = 0.0, dt_min = 1e300, dt_max = 0.0;
    const auto maxAbs = [](const Eigen::MatrixXd& matrix) {
      return matrix.size() == 0 ? 0.0 : matrix.cwiseAbs().maxCoeff();
    };
    for (const auto& entry : inertials) {
      auto* edge = entry.first;
      const Eigen::Matrix<double, 9, 24> J = edge->EstimateJacobian();
      const Eigen::MatrixXd info = edge->information().cast<double>();
      h_inertial = std::max(h_inertial, maxAbs(J.transpose() * info * J));
      info_max = std::max(info_max, maxAbs(info));
      if (edge->mpInt != nullptr) {
        const Eigen::Matrix<double, 9, 9> covariance =
            edge->mpInt->C.block<9, 9>(0, 0).cast<double>();
        Eigen::SelfAdjointEigenSolver<Eigen::Matrix<double, 9, 9>> eigen(covariance);
        if (eigen.info() == Eigen::Success) {
          c_min = std::min(c_min, eigen.eigenvalues().minCoeff());
          c_max = std::max(c_max, eigen.eigenvalues().maxCoeff());
        }
        dt_min = std::min(dt_min, static_cast<double>(edge->mpInt->dT));
        dt_max = std::max(dt_max, static_cast<double>(edge->mpInt->dT));
      }
      addNullQuadratic(J, edge->information().cast<double>(),
                       {edge->vertex(0), edge->vertex(1), edge->vertex(2), edge->vertex(3),
                        edge->vertex(4), edge->vertex(5)},
                       {6, 3, 3, 3, 6, 3}, robustWeight(edge), &q_inertial);
    }
    for (const auto& entry : lidar_edges) {
      auto* edge = entry.first;
      Eigen::Matrix<double, 6, 6> Ji, Jj;
      edge->computeJacobians(&Ji, &Jj);
      Eigen::Matrix<double, 6, 12> J;
      J.block<6, 6>(0, 0) = Ji;
      J.block<6, 6>(0, 6) = Jj;
      addNullQuadratic(J, edge->information().cast<double>(), {edge->vertex(0), edge->vertex(1)},
                       {6, 6}, robustWeight(edge), &q_lidar_rel);
    }
    for (const auto& entry : lidar_plane_edges) {
      auto* edge = entry.first;
      Eigen::Matrix<double, 1, 6> J;
      edge->computeJacobian(&J);
      addNullQuadratic(J, edge->information().cast<double>(), {edge->vertex(0)}, {6},
                       robustWeight(edge), &q_lidar_plane);
    }
    for (const auto& entry : joint_lidar_edges) {
      auto* edge = entry.first;
      Eigen::Matrix<double, 1, 6> J;
      edge->computeJacobian(&J);
      const Eigen::MatrixXd info = edge->information().cast<double>();
      h_joint = std::max(h_joint, maxAbs(J.transpose() * info * J));
      addNullQuadratic(J, info, {edge->vertex(0)}, {6}, robustWeight(edge), &q_joint);
    }
    for (const auto& entry : gnss_code_edges) {
      auto* edge = entry.first;
      Eigen::Matrix<double, 1, 6> J;
      edge->computeJacobian(&J);
      const Eigen::MatrixXd info = edge->information().cast<double>();
      h_code = std::max(h_code, maxAbs(J.transpose() * info * J));
      addNullQuadratic(J, info, {edge->vertex(0)}, {6}, robustWeight(edge), &q_code);
    }
    for (const auto& entry : gnss_phase_edges) {
      auto* edge = entry.first;
      Eigen::Matrix<double, 1, 6> J;
      edge->computePoseJacobian(&J);
      const Eigen::MatrixXd info = edge->information().cast<double>();
      h_phase = std::max(h_phase, maxAbs(J.transpose() * info * J));
      addNullQuadratic(J, info, {edge->vertex(0)}, {6}, robustWeight(edge), &q_phase);
    }
    for (const auto& entry : gnss_position_edges) {
      auto* edge = entry.first;
      Eigen::Matrix<double, 3, 6> J;
      edge->computeJacobian(&J);
      const Eigen::MatrixXd info = edge->information().cast<double>();
      h_position = std::max(h_position, maxAbs(J.transpose() * info * J));
      addNullQuadratic(J, info, {edge->vertex(0)}, {6}, robustWeight(edge), &q_position);
    }
    for (const auto& entry : velocity_bias_priors) {
      auto* edge = entry.first;
      Eigen::Matrix<double, 6, 6> J = Eigen::Matrix<double, 6, 6>::Identity();
      const Eigen::MatrixXd info = edge->information().cast<double>();
      h_vb = std::max(h_vb, maxAbs(J.transpose() * info * J));
      addNullQuadratic(J, info, {edge->vertex(0), edge->vertex(1)}, {3, 3}, 1.0, &q_vb);
    }
    for (const auto& entry : gyro_rws) {
      h_rw = std::max(h_rw, maxAbs(entry.first->information().cast<double>()));
    }
    for (const auto& entry : acc_rws) {
      h_rw = std::max(h_rw, maxAbs(entry.first->information().cast<double>()));
    }
    const double q_total = q_inertial + q_lidar_rel + q_lidar_plane + q_joint + q_code +
                           q_phase + q_position + q_vb;
    if (q_total > 0.0) {
      std::fprintf(stderr,
                   "[HNULL] inertial=%.2f lidar_rel=%.2f lidar_plane=%.2f joint=%.2f "
                   "code=%.2f phase=%.2f position=%.2f vb=%.2f(vb_edges=%zu)",
                   q_inertial / q_total, q_lidar_rel / q_total, q_lidar_plane / q_total,
                   q_joint / q_total, q_code / q_total, q_phase / q_total,
                   q_position / q_total, q_vb / q_total, velocity_bias_priors.size());
    }
    std::fprintf(stderr,
                 "[HMAX] inertial=%.3g joint=%.3g code=%.3g phase=%.3g position=%.3g "
                 "rw=%.3g vb=%.3g",
                 h_inertial, h_joint, h_code, h_phase, h_position, h_rw, h_vb);
    std::fprintf(stderr, "[HINFO] Cmin=%.3g Cmax=%.3g infomax=%.3g dt=[%.4g,%.4g]", c_min, c_max,
                 info_max, dt_min, dt_max);
    std::fputc(10, stderr);
  }
  }

  if (!transition) {
    return;
  }
  if (warmup) {
    // Warm-up: drop excess frames without building a prior; the full-window solve above already ran.
    const int excess = std::max(1, n - window);
    for (int k = 0; k < excess && !frames_.empty(); ++k) {
      frames_.pop_front();
    }
    return;
  }


  // Window is full: Schur-complement the oldest frame out and carry its information to the next solve.
  // Phase factors are marginalized through pose-only shadow edges with the ambiguity baked in.
  std::vector<std::unique_ptr<EdgeGnssPhaseFixed>> marginal_phase_edges;
  std::vector<std::pair<EdgeGnssPhaseFixed*, int>> marginal_phase_edge_entries;
  std::vector<std::unique_ptr<EdgeGnssPhaseInterpFixed>> marginal_phase_interp_edges;
  std::vector<std::pair<EdgeGnssPhaseInterpFixed*, int>> marginal_phase_interp_edge_entries;
  for (const auto& entry : gnss_phase_edges) {
    EdgeGnssPhase* edge = entry.first;
    const auto* sat = static_cast<const VertexAmbiguity*>(edge->vertex(1));
    const auto* ref = static_cast<const VertexAmbiguity*>(edge->vertex(2));
    if (sat == nullptr || ref == nullptr) continue;
    const bool both_fixed = sat->fixed() && ref->fixed();
    const double dd_ambiguity = sat->estimate() - ref->estimate();
    if (!std::isfinite(dd_ambiguity)) continue;
    double extra_var = 0.0;
    if (!sat->fixed()) {
      const auto it = phase_prior_sigma.find(sat);
      const double sig = it != phase_prior_sigma.end() ? it->second : options_.gnss_ambiguity_prior_sigma;
      extra_var += std::max(0.0, sig * sig);
    }
    if (!ref->fixed()) {
      const auto it = phase_prior_sigma.find(ref);
      const double sig = it != phase_prior_sigma.end() ? it->second : options_.gnss_ambiguity_prior_sigma;
      extra_var += std::max(0.0, sig * sig);
    }
    const double phase_sigma = std::max(1e-4, edge->sigma());
    const double phase_var = phase_sigma * phase_sigma;
    const double info_scale = extra_var > 0.0 ? phase_var / (phase_var + extra_var) : 1.0;
    if (!both_fixed && !(info_scale > 1e-6)) continue;
    std::unique_ptr<EdgeGnssPhaseFixed> shadow(new EdgeGnssPhaseFixed(
        edge->measurement(), edge->T_ECEF_G(), edge->lever(), dd_ambiguity));
    shadow->setVertex(0, refs[static_cast<std::size_t>(entry.second)].pose);
    shadow->setInformation(edge->information() * info_scale);
    auto* robust = new g2o::RobustKernelHuber();
    robust->setDelta(3.0);
    shadow->setRobustKernel(robust);
    marginal_phase_edge_entries.emplace_back(shadow.get(), entry.second);
    marginal_phase_edges.push_back(std::move(shadow));
  }
  for (const auto& entry : gnss_phase_interp_edges) {
    EdgeGnssPhaseInterp* edge = entry.first;
    const auto* sat = static_cast<const VertexAmbiguity*>(edge->vertex(2));
    const auto* ref = static_cast<const VertexAmbiguity*>(edge->vertex(3));
    if (sat == nullptr || ref == nullptr) continue;
    const double dd_ambiguity = sat->estimate() - ref->estimate();
    if (!std::isfinite(dd_ambiguity)) continue;
    double extra_var = 0.0;
    if (!sat->fixed()) {
      const auto it = phase_prior_sigma.find(sat);
      const double sig = it != phase_prior_sigma.end() ? it->second : options_.gnss_ambiguity_prior_sigma;
      extra_var += std::max(0.0, sig * sig);
    }
    if (!ref->fixed()) {
      const auto it = phase_prior_sigma.find(ref);
      const double sig = it != phase_prior_sigma.end() ? it->second : options_.gnss_ambiguity_prior_sigma;
      extra_var += std::max(0.0, sig * sig);
    }
    const double phase_sigma = std::max(1e-4, edge->sigma());
    const double phase_var = phase_sigma * phase_sigma;
    const double info_scale = extra_var > 0.0 ? phase_var / (phase_var + extra_var) : 1.0;
    if (!(info_scale > 1e-6)) continue;
    std::unique_ptr<EdgeGnssPhaseInterpFixed> shadow(new EdgeGnssPhaseInterpFixed(
        edge->measurement(), edge->T_ECEF_G(), edge->lever(), edge->ratio(), dd_ambiguity));
    shadow->setVertex(0, refs[static_cast<std::size_t>(entry.second - 1)].pose);
    shadow->setVertex(1, refs[static_cast<std::size_t>(entry.second)].pose);
    shadow->setInformation(edge->information() * info_scale);
    auto* robust = new g2o::RobustKernelHuber();
    robust->setDelta(3.0);
    shadow->setRobustKernel(robust);
    marginal_phase_interp_edge_entries.emplace_back(shadow.get(), entry.second);
    marginal_phase_interp_edges.push_back(std::move(shadow));
  }

  ORB_SLAM3::MarginalizationInfo marg;
  marg.setEdgeBlockProvider([](const g2o::OptimizableGraph::Edge* edge, Eigen::MatrixXd* block,
                               std::vector<Eigen::MatrixXd>* jacobians, Eigen::VectorXd* error) {
    auto* mutable_edge = const_cast<g2o::OptimizableGraph::Edge*>(edge);
    if (auto* body_plane = dynamic_cast<EdgeBodyPlane*>(mutable_edge)) {
      body_plane->computeError();
      *error = Eigen::Map<const Eigen::VectorXd>(body_plane->errorData(), 1);
      const Eigen::MatrixXd omega =
          Eigen::Map<const Eigen::MatrixXd>(body_plane->informationData(), 1, 1);
      Eigen::Matrix<double, 1, 6> J;
      body_plane->computeJacobian(&J);
      jacobians->resize(1);
      (*jacobians)[0] = J;
      *block = J.transpose() * omega * J;
      return true;
    }
    if (auto* plane = dynamic_cast<EdgeLidarPlane*>(mutable_edge)) {
      plane->computeError();
      *error = Eigen::Map<const Eigen::VectorXd>(plane->errorData(), 1);
      const Eigen::MatrixXd omega =
          Eigen::Map<const Eigen::MatrixXd>(plane->informationData(), 1, 1);
      Eigen::Matrix<double, 1, 6> J;
      plane->computeJacobian(&J);
      jacobians->resize(1);
      (*jacobians)[0] = J;
      *block = J.transpose() * omega * J;
      return true;
    }
    if (auto* lidar = dynamic_cast<EdgeLidarRelative*>(mutable_edge)) {
      lidar->computeError();
      *error = Eigen::Map<const Eigen::VectorXd>(lidar->errorData(), 6);
      const Eigen::MatrixXd omega =
          Eigen::Map<const Eigen::MatrixXd>(lidar->informationData(), 6, 6);
      Eigen::Matrix<double, 6, 6> Ji, Jj;
      lidar->computeJacobians(&Ji, &Jj);
      jacobians->resize(2);
      (*jacobians)[0] = Ji;
      (*jacobians)[1] = Jj;
      Eigen::MatrixXd J(6, 12);
      J.block<6, 6>(0, 0) = Ji;
      J.block<6, 6>(0, 6) = Jj;
      *block = J.transpose() * omega * J;
      return true;
    }
    if (auto* gnss_code = dynamic_cast<EdgeGnssCode*>(mutable_edge)) {
      gnss_code->computeError();
      *error = Eigen::Map<const Eigen::VectorXd>(gnss_code->errorData(), 1);
      const Eigen::MatrixXd omega =
          Eigen::Map<const Eigen::MatrixXd>(gnss_code->informationData(), 1, 1);
      Eigen::Matrix<double, 1, 6> J;
      gnss_code->computeJacobian(&J);
      jacobians->resize(1);
      (*jacobians)[0] = J;
      *block = J.transpose() * omega * J;
      return true;
    }
    if (auto* gnss_code_interp = dynamic_cast<EdgeGnssCodeInterp*>(mutable_edge)) {
      gnss_code_interp->computeError();
      *error = Eigen::Map<const Eigen::VectorXd>(gnss_code_interp->errorData(), 1);
      const Eigen::MatrixXd omega =
          Eigen::Map<const Eigen::MatrixXd>(gnss_code_interp->informationData(), 1, 1);
      Eigen::Matrix<double, 1, 6> Ji, Jj;
      gnss_code_interp->computeJacobians(&Ji, &Jj);
      jacobians->resize(2);
      (*jacobians)[0] = Ji;
      (*jacobians)[1] = Jj;
      Eigen::MatrixXd J(1, 12);
      J.block<1, 6>(0, 0) = Ji;
      J.block<1, 6>(0, 6) = Jj;
      *block = J.transpose() * omega * J;
      return true;
    }
    if (auto* gnss_phase_fixed = dynamic_cast<EdgeGnssPhaseFixed*>(mutable_edge)) {
      gnss_phase_fixed->computeError();
      *error = Eigen::Map<const Eigen::VectorXd>(gnss_phase_fixed->errorData(), 1);
      const Eigen::MatrixXd omega =
          Eigen::Map<const Eigen::MatrixXd>(gnss_phase_fixed->informationData(), 1, 1);
      Eigen::Matrix<double, 1, 6> J;
      gnss_phase_fixed->computeJacobian(&J);
      jacobians->resize(1);
      (*jacobians)[0] = J;
      *block = J.transpose() * omega * J;
      return true;
    }
    if (auto* gnss_phase_interp_fixed = dynamic_cast<EdgeGnssPhaseInterpFixed*>(mutable_edge)) {
      gnss_phase_interp_fixed->computeError();
      *error = Eigen::Map<const Eigen::VectorXd>(gnss_phase_interp_fixed->errorData(), 1);
      const Eigen::MatrixXd omega =
          Eigen::Map<const Eigen::MatrixXd>(gnss_phase_interp_fixed->informationData(), 1, 1);
      Eigen::Matrix<double, 1, 6> Ji, Jj;
      gnss_phase_interp_fixed->computeJacobians(&Ji, &Jj);
      jacobians->resize(2);
      (*jacobians)[0] = Ji;
      (*jacobians)[1] = Jj;
      Eigen::MatrixXd J(1, 12);
      J.block<1, 6>(0, 0) = Ji;
      J.block<1, 6>(0, 6) = Jj;
      *block = J.transpose() * omega * J;
      return true;
    }
    if (auto* gnss_phase = dynamic_cast<EdgeGnssPhase*>(mutable_edge)) {
      gnss_phase->computeError();
      *error = Eigen::Map<const Eigen::VectorXd>(gnss_phase->errorData(), 1);
      const Eigen::MatrixXd omega =
          Eigen::Map<const Eigen::MatrixXd>(gnss_phase->informationData(), 1, 1);
      Eigen::Matrix<double, 1, 6> J;
      gnss_phase->computeJacobian(&J);
      jacobians->resize(1);
      (*jacobians)[0] = J;
      *block = J.transpose() * omega * J;
      return true;
    }
    if (auto* vb = dynamic_cast<EdgePriorVelocityBias*>(mutable_edge)) {
      vb->computeError();
      *error = Eigen::Map<const Eigen::VectorXd>(vb->errorData(), 6);
      const Eigen::MatrixXd omega =
          Eigen::Map<const Eigen::MatrixXd>(vb->informationData(), 6, 6);
      Eigen::MatrixXd Jv = Eigen::MatrixXd::Zero(6, 3);
      Eigen::MatrixXd Ja = Eigen::MatrixXd::Zero(6, 3);
      Jv.topRows<3>() = Eigen::Matrix3d::Identity();
      Ja.bottomRows<3>() = Eigen::Matrix3d::Identity();
      jacobians->resize(2);
      (*jacobians)[0] = Jv;
      (*jacobians)[1] = Ja;
      *block = Jv.transpose() * omega * Jv;
      return true;
    }
    if (auto* v2 = dynamic_cast<EdgePointLineInterp2*>(mutable_edge)) {
      v2->computeError();
      *error = Eigen::Map<const Eigen::VectorXd>(v2->errorData(), 2);
      const Eigen::MatrixXd omega =
          Eigen::Map<const Eigen::MatrixXd>(v2->informationData(), 2, 2);
      Eigen::Matrix<double, 2, 6> Ji, Jj;
      v2->computeJacobians(&Ji, &Jj);
      jacobians->resize(2);
      (*jacobians)[0] = Ji;
      (*jacobians)[1] = Jj;
      Eigen::MatrixXd J(2, 12);
      J.block<2, 6>(0, 0) = Ji;
      J.block<2, 6>(0, 6) = Jj;
      *block = J.transpose() * omega * J;
      return true;
    }
    if (auto* v3 = dynamic_cast<EdgePointLineInterp3*>(mutable_edge)) {
      v3->computeError();
      *error = Eigen::Map<const Eigen::VectorXd>(v3->errorData(), 2);
      const Eigen::MatrixXd omega =
          Eigen::Map<const Eigen::MatrixXd>(v3->informationData(), 2, 2);
      Eigen::Matrix<double, 2, 6> J0, J1, J2;
      v3->computeJacobians(&J0, &J1, &J2);
      jacobians->resize(3);
      (*jacobians)[0] = J0;
      (*jacobians)[1] = J1;
      (*jacobians)[2] = J2;
      Eigen::MatrixXd J(2, 18);
      J.block<2, 6>(0, 0) = J0;
      J.block<2, 6>(0, 6) = J1;
      J.block<2, 6>(0, 12) = J2;
      *block = J.transpose() * omega * J;
      return true;
    }
    auto* visual = dynamic_cast<EdgePointLine*>(mutable_edge);
    if (visual == nullptr) {
      return false;
    }
    visual->computeError();
    *error = Eigen::Map<const Eigen::VectorXd>(visual->errorData(), 2);
    const Eigen::MatrixXd omega = Eigen::Map<const Eigen::MatrixXd>(visual->informationData(), 2, 2);
    Eigen::Matrix<double, 2, 6> Ji, Jj;
    visual->computeJacobians(&Ji, &Jj);
    jacobians->resize(2);
    (*jacobians)[0] = Ji;
    (*jacobians)[1] = Jj;
    Eigen::MatrixXd J(2, 12);
    J.block<2, 6>(0, 0) = Ji;
    J.block<2, 6>(0, 6) = Jj;
    *block = J.transpose() * omega * J;
    return true;
  });

  // Partial marginalization touches only the dropped frame and its neighbour; remaining intervals
  // stay in the graph.
  const int drop_count =
      (full_slide && options_.allow_large_marginalize_window)
          ? std::max(1, n - std::max(2, options_.window))
          : ((options_.high_rate_block_schur && options_.allow_large_marginalize_window)
                 ? std::max(1, n - std::max(2, options_.window))
                 : 1);
  const bool block_group = options_.high_rate_block_schur && !full_slide &&
                           options_.allow_large_marginalize_window;
  std::vector<ORB_SLAM3::MarginalizationState> window_states;
  const int window_state_frames =
      full_slide ? n : (block_group ? std::min(drop_count + 1, n) : std::min(2, n));
  window_states.reserve(static_cast<std::size_t>(4 * window_state_frames));
  for (int i = 0; i < window_state_frames; ++i) {
    for (WindowStateKind kind :
         {WindowStateKind::Pose, WindowStateKind::Velocity, WindowStateKind::GyroBias,
          WindowStateKind::AccBias}) {
      window_states.push_back(
          {WindowState(frames_[static_cast<std::size_t>(i)].serial, kind), vertexFor(i, kind)});
    }
  }

  bool prior_fed = true;
  if (use_prior) {
    prior_fed = marg.addPriorFactor(prior_, window_states, true);
  }
  // Drop the frames that leave the window.
  for (int d = 0; d < drop_count; ++d) {
    for (WindowStateKind kind :
         {WindowStateKind::Pose, WindowStateKind::Velocity, WindowStateKind::GyroBias,
          WindowStateKind::AccBias}) {
      marg.addDropState(WindowState(frames_[static_cast<std::size_t>(d)].serial, kind));
    }
  }

  for (const auto& entry : inertials) {
    if (full_slide || entry.second == 1 ||
        (block_group && entry.second <= drop_count)) marg.addEdge(entry.first, {});
  }
  for (const auto& entry : gyro_rws) {
    if (full_slide || entry.second == 1 ||
        (block_group && entry.second <= drop_count)) marg.addEdge(entry.first, {});
  }
  for (const auto& entry : acc_rws) {
    if (full_slide || entry.second == 1 ||
        (block_group && entry.second <= drop_count)) marg.addEdge(entry.first, {});
  }
  for (const auto& entry : visual_edges) {
    if (full_slide || entry.second == 1 ||
        (block_group && entry.second <= drop_count)) marg.addEdge(entry.first, {});
  }
  for (const auto& entry : visual_interp2_edges) {
    if (full_slide || entry.second == 1 ||
        (block_group && entry.second <= drop_count)) marg.addEdge(entry.first, {});
  }
  for (const auto& entry : visual_interp3_edges) {
    if (full_slide || (block_group && entry.second <= drop_count)) marg.addEdge(entry.first, {});
  }
  for (const auto& entry : lidar_edges) {
    if (full_slide || entry.second == 1 ||
        (block_group && entry.second <= drop_count)) marg.addEdge(entry.first, {});
  }
  for (const auto& entry : lidar_plane_edges) {
    if (full_slide || entry.second == 1 ||
        (block_group && entry.second <= drop_count)) marg.addEdge(entry.first, {});
  }
  for (const auto& entry : gnss_code_edges) {
    if (full_slide || entry.second == 1 ||
        (block_group && entry.second <= drop_count)) marg.addEdge(entry.first, {});
  }
  for (const auto& entry : gnss_code_interp_edges) {
    if (full_slide || entry.second == 1 ||
        (block_group && entry.second <= drop_count)) marg.addEdge(entry.first, {});
  }
  for (const auto& entry : gnss_position_edges) {
    if (full_slide || entry.second == 1 ||
        (block_group && entry.second <= drop_count)) marg.addEdge(entry.first, {});
  }
  for (const auto& entry : gnss_yaw_edges) {
    if (full_slide || entry.second == 1 ||
        (block_group && entry.second <= drop_count)) marg.addEdge(entry.first, {});
  }
  // Fixed-ambiguity phase edges enter via the shadow factors above.
  for (const auto& entry : marginal_phase_edge_entries) {
    if (full_slide || entry.second == 1 ||
        (block_group && entry.second <= drop_count)) marg.addEdge(entry.first, {});
  }
  for (const auto& entry : marginal_phase_interp_edge_entries) {
    if (full_slide || entry.second == 1 ||
        (block_group && entry.second <= drop_count)) marg.addEdge(entry.first, {});
  }
  // Float-ambiguity phase edges stay out of the prior.
  (void)gnss_phase_edges;
  if (prior_bg != nullptr && prior_ba != nullptr) {
    marg.addEdge(prior_bg, {});
    marg.addEdge(prior_ba, {});
  }
  // Only fold in bias priors anchored within the dropped group.
  for (const auto& entry : frame_bg_priors) {
    if (entry.second <= drop_count) marg.addEdge(entry.first, {});
  }
  for (const auto& entry : frame_ba_priors) {
    if (entry.second <= drop_count) marg.addEdge(entry.first, {});
  }
  for (const auto& entry : vo_priors) {
    if (full_slide || entry.second == 0 ||
        (block_group && entry.second <= drop_count)) marg.addEdge(entry.first, {});
  }
  for (const auto& entry : velocity_priors) {
    if (full_slide || entry.second == 0 ||
        (block_group && entry.second <= drop_count)) marg.addEdge(entry.first, {});
  }
  for (const auto& entry : velocity_bias_priors) {
    if (full_slide || entry.second == 1 ||
        (block_group && entry.second <= drop_count)) marg.addEdge(entry.first, {});
  }
  for (const auto& entry : slide_velocity_priors) marg.addEdge(entry.first, {});
  for (const auto& entry : slide_bg_priors) marg.addEdge(entry.first, {});
  for (const auto& entry : slide_ba_priors) marg.addEdge(entry.first, {});

  // First-estimate Jacobians: full slide linearizes retained factors at the states' first estimates,
  // matching the prior's reference.
  if (full_slide) {
    for (int i = 0; i < n; ++i) {
      refs[static_cast<std::size_t>(i)].pose->setEstimate(frames_[static_cast<std::size_t>(i)].first_pose);
      refs[static_cast<std::size_t>(i)].velocity->setEstimate(frames_[static_cast<std::size_t>(i)].first_v);
      refs[static_cast<std::size_t>(i)].bg->setEstimate(frames_[static_cast<std::size_t>(i)].first_bg);
      refs[static_cast<std::size_t>(i)].ba->setEstimate(frames_[static_cast<std::size_t>(i)].first_ba);
    }
  }
  ORB_SLAM3::MarginalizationPrior next_prior;
  const bool pre_ok = marg.preMarginalize(window_states);
  const bool marg_ok = pre_ok && marg.marginalize(next_prior);
  if (full_slide) {
    for (int i = 0; i < n; ++i) {
      refs[static_cast<std::size_t>(i)].pose->setEstimate(frames_[static_cast<std::size_t>(i)].pose);
      refs[static_cast<std::size_t>(i)].velocity->setEstimate(frames_[static_cast<std::size_t>(i)].v);
      refs[static_cast<std::size_t>(i)].bg->setEstimate(frames_[static_cast<std::size_t>(i)].bg);
      refs[static_cast<std::size_t>(i)].ba->setEstimate(frames_[static_cast<std::size_t>(i)].ba);
    }
  }
  if (prior_fed && pre_ok && marg_ok && next_prior.usable() &&
      next_prior.dimension() <= ORB_SLAM3::kMaxPriorDim) {
    prior_ = next_prior;
    has_prior_ = true;
    marginalized_frames_ += drop_count;
    if (options_.prior_max_information > 0.0 && prior_.info.rows() > 0) {
      Eigen::SelfAdjointEigenSolver<Eigen::MatrixXd> cap_solver(prior_.info);
      if (cap_solver.info() == Eigen::Success) {
        const Eigen::VectorXd values = cap_solver.eigenvalues();
        Eigen::VectorXd capped = values;
        for (int k = 0; k < capped.size(); ++k) {
          capped(k) = std::min(capped(k), options_.prior_max_information);
        }
        prior_.info = cap_solver.eigenvectors() * capped.asDiagonal() *
                      cap_solver.eigenvectors().transpose();
        prior_.info = (prior_.info + prior_.info.transpose()) * 0.5;
        // Recompute the shift for the capped information.
        const Eigen::VectorXd residual = prior_.residual;
        Eigen::VectorXd inverse = Eigen::VectorXd::Zero(values.size());
        for (int k = 0; k < values.size(); ++k) {
          if (capped(k) > 1e-12) inverse(k) = 1.0 / capped(k);
        }
        const Eigen::MatrixXd info_pinv = cap_solver.eigenvectors() * inverse.asDiagonal() *
                                          cap_solver.eigenvectors().transpose();
        prior_.shift = info_pinv * residual;
      }
    }
    // Carry the boundary frame's velocity/biases into the next solve as a weak prior to keep the
    // velocity gauge.
    if (options_.carry_slide_velocity_bias_prior && drop_count < static_cast<int>(frames_.size())) {
      const Frame& boundary = frames_[static_cast<std::size_t>(drop_count)];
      slide_v_ = boundary.v;
      slide_bg_ = boundary.bg;
      slide_ba_ = boundary.ba;
      slide_prior_valid_ = true;
    }
    if (options_.debug_residuals && prior_.info.rows() >= 15) {
      const Eigen::Vector3d vel_info = prior_.info.block<3, 3>(6, 6).diagonal();
      std::fprintf(stderr, "[PRIOR] dim %d max %.3g min %.3g vel %.3g %.3g %.3g mineig %.3g",
                   prior_.dimension(), prior_.info.diagonal().maxCoeff(),
                   prior_.info.diagonal().minCoeff(), vel_info.x(), vel_info.y(), vel_info.z(),
                   marg.minEigenvalue());
      std::fputc(10, stderr);
    }
    prior_min_eigenvalue_ = marg.minEigenvalue();
  } else {
    // Fallback when marginalization fails: drop the prior and rebuild the full window next solve.
    has_prior_ = false;
    prior_ = ORB_SLAM3::MarginalizationPrior();
    std::fprintf(stderr, "VIO: marginalization failed, the next window has no prior\n");
  }
  // Keep recent leaving scans as keyframes for the rebuildable local map.
  if (options_.lidar && options_.joint_lidar_rebuild) {
    const double kf_distance = std::max(0.05, options_.joint_lidar_keyframe_distance);
    const double kf_angle =
        std::max(1e-3, options_.joint_lidar_keyframe_degrees * 3.14159265358979323846 / 180.0);
    const std::size_t max_keyframes =
        static_cast<std::size_t>(std::max(1, options_.joint_lidar_rebuild_keyframes));
    for (int d = 0; d < drop_count && d < static_cast<int>(frames_.size()); ++d) {
      const Frame& frame = frames_[static_cast<std::size_t>(d)];
      if (frame.lidar_scan_body.empty()) {
        continue;
      }
      Eigen::Matrix4d T_wb = Eigen::Matrix4d::Identity();
      T_wb.block<3, 3>(0, 0) = frame.pose.Rwb;
      T_wb.block<3, 1>(0, 3) = frame.pose.twb;
      if (has_rebuild_lidar_keyframe_) {
        const double distance =
            (T_wb.block<3, 1>(0, 3) - last_rebuild_lidar_keyframe_.block<3, 1>(0, 3)).norm();
        const double angle = ORB_SLAM3::LogSO3(
                                 last_rebuild_lidar_keyframe_.block<3, 3>(0, 0).transpose() *
                                 T_wb.block<3, 3>(0, 0))
                                 .norm();
        if (distance < kf_distance && angle < kf_angle) {
          continue;
        }
      }
      LidarKeyframe keyframe;
      keyframe.T_wb = T_wb;
      keyframe.points_body = frame.lidar_scan_body;
      keyframe.intensity = frame.lidar_scan_intensity;
      rebuild_lidar_keyframes_.push_back(std::move(keyframe));
      while (rebuild_lidar_keyframes_.size() > max_keyframes) {
        rebuild_lidar_keyframes_.pop_front();
      }
      last_rebuild_lidar_keyframe_ = T_wb;
      has_rebuild_lidar_keyframe_ = true;
    }
  }
  // Insert leaving scans into the persistent map at their solved poses, keyframed by distance and
  // angle.
  if (options_.lidar && options_.joint_lidar_persistent) {
    const double voxel = std::max(0.10, options_.joint_lidar_voxel);
    const double kf_distance = std::max(0.05, options_.joint_lidar_keyframe_distance);
    const double kf_angle = std::max(1e-3, options_.joint_lidar_keyframe_degrees * 3.14159265358979323846 / 180.0);
    const std::size_t cap = static_cast<std::size_t>(std::max(1000, options_.joint_lidar_map_cap));
    for (int d = 0; d < drop_count && d < static_cast<int>(frames_.size()); ++d) {
      const Frame& frame = frames_[static_cast<std::size_t>(d)];
      if (frame.lidar_scan_body.empty()) {
        continue;
      }
      Eigen::Matrix4d T_wb = Eigen::Matrix4d::Identity();
      T_wb.block<3, 3>(0, 0) = frame.pose.Rwb;
      T_wb.block<3, 1>(0, 3) = frame.pose.twb;
      if (has_persistent_keyframe_) {
        const double distance =
            (T_wb.block<3, 1>(0, 3) - last_persistent_keyframe_.block<3, 1>(0, 3)).norm();
        const double angle = ORB_SLAM3::LogSO3(
                                 last_persistent_keyframe_.block<3, 3>(0, 0).transpose() *
                                 T_wb.block<3, 3>(0, 0))
                                 .norm();
        if (distance < kf_distance && angle < kf_angle) {
          continue;
        }
      }
      // Keep the map local by pruning voxels beyond the map radius when nearing the point cap.
      if (persistent_lidar_points_ > cap * 4 / 5 && options_.joint_lidar_map_radius > 0.0) {
        const Eigen::Vector3d current = T_wb.block<3, 1>(0, 3);
        const double radius = options_.joint_lidar_map_radius;
        for (auto it = persistent_lidar_map_.begin(); it != persistent_lidar_map_.end();) {
          const Eigen::Vector3d centre((static_cast<double>(it->first[0]) + 0.5) * voxel,
                                       (static_cast<double>(it->first[1]) + 0.5) * voxel,
                                       (static_cast<double>(it->first[2]) + 0.5) * voxel);
          if ((centre - current).squaredNorm() > radius * radius) {
            persistent_lidar_points_ -= std::min(persistent_lidar_points_, it->second.size());
            it = persistent_lidar_map_.erase(it);
          } else {
            ++it;
          }
        }
      }
      // Insert the whole scan so the map stays dense.
      for (std::size_t k = 0; k < frame.lidar_scan_body.size(); ++k) {
        if (persistent_lidar_points_ >= cap) {
          break;
        }
        const Eigen::Vector3d& body = frame.lidar_scan_body[k];
        const Eigen::Vector3d world = frame.pose.Rwb * body + frame.pose.twb;
        const std::array<int, 3> key = {static_cast<int>(std::floor(world.x() / voxel)),
                                        static_cast<int>(std::floor(world.y() / voxel)),
                                        static_cast<int>(std::floor(world.z() / voxel))};
        auto& bucket = persistent_lidar_map_[key];
        if (bucket.size() >= 20) {
          continue;
        }
        const float intensity =
            k < frame.lidar_scan_intensity.size() ? frame.lidar_scan_intensity[k] : 0.0f;
        bucket.emplace_back(world.x(), world.y(), world.z(), static_cast<double>(intensity));
        ++persistent_lidar_points_;
      }
      last_persistent_keyframe_ = T_wb;
      has_persistent_keyframe_ = true;
    }
  }
  // Clear the boundary frame's interpolated GNSS epochs; they are already inside the new prior.
  if (drop_count < static_cast<int>(frames_.size())) {
    frames_[static_cast<std::size_t>(drop_count)].gnss_interp.clear();
  }
  frames_.erase(frames_.begin(), frames_.begin() + drop_count);
}

}  // namespace gio
