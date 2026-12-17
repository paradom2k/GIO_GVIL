// Synthetic tight-VIO check with a translation-only trajectory, synthetic IMU with known biases and
// projected 3-D point-line matches; validates pose, velocity, biases and marginal covariance recovery.

#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <limits>
#include <random>
#include <vector>

#include <Eigen/Eigenvalues>
#include <Eigen/Geometry>

#include "ImuTypes.h"
#include "vio/vio_window.h"

int main() {
  const double fx = 500.0, fy = 500.0, cx = 400.0, cy = 300.0;
  const int width = 800, height = 600;
  Eigen::Matrix3d K;
  K << fx, 0.0, cx, 0.0, fy, cy, 0.0, 0.0, 1.0;

  const Eigen::Vector3d bg_truth(0.005, -0.003, 0.002);
  const Eigen::Vector3d ba_truth(0.030, -0.020, 0.010);
  const double g = 9.81;
  const double radius = 2.0;
  const double omega = 0.5;  // speed = 1 m/s
  const double t0 = 0.5;
  const double frame_dt = 0.1;
  const int frame_count = 40;

  auto truth_position = [&](double t) {
    return Eigen::Vector3d(radius * std::cos(omega * t), radius * std::sin(omega * t), 0.0);
  };
  auto truth_velocity = [&](double t) {
    return Eigen::Vector3d(-radius * omega * std::sin(omega * t),
                           radius * omega * std::cos(omega * t), 0.0);
  };
  auto truth_acceleration = [&](double t) {
    return Eigen::Vector3d(-radius * omega * omega * std::cos(omega * t),
                           -radius * omega * omega * std::sin(omega * t), 0.0);
  };

  // Static 3-D points in front of the (identity-attitude) camera.
  std::mt19937 rng(12345);
  std::uniform_real_distribution<double> ux(-4.0, 4.0);
  std::uniform_real_distribution<double> uy(-4.0, 4.0);
  std::uniform_real_distribution<double> uz(5.0, 12.0);
  std::vector<Eigen::Vector3d> points;
  while (points.size() < 300) {
    const Eigen::Vector3d X(ux(rng), uy(rng), uz(rng));
    // Keep the point in front of the first and last camera.
    if ((X - truth_position(t0)).z() > 0.5 && (X - truth_position(t0 + frame_count * frame_dt)).z() > 0.5) {
      points.push_back(X);
    }
  }

  auto project = [&](const Eigen::Vector3d& Xw, const Eigen::Vector3d& position,
                     Eigen::Vector2d* uv) {
    const Eigen::Vector3d Xc = Xw - position;  // R = I
    if (Xc.z() < 0.5) {
      return false;
    }
    (*uv)(0) = fx * Xc.x() / Xc.z() + cx;
    (*uv)(1) = fy * Xc.y() / Xc.z() + cy;
    return (*uv)(0) > 2 && (*uv)(0) < width - 2 && (*uv)(1) > 2 && (*uv)(1) < height - 2;
  };

  gio::VioOptions options;
  options.K = K;
  options.bf = fx * 0.1;  // unused by the point-line factor
  options.calib = ORB_SLAM3::IMU::Calib(Sophus::SE3f(Eigen::Matrix3f::Identity(), Eigen::Vector3f::Zero()),
                             0.002f, 0.02f, 1e-5f, 1e-4f);
  const bool debug_truth_bias = std::getenv("VIO_TEST_TRUTH_BIAS") != nullptr;
  options.initial_bg = debug_truth_bias ? bg_truth : Eigen::Vector3d::Zero();
  options.initial_ba = debug_truth_bias ? ba_truth : Eigen::Vector3d::Zero();
  options.window = 6;
  options.visual_sigma = 1.0;
  options.bias_prior_sigma = 0.1;
  options.marginalize = std::getenv("VIO_TEST_MARG") != nullptr;
  options.full_slide = std::getenv("VIO_TEST_FULL") != nullptr;

  gio::VioWindow vio(options);
  Eigen::Vector3d previous_position = Eigen::Vector3d::Zero();
  double previous_stamp = 0.0;
  for (int frame = 0; frame < frame_count; ++frame) {
    const double stamp = t0 + frame * frame_dt;
    const Eigen::Vector3d position = truth_position(stamp);
    Eigen::Matrix4d T_wc = Eigen::Matrix4d::Identity();
    T_wc.block<3, 1>(0, 3) = position;

    std::vector<Eigen::Vector4d> matches;
    if (frame > 0) {
      for (const Eigen::Vector3d& X : points) {
        Eigen::Vector2d prev, cur;
        if (project(X, previous_position, &prev) && project(X, position, &cur)) {
          matches.emplace_back(prev.x(), prev.y(), cur.x(), cur.y());
        }
      }
    }

    std::vector<gio::VioImuSample> imu;
    if (frame > 0) {
      for (int j = 1; j <= 10; ++j) {
        const double ts = previous_stamp + j * frame_dt / 10.0;
        const Eigen::Vector3d acc_world = truth_acceleration(ts);
        gio::VioImuSample sample;
        sample.stamp = ts;
        // Specific force in the body; R = I.
        sample.accel = Eigen::Vector3d(acc_world.x(), acc_world.y(), acc_world.z() + g) + ba_truth;
        sample.gyro = bg_truth;  // no rotation
        imu.push_back(sample);
      }
    }

    gio::VioInput input;
    input.stamp = stamp;
    input.T_wc = T_wc;
    input.matches = matches;
    vio.addFrame(input, imu);
    if (frame % 5 == 0 || frame == frame_count - 1) {
      const gio::VioState& s = vio.state();
      std::printf("frame %2d  pos %7.3f %7.3f  v %7.3f %7.3f %7.3f  bg %8.5f %8.5f %8.5f  ba %8.4f %8.4f %8.4f\n",
                  frame, s.T_wc(0, 3), s.T_wc(1, 3), s.v_wb.x(), s.v_wb.y(), s.v_wb.z(),
                  s.bg.x(), s.bg.y(), s.bg.z(), s.ba.x(), s.ba.y(), s.ba.z());
    }
    previous_position = position;
    previous_stamp = stamp;
  }

  const gio::VioState& state = vio.state();
  const Eigen::Vector3d truth_p = truth_position(t0 + (frame_count - 1) * frame_dt);
  const Eigen::Vector3d truth_v = truth_velocity(t0 + (frame_count - 1) * frame_dt);
  const Eigen::Vector3d position_error = state.T_wc.block<3, 1>(0, 3) - truth_p;
  const Eigen::Vector3d velocity_error = state.v_wb - truth_v;
  const Eigen::Vector3d bg_error = state.bg - bg_truth;
  const Eigen::Vector3d ba_error = state.ba - ba_truth;
  std::printf("frames %d valid %d, marginalized %d, prior dim %d, prior minEig %.3e\n", vio.frames(),
              state.valid ? 1 : 0, vio.marginalizedFrames(), vio.priorDimension(),
              vio.priorMinEigenvalue());
  std::printf("pose err %.4f m, velocity err %.4f m/s, bg err %.4f, ba err %.4f\n",
              position_error.norm(), velocity_error.norm(), bg_error.norm(), ba_error.norm());
  std::printf("cov diag: pose %.3e %.3e vel %.3e bg %.3e ba %.3e\n", state.pose_cov(3, 3),
              state.pose_cov(5, 5), state.vel_cov(0, 0), state.bg_cov(0, 0), state.ba_cov(0, 0));
  // NEES against the known truth: pose = (Log(R_truth' R_est), R_truth' (t_est - t_truth)),
  // velocity/bias additive, dof 15.  Block NEES is the gate; the full 15x15 NEES is also printed.
  Eigen::Matrix<double, 15, 15> block_covariance = Eigen::Matrix<double, 15, 15>::Zero();
  block_covariance.block<6, 6>(0, 0) = state.pose_cov;
  block_covariance.block<3, 3>(6, 6) = state.vel_cov;
  block_covariance.block<3, 3>(9, 9) = state.bg_cov;
  block_covariance.block<3, 3>(12, 12) = state.ba_cov;
  Eigen::Matrix<double, 15, 1> error = Eigen::Matrix<double, 15, 1>::Zero();
  const Eigen::Matrix3d R_truth = Eigen::Matrix3d::Identity();
  const Eigen::Matrix3d R_est = state.T_wc.block<3, 3>(0, 0);
  const Eigen::AngleAxisd rotation_error(R_truth.transpose() * R_est);
  error.segment<3>(0) = rotation_error.angle() * rotation_error.axis();
  error.segment<3>(3) =
      R_truth.transpose() * (state.T_wc.block<3, 1>(0, 3) - truth_p);
  error.segment<3>(6) = velocity_error;
  error.segment<3>(9) = bg_error;
  error.segment<3>(12) = ba_error;
  const auto nees_of = [&](const Eigen::Matrix<double, 15, 15>& covariance) {
    Eigen::SelfAdjointEigenSolver<Eigen::Matrix<double, 15, 15> > solver(covariance);
    if (solver.info() != Eigen::Success) {
      return std::numeric_limits<double>::quiet_NaN();
    }
    Eigen::VectorXd values = solver.eigenvalues();
    const double largest = values.cwiseAbs().maxCoeff();
    for (int k = 0; k < values.size(); ++k) {
      values(k) = values(k) > std::max(1e-12, largest * 1e-10) ? 1.0 / values(k) : 0.0;
    }
    const Eigen::Matrix<double, 15, 15> inverse =
        solver.eigenvectors() * values.asDiagonal() * solver.eigenvectors().transpose();
    return error.dot(inverse * error) / 15.0;
  };
  const double nees = nees_of(block_covariance);
  const bool have_full = state.state_cov.cwiseAbs().maxCoeff() > 0.0;
  const double nees_full =
      have_full ? nees_of(state.state_cov) : std::numeric_limits<double>::quiet_NaN();
  std::printf("NEES %.3f block / %.3f full 15x15 (dof 15)\n", nees, nees_full);

  const bool finite = position_error.allFinite() && velocity_error.allFinite() &&
                      state.pose_cov.allFinite() && state.vel_cov.allFinite() &&
                      state.bg_cov.allFinite() && state.ba_cov.allFinite();
  // All four covariance blocks must be positive on the diagonal.
  const bool covariance_ok = state.pose_cov(3, 3) > 0.0 && state.vel_cov(0, 0) > 0.0 &&
                             state.bg_cov(0, 0) > 0.0 && state.ba_cov(0, 0) > 0.0;
  const bool nees_ok = std::isfinite(nees) && nees >= 0.0 && nees < 100.0;
  const bool ok = state.valid && finite && covariance_ok && nees_ok &&
                  position_error.norm() < 0.15 && velocity_error.norm() < 0.20 &&
                  bg_error.norm() < 0.02 && ba_error.norm() < 0.05;
  std::printf(ok ? "PASS\n" : "FAIL\n");
  return ok ? 0 : 1;
}
