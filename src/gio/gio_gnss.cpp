#include "gio_gnss.h"

#include "common/geodesy.h"
#include "common/log.h"
#include "epipolar/epipolar_vo.h"
#include "gio_sensors.h"
#include "gnss/gnss_prep.h"
#include "lidar/cloud_io.h"
#include "lidar/lidar_odometry.h"
#include "lidar/lidar_scan.h"
#include "vio/vio_async_window.h"
#include "vio/vio_window.h"

#include <Eigen/Geometry>
#include <sophus/se3.hpp>
#include <Eigen/SVD>
#include <opencv2/imgproc.hpp>

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <condition_variable>
#include <cstdio>
#include <cstdlib>
#include <deque>
#include <fstream>
#include <functional>
#include <iomanip>
#include <limits>
#include <memory>
#include <mutex>
#include <string>
#include <thread>
#include <unordered_map>
#include <vector>

namespace gio {
namespace {

Eigen::Matrix3d expSO3(const Eigen::Vector3d& omega) {
  const double angle = omega.norm();
  if (angle < 1e-12) {
    return Eigen::Matrix3d::Identity();
  }
  return Eigen::AngleAxisd(angle, omega / angle).toRotationMatrix();
}

/// Apply configuration overrides to the GNSS innovation gates.
void applyGnssGateOverrides(const Conf& conf, VioOptions* options) {
  if (conf.gnss_phase_gate > 0.0) options->gnss_phase_gate = conf.gnss_phase_gate;
  if (conf.gnss_phase_post_gate > 0.0) options->gnss_phase_post_gate = conf.gnss_phase_post_gate;
  if (conf.gnss_code_max_innovation > 0.0) {
    options->gnss_code_max_innovation = conf.gnss_code_max_innovation;
  }
}

bool prepareEpochs(const Conf& conf, std::vector<GnssDdEpoch>* epochs, std::string* error) {
  GnssPrepOptions options;
  options.rover_obs = conf.gnss_rover;
  options.base_obs = conf.gnss_base;
  options.nav = conf.gnss_nav;
  options.base_ecef =
      Eigen::Vector3d(conf.gnss_base_ecef[0], conf.gnss_base_ecef[1], conf.gnss_base_ecef[2]);
  options.lever_body =
      Eigen::Vector3d(conf.gnss_lever[0], conf.gnss_lever[1], conf.gnss_lever[2]);
  options.start = conf.gnss_start_time;
  options.end = conf.gnss_end_time;
  // `--duration` overrides any configured end time when a start time is set.
  if (options.start > 0.0 && conf.duration > 0.0) {
    options.end = options.start + conf.duration;
  }
  options.systems = conf.gnss_systems;
  options.code_sigma = conf.gnss_code_sigma;
  options.phase_sigma = conf.gnss_phase_sigma;
  options.ambiguity_phase_sigma = conf.gnss_ambiguity_phase_sigma;
  options.phase_slip_threshold = conf.gnss_phase_slip;
  options.geometry_free_slip_threshold = conf.gnss_gf_slip;
  options.code_outlier_threshold = conf.gnss_code_outlier;
  options.apply_base_antenna_delta = conf.gnss_base_antenna_delta;
  return prepareGnssDd(options, epochs, error);
}

/// Select GNSS epochs by start time or start_frame offset, with duration or end time.
bool selectEpochs(const Conf& conf, const std::vector<GnssDdEpoch>& all,
                  std::vector<GnssDdEpoch>* selected, std::string* error) {
  selected->clear();
  if (all.empty()) {
    *error = "no GNSS epochs";
    return false;
  }
  std::size_t first = 0;
  double start = conf.gnss_start_time;
  if (start > 0.0) {
    while (first < all.size() && all[first].stamp < start - 1e-6) {
      ++first;
    }
  } else {
    first = static_cast<std::size_t>(std::max(0, conf.start_frame));
  }
  if (first >= all.size()) {
    *error = "the selected start epoch is past the rover file";
    return false;
  }
  start = all[first].stamp;
  const double end = conf.duration > 0.0
                         ? start + conf.duration
                         : (conf.gnss_end_time > 0.0 ? conf.gnss_end_time
                                                     : all.back().stamp + 1.0);
  for (std::size_t i = first; i < all.size(); ++i) {
    if (all[i].stamp > end + 1e-6) {
      break;
    }
    selected->push_back(all[i]);
  }
  if (selected->empty()) {
    *error = "no GNSS epoch in the selected window";
    return false;
  }
  return true;
}

/// True when the platform is already moving in the first two seconds.
bool startsMoving(const std::vector<double>& stamps, const std::vector<Eigen::Vector3d>& positions) {
  if (stamps.size() < 2 || stamps.size() != positions.size()) {
    return false;
  }
  std::size_t k = 0;
  while (k + 1 < stamps.size() && stamps[k + 1] - stamps.front() < 2.0) {
    ++k;
  }
  const double dt = stamps[k] - stamps.front();
  if (dt < 0.5) {
    return false;
  }
  return (positions[k] - positions.front()).norm() / dt > 0.5;
}

/// Estimate initial body-to-ENU attitude from IMU gravity and a stable GNSS course.
/// Returns false if no usable moving segment is found.
bool estimateInitialAttitude(const std::vector<ImuSample>& imu,
                             const std::vector<double>& stamps,
                             const std::vector<Eigen::Vector3d>& enu,
                             const Eigen::Matrix3d& R0, Eigen::Matrix3d* R_G_body,
                             std::string* detail,
                             double min_speed = 4.0,
                             double max_heading_change_deg = 12.0,
                             double first_span = 1.0,
                             double second_span = 2.0) {
  if (R_G_body == nullptr || stamps.size() < 4 || stamps.size() != enu.size()) {
    return false;
  }
  constexpr double kPi = 3.14159265358979323846;
  auto wrap = [](double angle) {
    constexpr double pi = 3.14159265358979323846;
    while (angle > pi) angle -= 2.0 * pi;
    while (angle < -pi) angle += 2.0 * pi;
    return angle;
  };

  // Gyro bias estimate from a stationary start.
  Eigen::Vector3d gyro_sum = Eigen::Vector3d::Zero();
  std::size_t gyro_count = 0;
  const double bias_until = stamps.front() + 2.0;
  for (const ImuSample& sample : imu) {
    if (sample.stamp > bias_until) break;
    gyro_sum += Eigen::Vector3d(sample.gyro.x, sample.gyro.y, sample.gyro.z);
    ++gyro_count;
  }
  Eigen::Vector3d bias = Eigen::Vector3d::Zero();
  if (gyro_count > 0 && !startsMoving(stamps, enu)) {
    bias = gyro_sum / static_cast<double>(gyro_count);
  }

  std::size_t first_move = stamps.size();
  for (std::size_t a = 0; a + 1 < stamps.size(); ++a) {
    std::size_t b = a + 1;
    while (b < stamps.size() && stamps[b] - stamps[a] < 1.0) ++b;
    if (b >= stamps.size()) break;
    const double span = stamps[b] - stamps[a];
    const Eigen::Vector3d dp = enu[b] - enu[a];
    if (std::hypot(dp.x(), dp.y()) / span > 0.5) {
      first_move = a;
      break;
    }
  }
  if (first_move >= stamps.size() || stamps.size() - first_move < 4) return false;

  const std::size_t begin = first_move;
  const std::size_t end = std::min(stamps.size(), begin + 60);
  const std::size_t count = end - begin;
  std::vector<Eigen::Matrix3d> rel(count, Eigen::Matrix3d::Identity());
  Eigen::Matrix3d relative = Eigen::Matrix3d::Identity();
  double previous = stamps.front();
  std::size_t next = begin;
  for (const ImuSample& sample : imu) {
    if (next >= end) break;
    if (sample.stamp <= stamps.front()) {
      previous = sample.stamp;
      continue;
    }
    const double dt = sample.stamp - previous;
    if (dt > 1e-9) {
      relative = relative * expSO3((Eigen::Vector3d(sample.gyro.x, sample.gyro.y,
                                                     sample.gyro.z) -
                                    bias) *
                                   dt);
    }
    previous = sample.stamp;
    while (next < end && sample.stamp >= stamps[next] - 1e-9) {
      rel[next - begin] = relative;
      ++next;
    }
  }
  for (; next < end; ++next) rel[next - begin] = relative;

  // Average GNSS course residuals over moving pairs with gyro-compensated midpoint attitude.
  struct PairSample {
    double delta;
    double weight;
  };
  std::vector<PairSample> pairs;
  const double span_lo = std::max(0.3, first_span * 0.5);
  const double span_hi = std::max(5.0, first_span + second_span);
  const double max_turn = max_heading_change_deg * kPi / 180.0;
  for (std::size_t a = 0; a < count; ++a) {
    for (std::size_t b = a + 1; b < count; ++b) {
      const double span = stamps[begin + b] - stamps[begin + a];
      if (span < span_lo || span > span_hi) continue;
      const Eigen::Vector3d dp = enu[begin + b] - enu[begin + a];
      const double distance = std::hypot(dp.x(), dp.y());
      if (distance < 1.0 || distance / span < min_speed) continue;
      const Eigen::Matrix3d dR = rel[a].transpose() * rel[b];
      if (ORB_SLAM3::LogSO3(dR).norm() > max_turn) continue;
      const Eigen::Matrix3d Rmid = R0 * rel[a] * expSO3(0.5 * ORB_SLAM3::LogSO3(dR));
      const double course = std::atan2(dp.x(), dp.y());
      const double body_bearing = std::atan2(Rmid(0, 1), Rmid(1, 1));
      pairs.push_back(PairSample{wrap(course - body_bearing), distance});
    }
  }
  if (pairs.size() < 3) return false;
  const auto meanDelta = [](const std::vector<PairSample>& samples) {
    double sin_sum = 0.0, cos_sum = 0.0;
    for (const PairSample& sample : samples) {
      sin_sum += sample.weight * std::sin(sample.delta);
      cos_sum += sample.weight * std::cos(sample.delta);
    }
    return std::atan2(sin_sum, cos_sum);
  };
  const double first_mean = meanDelta(pairs);
  const double inlier_limit = std::max(15.0, max_heading_change_deg * 1.5) * kPi / 180.0;
  std::vector<PairSample> inliers;
  double total_weight = 0.0;
  for (const PairSample& sample : pairs) {
    if (std::fabs(wrap(sample.delta - first_mean)) <= inlier_limit) {
      inliers.push_back(sample);
      total_weight += sample.weight;
    }
  }
  if (inliers.size() < 3 || total_weight < 8.0) return false;
  const double delta_mean = meanDelta(inliers);
  double residual = 0.0;
  for (const PairSample& sample : inliers) {
    const double d = wrap(sample.delta - delta_mean);
    residual += sample.weight * d * d;
  }
  if (std::sqrt(residual / total_weight) > inlier_limit) return false;

  const double theta = wrap(-delta_mean);
  const Eigen::Matrix3d Rz =
      Eigen::AngleAxisd(theta, Eigen::Vector3d::UnitZ()).toRotationMatrix();
  *R_G_body = Rz * R0;
  if (detail != nullptr) {
    *detail = "gyro-averaged course " + std::to_string(delta_mean * 180.0 / kPi) +
              " deg over " + std::to_string(inliers.size()) + " pair(s)";
  }
  return true;
}

double staticBiasWindow(const std::vector<double>& stamps,
                        const std::vector<Eigen::Vector3d>& positions,
                        double max_seconds) {
  if (stamps.size() < 2 || positions.size() != stamps.size()) return 2.0;
  double duration = max_seconds;
  for (std::size_t i = 0; i + 1 < positions.size(); ++i) {
    std::size_t j = i + 1;
    while (j < positions.size() && stamps[j] - stamps[i] < 2.0) ++j;
    if (j >= positions.size()) break;
    const double span = stamps[j] - stamps[i];
    if ((positions[j] - positions[i]).norm() / span > 0.35) {
      duration = std::min(max_seconds, stamps[i] - stamps.front());
      break;
    }
  }
  return std::max(2.0, duration);
}

/// Estimate initial body-to-ENU attitude from IMU gravity and GNSS-only positions.
/// Marks yaw unobservable when no moving GNSS segment is available.
bool initialAttitudeFromGnssImu(const std::vector<ImuSample>& imu,
                                const std::vector<double>& stamps,
                                const std::vector<Eigen::Vector3d>& enu,
                                Eigen::Matrix3d* R_G_body, std::string* detail) {
  if (R_G_body == nullptr || stamps.size() < 2 || stamps.size() != enu.size()) {
    return false;
  }

  Eigen::Vector3d accel_sum = Eigen::Vector3d::Zero();
  std::size_t accel_count = 0;
  const double accel_until = stamps.front() + 2.0;
  for (const ImuSample& sample : imu) {
    if (sample.stamp < stamps.front()) continue;
    if (sample.stamp > accel_until) break;
    accel_sum += Eigen::Vector3d(sample.accel.x, sample.accel.y, sample.accel.z);
    ++accel_count;
  }
  Eigen::Vector3d accel_mean = Eigen::Vector3d::Zero();
  if (accel_count > 0) accel_mean = accel_sum / static_cast<double>(accel_count);

  Eigen::Matrix3d R0 = Eigen::Matrix3d::Identity();
  const Eigen::Vector3d g_body = -accel_mean;
  bool gravity_ok = false;
  if (g_body.norm() > 5.0 && g_body.norm() < 15.0) {
    R0 = Eigen::Quaterniond::FromTwoVectors(
             g_body.normalized(), Eigen::Vector3d(0.0, 0.0, -1.0))
             .toRotationMatrix();
    gravity_ok = true;
  }

  std::string attempt;
  if (estimateInitialAttitude(imu, stamps, enu, R0, R_G_body, &attempt, 4.0, 12.0, 1.0, 2.0)) {
    if (detail != nullptr) *detail = attempt;
    return true;
  }
  if (estimateInitialAttitude(imu, stamps, enu, R0, R_G_body, &attempt, 1.5, 35.0, 0.5, 1.0)) {
    if (detail != nullptr) *detail = attempt + " (relaxed)";
    return true;
  }
  if (estimateInitialAttitude(imu, stamps, enu, R0, R_G_body, &attempt, 0.5, 70.0, 0.3, 0.6)) {
    if (detail != nullptr) *detail = attempt + " (short segment)";
    return true;
  }

  // No GNSS course available: keep the gravity-only attitude.
  // Yaw remains unobservable until the window receives motion excitation.
  *R_G_body = R0;
  if (detail != nullptr) {
    *detail = gravity_ok ? "gravity-only; yaw unobservable (no stable GNSS course)"
                         : "gravity unavailable; identity attitude and yaw 0";
  }
  jo::logWarnF("gnss-init: %s; no truth used", detail != nullptr ? detail->c_str() : "yaw unobservable");
  return true;
}

/// Convenience wrapper: build ENU positions and stamps, then estimate the attitude.
bool initialAttitudeForRoute(const std::vector<ImuSample>& imu,
                             const std::vector<GnssDdEpoch>& epochs,
                             const std::vector<Eigen::Vector3d>& positions,
                             const Eigen::Vector3d& origin_ecef,
                             const Eigen::Matrix3d& R_enu, Eigen::Matrix3d* R_G_body,
                             std::string* detail) {
  if (R_G_body == nullptr || positions.empty() || positions.size() != epochs.size()) {
    return false;
  }
  std::vector<Eigen::Vector3d> enu(positions.size());
  std::vector<double> stamps(epochs.size());
  for (std::size_t i = 0; i < positions.size(); ++i) {
    enu[i] = R_enu.transpose() * (positions[i] - origin_ecef);
    stamps[i] = epochs[i].stamp;
  }
  return initialAttitudeFromGnssImu(imu, stamps, enu, R_G_body, detail);
}

bool writeTrajectory(const std::string& path, const std::vector<double>& stamps,
                     const std::vector<Eigen::Matrix4d>& poses, std::string* error) {
  std::ofstream out(path);
  if (!out) {
    *error = "cannot write " + path;
    return false;
  }
  out << std::fixed << std::setprecision(6);
  out << "# timestamp x_ecef y_ecef z_ecef qx qy qz qw\n";
  for (std::size_t i = 0; i < stamps.size(); ++i) {
    const Eigen::Vector3d p = poses[i].block<3, 1>(0, 3);
    const Eigen::Quaterniond q(poses[i].block<3, 3>(0, 0));
    out << stamps[i] << ' ' << p.x() << ' ' << p.y() << ' ' << p.z() << ' ' << q.x() << ' '
        << q.y() << ' ' << q.z() << ' ' << q.w() << '\n';
  }
  return true;
}

/// Run pure GNSS as a VioWindow of independent DD frames.
/// Returns ECEF positions and poses, also initial guesses for the GNSS+IMU window.
bool runGnssOnlyWindow(const Conf& conf, const std::vector<GnssDdEpoch>& epochs,
                       void (*progress)(const ProgressInfo&, void*), void* progress_user,
                       const std::atomic<bool>* cancel, std::vector<Eigen::Vector3d>* positions,
                       std::vector<Eigen::Matrix4d>* poses, bool* cancelled, std::string* error) {
  positions->clear();
  poses->clear();
  *cancelled = false;
  if (epochs.empty()) {
    *error = "no GNSS epochs";
    return false;
  }
  VioOptions vio_options;
  // Configurable window length for the per-epoch GNSS initializer.
  vio_options.window = std::max(2, std::min(conf.gnss_window, conf.gnss_init_window));
  vio_options.R_bc = Eigen::Matrix3d::Identity();
  vio_options.t_bc = Eigen::Vector3d::Zero();
  vio_options.bf = 1.0;
  vio_options.visual_only = true;
  vio_options.vo_anchor = true;
  vio_options.anchor_per_frame = true;
  vio_options.marginalize = false;
  vio_options.vo_prior_trans_sigma = 1.0e3;  // weak prior; DD edges determine translation
  vio_options.vo_prior_rot_sigma = 1.0e-3;   // rotation prior; GNSS constrains translation only
  vio_options.gnss = true;
  vio_options.gnss_weight = conf.gnss_weight;
  vio_options.gnss_code_huber_delta = conf.gnss_code_huber;
  // DD code/phase observations only; no position or yaw factors.
  vio_options.gnss_position_sigma = 0.0;
  vio_options.gnss_yaw_sigma = 0.0;
  vio_options.gnss_float_ambiguity = conf.gnss_float_ambiguity;  // float ambiguity; fixed arcs use ambiguity_fixed
  vio_options.gnss_phase_gate = 5.0;
  vio_options.gnss_ambiguity_prior_sigma = conf.gnss_ambiguity_prior;  // prior sigma for unfixed phase bias
  vio_options.gnss_phase_post_gate = 0.7;
  applyGnssGateOverrides(conf, &vio_options);
  vio_options.gnss_lever =
      Eigen::Vector3d(conf.gnss_lever[0], conf.gnss_lever[1], conf.gnss_lever[2]);
  VioWindow window(vio_options);
  window.setWorldToEcef(Eigen::Matrix4d::Identity());  // local world = ECEF

  Eigen::Vector3d position = Eigen::Vector3d::Zero();
  Eigen::Vector3d velocity = Eigen::Vector3d::Zero();
  bool have_previous = false;
  double previous_stamp = 0.0;
  for (std::size_t i = 0; i < epochs.size(); ++i) {
    if (cancel != nullptr && cancel->load()) {
      *cancelled = true;
      break;
    }
    if (!have_previous) {
      // Initial state from the DD/SPP position; an invalid position is an error.
      // No reference-trajectory fallback.
      position = epochs[i].position_ecef;
      if (!position.allFinite() || position.norm() < 1.0) {
        *error = "GNSS-only initial position is invalid; truth is not used as a fallback";
        return false;
      }
      have_previous = true;
      previous_stamp = epochs[i].stamp;
    }
    const Eigen::Vector3d previous_position = position;
    if (i > 0) {
      const double dt = std::max(1e-6, epochs[i].stamp - previous_stamp);
      position += velocity * dt;
    }

    VioInput input;
    input.stamp = epochs[i].stamp;
    input.T_wc = Eigen::Matrix4d::Identity();
    input.T_wc.block<3, 1>(0, 3) = position;
    if (conf.gnss_code) input.gnss_code = epochs[i].code;
    if (conf.gnss_phase) input.gnss_phase = epochs[i].phase;
    window.addFrame(input, {});
    const VioState& state = window.state();
    Eigen::Vector3d solved_position = position;
    Eigen::Matrix4d solved_pose = input.T_wc;
    if (state.valid) {
      solved_position = state.T_wc.block<3, 1>(0, 3);
      solved_pose = state.T_wc;
      if (i > 0) {
        const double dt = std::max(1e-6, epochs[i].stamp - previous_stamp);
        velocity = (solved_position - previous_position) / dt;
      }
    }
    position = solved_position;
    previous_stamp = epochs[i].stamp;
    positions->push_back(solved_position);
    poses->push_back(solved_pose);
    if (std::getenv("GIO_GNSS_DEBUG") != nullptr) {
      std::fprintf(stderr, "[GNSSONLYPOS] %.3f %.4f %.4f %.4f\n", epochs[i].stamp,
                   solved_position.x(), solved_position.y(), solved_position.z());
    }
    if (progress != nullptr) {
      ProgressInfo info;
      info.frame = i + 1;
      info.frames = epochs.size();
      info.stamp = epochs[i].stamp;
      info.tracked = state.valid;
      info.x = solved_position.x();
      info.y = solved_position.y();
      info.z = solved_position.z();
      progress(info, progress_user);
    }
  }
  return !positions->empty();
}

}  // namespace

bool solveGnssOnlyPositions(const Conf& conf, const std::vector<GnssDdEpoch>& epochs,
                            std::vector<Eigen::Vector3d>* positions, std::string* error) {
  if (positions == nullptr) {
    if (error != nullptr) {
      *error = "no output buffer for the GNSS-only positions";
    }
    return false;
  }
  std::vector<Eigen::Matrix4d> poses;
  bool cancelled = false;
  std::string local_error;
  if (!runGnssOnlyWindow(conf, epochs, nullptr, nullptr, nullptr, positions, &poses,
                         &cancelled, &local_error)) {
    if (error != nullptr) {
      *error = local_error.empty() ? "GNSS-only initialisation failed" : local_error;
    }
    return false;
  }
  if (cancelled) {
    if (error != nullptr) {
      *error = "GNSS-only initialisation was cancelled";
    }
    return false;
  }
  if (positions->size() != epochs.size()) {
    if (error != nullptr) {
      *error = "GNSS-only initialisation did not cover every epoch";
    }
    return false;
  }
  return true;
}

namespace {

Eigen::Matrix3d rotationRowMajor(const double r[9]) {
  Eigen::Matrix3d m;
  m << r[0], r[1], r[2], r[3], r[4], r[5], r[6], r[7], r[8];
  return m;
}

void pairStereoFrames(const std::vector<FrameRef>& left, const std::vector<FrameRef>& right,
                      std::vector<int>* right_for) {
  right_for->assign(left.size(), -1);
  if (right.empty()) {
    return;
  }
  if (right.size() == left.size()) {
    bool same = true;
    for (std::size_t i = 0; i < left.size(); ++i) {
      if (std::fabs(left[i].stamp - right[i].stamp) > 0.01) {
        same = false;
        break;
      }
    }
    if (same) {
      for (std::size_t i = 0; i < left.size(); ++i) {
        (*right_for)[i] = static_cast<int>(i);
      }
      return;
    }
  }
  std::size_t j = 0;
  for (std::size_t i = 0; i < left.size(); ++i) {
    while (j + 1 < right.size() && right[j + 1].stamp <= left[i].stamp) {
      ++j;
    }
    int best = static_cast<int>(j);
    if (j + 1 < right.size() &&
        std::fabs(right[j + 1].stamp - left[i].stamp) <
            std::fabs(right[j].stamp - left[i].stamp)) {
      best = static_cast<int>(j + 1);
    }
    if (std::fabs(right[best].stamp - left[i].stamp) <= 0.02) {
      (*right_for)[i] = best;
    }
  }
}

struct LidarPoseFrame {
  double stamp = 0.0;
  Eigen::Matrix4d pose = Eigen::Matrix4d::Identity();  ///< mapper's LiDAR world pose
  std::vector<LidarPlanePoint> planes;                 ///< scan-to-map point-plane correspondences
  std::vector<Eigen::Vector3d> points_body;            ///< downsampled scan, LiDAR -> body
  std::vector<float> intensity;                        ///< raw LiDAR reflectivity, parallel to points_body
  std::vector<Eigen::Vector3d> points_world;            ///< mapper-world scan points (dense display cloud)
  std::vector<float> intensity_world;                  ///< reflectivity parallel to points_world
};


/// Convert mapper point-plane rows to the window's body frame.
/// Source/normal use T_bl; target is mapped with T_G_lidar.
std::size_t appendPlanePoints(const LidarPoseFrame& frame, const Eigen::Matrix4d& T_G_lidar,
                              const Eigen::Matrix4d& T_bl,
                              std::vector<VioLidarPlanePoint>* out) {
  out->clear();
  out->reserve(frame.planes.size());
  // T_bl is body <- LiDAR and maps points and normals into the body frame.
  const Eigen::Matrix3d R_bl = T_bl.block<3, 3>(0, 0);
  const Eigen::Vector3d t_bl = T_bl.block<3, 1>(0, 3);
  for (const LidarPlanePoint& p : frame.planes) {
    const Eigen::Vector3d source_lidar = p.point.cast<double>();
    const Eigen::Vector3d normal_lidar = p.normal.cast<double>();
    VioLidarPlanePoint row;
    row.point = R_bl * source_lidar + t_bl;
    row.normal = R_bl * normal_lidar;
    row.target = T_G_lidar.block<3, 3>(0, 0) * p.target.cast<double>() +
                 T_G_lidar.block<3, 1>(0, 3);
    out->push_back(row);
  }
  return out->size();
}


/// Rigid (no scale) alignment of mapper world points to ECEF.
/// Uses a full 3D fit since the mapper frame is not exactly ENU.
bool fitRigidMap(const std::vector<std::pair<Eigen::Vector3d, Eigen::Vector3d>>& pairs,
                 Eigen::Matrix4d* T) {
  if (pairs.size() < 10) {
    return false;
  }
  Eigen::Vector3d mean_map = Eigen::Vector3d::Zero();
  Eigen::Vector3d mean_ecef = Eigen::Vector3d::Zero();
  for (const auto& p : pairs) {
    mean_map += p.first;
    mean_ecef += p.second;
  }
  mean_map /= static_cast<double>(pairs.size());
  mean_ecef /= static_cast<double>(pairs.size());
  Eigen::Matrix3d H = Eigen::Matrix3d::Zero();
  for (const auto& p : pairs) {
    H += (p.first - mean_map) * (p.second - mean_ecef).transpose();
  }
  Eigen::JacobiSVD<Eigen::Matrix3d> svd(H, Eigen::ComputeFullU | Eigen::ComputeFullV);
  Eigen::Matrix3d R = svd.matrixV() * svd.matrixU().transpose();
  if (R.determinant() < 0.0) {
    Eigen::Matrix3d V = svd.matrixV();
    V.col(2) *= -1.0;
    R = V * svd.matrixU().transpose();
  }
  T->setIdentity();
  T->block<3, 3>(0, 0) = R;
  T->block<3, 1>(0, 3) = mean_ecef - R * mean_map;
  return T->allFinite();
}

/// Ground-plane yaw+translation fit for the display map.
bool fitYawMap(const std::vector<std::pair<Eigen::Vector3d, Eigen::Vector3d>>& pairs,
               Eigen::Matrix4d* T);

/// Online mapper for the dense display/saved map, independent of the estimator.
/// Registers scans into its own voxel map and aligns the map to ECEF.
class OnlineDisplayMapper {
 public:
  OnlineDisplayMapper(const Conf& conf, const Eigen::Matrix4d& T_bl)
      : T_bl_(T_bl),
        cloud_(conf.cloud_voxel, static_cast<std::size_t>(conf.cloud_max_points)) {
    LidarMapperOptions options;
    options.scan_voxel = conf.lidar_scan_voxel;
    options.map_voxel = conf.lidar_map_voxel;
    options.min_range = conf.lidar_min_range;
    options.max_range = conf.lidar_max_range;
    options.max_iterations = conf.lidar_max_iterations;
    options.huber = conf.lidar_huber;
    options.max_window_points = 0;  // factors come from the window
    mapper_.reset(new LidarMapper(options));
  }

  /// `reference_ecef` is the GNSS-only antenna position at `stamp` for map alignment.
  void addScan(const LidarScan& scan, double stamp, const Eigen::Vector3d& reference_ecef) {
    Sophus::SE3f guess = last_pose_;
    if (have_last_) {
      if (have_prev_) {
        guess = last_pose_ * (prev_pose_.inverse() * last_pose_);
      }
    }
    Sophus::SE3f pose;
    LidarInsertStats stats;
    const bool ok = mapper_->addScan(scan, guess, false, &pose, &stats);
    if (!ok) pose = guess;
    const std::vector<Eigen::Vector3f>& world = mapper_->lastWorldPoints();
    const std::vector<float>& intensity = mapper_->lastWorldIntensities();
    for (std::size_t k = 0; k < world.size(); ++k) {
      cloud_.add(world[k], k < intensity.size() ? intensity[k] : 0.0f);
    }
    const Eigen::Matrix4d T_wb = pose.matrix().cast<double>() * T_bl_.inverse();
    pairs_.emplace_back(T_wb.block<3, 1>(0, 3), reference_ecef);
    // Fit the display map once after enough motion and keep that fixed transform.
    // The saved PCD uses the same transform.
    if (!have_fit_ && pairs_.size() >= 50) {
      Eigen::Vector3d mean = Eigen::Vector3d::Zero();
      for (const auto& pair : pairs_) mean += pair.first;
      mean /= static_cast<double>(pairs_.size());
      double horizontal_extent = 0.0;
      for (const auto& pair : pairs_) {
        horizontal_extent = std::max(
            horizontal_extent, std::hypot(pair.first.x() - mean.x(), pair.first.y() - mean.y()));
      }
      // Wait until the horizontal extent is large enough for yaw to be observable.
      if (horizontal_extent > 10.0 && fitYawMap(pairs_, &T_ECEF_map_)) {
        have_fit_ = true;
        jo::logInfoF("gnss-il4e: display map yaw fit after %zu scan(s), horizontal extent %.1f m",
                     pairs_.size(), horizontal_extent);
      }
    }
    prev_pose_ = last_pose_;
    prev_stamp_ = last_stamp_;
    last_pose_ = pose;
    last_stamp_ = stamp;
    have_prev_ = have_last_;
    have_last_ = true;
  }

  bool ready() const { return have_fit_ && !cloud_.empty(); }

  /// ECEF points within `radius` of `centre_ecef`, strided to `max_points` for the UI.
  void appendLocalEcef(const Eigen::Vector3d& centre_ecef, double radius,
                       std::size_t max_points, std::vector<float>* xyz,
                       std::vector<float>* intensity) {
    xyz->clear();
    intensity->clear();
    if (!ready()) return;
    const std::vector<CloudPoint>& points = cloud_.points();
    const bool backfill = !ui_backfilled_;
    const double effective_radius = backfill ? 1.0e9 : radius;
    // Use horizontal distance for the local UI slice; mapper world z can drift far
    // from the fused trajectory.
    const auto in_range = [&](const Eigen::Vector3d& ecef) {
      return std::hypot(ecef.x() - centre_ecef.x(), ecef.y() - centre_ecef.y()) <= effective_radius;
    };
    const std::size_t point_cap = backfill ? points.size() : max_points;
    std::size_t inside = 0;
    for (const CloudPoint& cp : points) {
      const Eigen::Vector3d ecef =
          T_ECEF_map_.block<3, 3>(0, 0) * cp.p.cast<double>() +
          T_ECEF_map_.block<3, 1>(0, 3);
      if (in_range(ecef)) ++inside;
    }
    if (inside == 0) return;
    const std::size_t stride = std::max<std::size_t>(1, (inside + point_cap - 1) / point_cap);
    std::size_t seen = 0;
    for (const CloudPoint& cp : points) {
      const Eigen::Vector3d ecef =
          T_ECEF_map_.block<3, 3>(0, 0) * cp.p.cast<double>() +
          T_ECEF_map_.block<3, 1>(0, 3);
      if (!in_range(ecef)) continue;
      if ((seen++ % stride) != 0) continue;
      xyz->push_back(static_cast<float>(ecef.x()));
      xyz->push_back(static_cast<float>(ecef.y()));
      xyz->push_back(static_cast<float>(ecef.z()));
      intensity->push_back(cp.intensity);
    }
    if (backfill && !xyz->empty()) ui_backfilled_ = true;
  }

  /// Write the display map as ENU using the given ECEF frame.
  bool writeMap(const Conf& conf, const std::string& repo_root,
                const Eigen::Matrix4d& T_ECEF_G, const char* mode) {
    if (!ready() || conf.cloud_dir.empty()) return false;
    std::string error;
    const std::string directory =
        cloudRunDirectory(repo_root, conf.cloud_dir, configStem(conf.path), &error);
    if (directory.empty()) {
      jo::logWarnF("cloud: %s", error.c_str());
      return false;
    }
    CloudAccumulator enu(conf.cloud_voxel, static_cast<std::size_t>(conf.cloud_max_points));
    const Eigen::Matrix3d R_ecef_enu = T_ECEF_G.block<3, 3>(0, 0).transpose();
    const Eigen::Vector3d origin = T_ECEF_G.block<3, 1>(0, 3);
    for (const CloudPoint& cp : cloud_.points()) {
      const Eigen::Vector3d ecef =
          T_ECEF_map_.block<3, 3>(0, 0) * cp.p.cast<double>() +
          T_ECEF_map_.block<3, 1>(0, 3);
      const Eigen::Vector3d p = R_ecef_enu * (ecef - origin);
      enu.add(p, cp.intensity);
    }
    CloudOutputInfo info;
    info.frame = "ENU";
    info.origin_ecef = origin;
    info.config = conf.path;
    info.mode = mode;
    if (!writeCloudMap(directory, enu, info, &error)) {
      jo::logWarnF("cloud: %s", error.c_str());
      return false;
    }
    jo::logInfoF("cloud: %zu online mapper point(s) -> %s/map.pcd", enu.size(),
                 directory.c_str());
    return true;
  }

 private:
  Eigen::Matrix4d T_bl_ = Eigen::Matrix4d::Identity();
  std::unique_ptr<LidarMapper> mapper_;
  CloudAccumulator cloud_;
  std::vector<std::pair<Eigen::Vector3d, Eigen::Vector3d>> pairs_;
  Eigen::Matrix4d T_ECEF_map_ = Eigen::Matrix4d::Identity();
  bool have_fit_ = false;
  bool ui_backfilled_ = false;
  Sophus::SE3f prev_pose_;
  Sophus::SE3f last_pose_;
  double prev_stamp_ = 0.0;
  double last_stamp_ = 0.0;
  bool have_prev_ = false;
  bool have_last_ = false;
};

/// Build scan-to-map poses and point-plane correspondences for the LiDAR+GNSS backbone.
bool buildLidarPoses(const Conf& conf, std::vector<LidarPoseFrame>* out, std::string* error,
                     double end_stamp = std::numeric_limits<double>::max()) {
  std::vector<std::pair<double, std::string>> scans;
  if (!listLidarScans(conf.lidar_dir, &scans, error) || scans.empty()) {
    if (error != nullptr && error->empty()) {
      *error = "no LiDAR scans";
    }
    return false;
  }
  LidarMapperOptions options;
  options.scan_voxel = conf.lidar_scan_voxel;
  options.map_voxel = conf.lidar_map_voxel;
  options.min_range = conf.lidar_min_range;
  options.max_range = conf.lidar_max_range;
  options.max_iterations = conf.lidar_max_iterations;
  options.huber = conf.lidar_huber;
  options.max_window_points = std::max(0, conf.lidar_window_points);
  LidarMapper mapper(options);
  Eigen::Matrix3d R_bl = Eigen::Matrix3d::Identity();
  Eigen::Vector3d t_bl = Eigen::Vector3d::Zero();
  {
    for (int r = 0; r < 3; ++r) {
      for (int c = 0; c < 3; ++c) {
        R_bl(r, c) = conf.r_bl[r * 3 + c];
      }
      t_bl(r) = conf.t_bl[r];
    }
  }
  Sophus::SE3f last;
  Sophus::SE3f previous;
  bool have_last = false;
  bool have_previous = false;
  out->clear();
  out->reserve(scans.size());
  for (const auto& entry : scans) {
    if (entry.first > end_stamp + 1e-6) break;
    LidarScan scan;
    if (!loadGreatLidarScan(entry.second, options.min_range, options.max_range, &scan, error)) {
      return false;
    }
    scan.stamp = entry.first;
    Sophus::SE3f guess;
    if (have_last && have_previous) {
      guess = last * (previous.inverse() * last);
    } else if (have_last) {
      guess = last;
    }
    Sophus::SE3f pose;
    LidarInsertStats stats;
    if (!mapper.addScan(scan, guess, false, &pose, &stats)) {
      pose = guess;
    }
    LidarPoseFrame frame;
    frame.stamp = scan.stamp;
    frame.pose = pose.matrix().cast<double>();
    frame.planes = mapper.lastPlanePoints();
    const std::size_t max_points = 1000;
    const std::size_t stride =
        std::max<std::size_t>(1, (scan.points.size() + max_points - 1) / max_points);
    frame.points_body.reserve(std::min(max_points, scan.points.size()));
    for (std::size_t k = 0; k < scan.points.size() && frame.points_body.size() < max_points;
         k += stride) {
      const Eigen::Vector3d p(scan.points[k].p.x(), scan.points[k].p.y(), scan.points[k].p.z());
      frame.points_body.push_back(R_bl * p + t_bl);
      frame.intensity.push_back(scan.points[k].intensity);
    }
    const auto& world_points = mapper.lastWorldPoints();
    const auto& world_intensity = mapper.lastWorldIntensities();
    frame.points_world.reserve(world_points.size());
    frame.intensity_world.reserve(world_points.size());
    for (std::size_t k = 0; k < world_points.size(); ++k) {
      frame.points_world.emplace_back(world_points[k].x(), world_points[k].y(),
                                      world_points[k].z());
      frame.intensity_world.push_back(k < world_intensity.size() ? world_intensity[k] : 0.0f);
    }
    out->push_back(std::move(frame));
    if (out->size() % 500 == 0) {
      jo::logInfoF("gnss-lidar: map %zu/%zu scan(s)", out->size(), scans.size());
    }
    previous = last;
    have_previous = have_last;
    last = pose;
    have_last = true;
  }
  return true;
}

/// Ground-plane yaw+translation alignment for the display map.
/// Keeps the mapper's up axis; roll and pitch stay fixed.
bool fitYawMap(const std::vector<std::pair<Eigen::Vector3d, Eigen::Vector3d>>& pairs,
               Eigen::Matrix4d* T) {
  if (pairs.size() < 20) {
    return false;
  }
  const jo::Geodetic origin = jo::ecefToGeodetic(pairs.front().second);
  const jo::Mat3 ecef_to_enu = jo::ecefToEnuRotation(origin);
  Eigen::Vector3d mean_map = Eigen::Vector3d::Zero();
  Eigen::Vector3d mean_enu = Eigen::Vector3d::Zero();
  for (const auto& pair : pairs) {
    mean_map += pair.first;
    mean_enu += ecef_to_enu * (pair.second - pairs.front().second);
  }
  mean_map /= static_cast<double>(pairs.size());
  mean_enu /= static_cast<double>(pairs.size());
  Eigen::Matrix2d h = Eigen::Matrix2d::Zero();
  for (const auto& pair : pairs) {
    const Eigen::Vector2d a(pair.first.x() - mean_map.x(), pair.first.y() - mean_map.y());
    const Eigen::Vector3d enu = ecef_to_enu * (pair.second - pairs.front().second);
    const Eigen::Vector2d b(enu.x() - mean_enu.x(), enu.y() - mean_enu.y());
    h += a * b.transpose();
  }
  Eigen::JacobiSVD<Eigen::Matrix2d> svd(h, Eigen::ComputeFullU | Eigen::ComputeFullV);
  Eigen::Matrix2d r2 = svd.matrixV() * svd.matrixU().transpose();
  if (r2.determinant() < 0.0) {
    Eigen::Matrix2d v = svd.matrixV();
    v.col(1) *= -1.0;
    r2 = v * svd.matrixU().transpose();
  }
  const double yaw = std::atan2(r2(1, 0), r2(0, 0));
  const jo::Mat3 map_to_enu =
      Eigen::AngleAxisd(yaw, Eigen::Vector3d::UnitZ()).toRotationMatrix();
  const jo::Mat3 map_to_ecef = ecef_to_enu.transpose() * map_to_enu;
  T->setIdentity();
  T->block<3, 3>(0, 0) = map_to_ecef;
  // Restore the first-reference offset before subtracting the map-space mean.
  T->block<3, 1>(0, 3) = pairs.front().second + ecef_to_enu.transpose() * mean_enu -
                         map_to_ecef * mean_map;
  return T->allFinite();
}

}  // namespace

/// Write the dense LiDAR display map for a GNSS+LiDAR run as ENU.
/// Each mapper scan is transformed by the rigid map->ECEF fit and ENU origin.
void writeGnssLidarCloud(const Conf& conf, const std::string& repo_root,
                         const std::vector<LidarPoseFrame>& lidar_poses,
                         const Eigen::Matrix4d& T_ECEF_map, bool have_map_fit,
                         const Eigen::Matrix4d& T_ECEF_G, const Eigen::Matrix4d& T_G_lidar,
                         double first_stamp, double last_stamp, const char* mode) {
  if (conf.cloud_dir.empty() || lidar_poses.empty()) {
    return;
  }
  std::string error;
  const std::string directory =
      cloudRunDirectory(repo_root, conf.cloud_dir, configStem(conf.path), &error);
  if (directory.empty()) {
    jo::logWarnF("cloud: %s", error.c_str());
    return;
  }
  const Eigen::Matrix4d T_map_ecef = have_map_fit ? T_ECEF_map : (T_ECEF_G * T_G_lidar);
  CloudAccumulator cloud(conf.cloud_voxel, static_cast<std::size_t>(conf.cloud_max_points));
  const Eigen::Matrix3d R_ecef_to_enu = T_ECEF_G.block<3, 3>(0, 0).transpose();
  const Eigen::Vector3d origin = T_ECEF_G.block<3, 1>(0, 3);
  for (const LidarPoseFrame& frame : lidar_poses) {
    if (frame.stamp < first_stamp - 0.2 || frame.stamp > last_stamp + 0.2) {
      continue;
    }
    for (std::size_t j = 0; j < frame.points_world.size(); ++j) {
      const Eigen::Vector3d ecef = T_map_ecef.block<3, 3>(0, 0) * frame.points_world[j] +
                                   T_map_ecef.block<3, 1>(0, 3);
      const Eigen::Vector3d enu = R_ecef_to_enu * (ecef - origin);
      cloud.add(enu, j < frame.intensity_world.size() ? frame.intensity_world[j] : 0.0f);
    }
  }
  CloudOutputInfo info;
  info.frame = "ENU";
  info.origin_ecef = origin;
  info.config = conf.path;
  info.mode = mode;
  if (!writeCloudMap(directory, cloud, info, &error)) {
    jo::logWarnF("cloud: %s", error.c_str());
    return;
  }
  jo::logInfoF("cloud: %zu point(s) -> %s/map.pcd", cloud.size(), directory.c_str());
}

// Dense map from the fused trajectory: each scan is transformed by the fused body pose.
// See writeGnssLidarCloudOnTrajectory below.
bool interpolateLidarBodyPose(const std::vector<LidarPoseFrame>& scans, double stamp,
                              const Eigen::Matrix4d& T_bl, Eigen::Matrix4d* out);

void writeGnssLidarCloudOnTrajectory(const Conf& conf, const std::string& repo_root,
                                     const std::vector<LidarPoseFrame>& lidar_poses,
                                     const std::vector<double>& pose_stamps,
                                     const std::vector<Eigen::Matrix4d>& pose_T,
                                     const Eigen::Matrix4d& T_ECEF_G, const char* mode) {
  if (conf.cloud_dir.empty() || lidar_poses.empty() || pose_stamps.empty() ||
      pose_stamps.size() != pose_T.size()) {
    return;
  }
  std::string error;
  const std::string directory =
      cloudRunDirectory(repo_root, conf.cloud_dir, configStem(conf.path), &error);
  if (directory.empty()) {
    jo::logWarnF("cloud: %s", error.c_str());
    return;
  }
  CloudAccumulator cloud(conf.cloud_voxel, static_cast<std::size_t>(conf.cloud_max_points));
  const Eigen::Matrix3d R_ecef_to_enu = T_ECEF_G.block<3, 3>(0, 0).transpose();
  const Eigen::Vector3d origin = T_ECEF_G.block<3, 1>(0, 3);
  Eigen::Matrix4d T_bl = Eigen::Matrix4d::Identity();
  for (int r = 0; r < 3; ++r) {
    for (int c = 0; c < 3; ++c) {
      T_bl(r, c) = conf.r_bl[r * 3 + c];
    }
    T_bl(r, 3) = conf.t_bl[r];
  }
  std::size_t used_scans = 0;
  std::size_t skipped_scans = 0;
  for (const LidarPoseFrame& frame : lidar_poses) {
    if (frame.points_body.empty()) {
      continue;
    }
    // Anchor each scan to the nearest fused epoch and keep mapper body-relative motion.
    std::size_t epoch_index = 0;
    if (pose_stamps.size() == 1) {
      if (std::fabs(frame.stamp - pose_stamps.front()) > 0.2) {
        ++skipped_scans;
        continue;
      }
      epoch_index = 0;
    } else {
      auto it = std::lower_bound(pose_stamps.begin(), pose_stamps.end(), frame.stamp);
      const std::size_t after = static_cast<std::size_t>(it - pose_stamps.begin());
      if (after == 0) {
        if (pose_stamps.front() - frame.stamp > 0.2) {
          ++skipped_scans;
          continue;
        }
        epoch_index = 0;
      } else if (after >= pose_stamps.size()) {
        if (frame.stamp - pose_stamps.back() > 0.2) {
          ++skipped_scans;
          continue;
        }
        epoch_index = pose_stamps.size() - 1;
      } else {
        epoch_index = (frame.stamp - pose_stamps[after - 1] <= pose_stamps[after] - frame.stamp)
                          ? after - 1
                          : after;
      }
    }
    Eigen::Matrix4d T_wb_epoch;
    if (!interpolateLidarBodyPose(lidar_poses, pose_stamps[epoch_index], T_bl, &T_wb_epoch)) {
      ++skipped_scans;
      continue;
    }
    // Re-pose the mapper's registered map points into the fused ECEF frame.
    // The correction is piecewise rigid per fused epoch.
    const Eigen::Matrix4d T_correction = pose_T[epoch_index] * T_wb_epoch.inverse();
    for (std::size_t j = 0; j < frame.points_world.size(); ++j) {
      const Eigen::Vector3d ecef = T_correction.block<3, 3>(0, 0) * frame.points_world[j] +
                                   T_correction.block<3, 1>(0, 3);
      const Eigen::Vector3d enu = R_ecef_to_enu * (ecef - origin);
      cloud.add(enu, j < frame.intensity_world.size() ? frame.intensity_world[j] : 0.0f);
    }
    ++used_scans;
  }
  CloudOutputInfo info;
  info.frame = "ENU";
  info.origin_ecef = origin;
  info.config = conf.path;
  info.mode = mode;
  if (!writeCloudMap(directory, cloud, info, &error)) {
    jo::logWarnF("cloud: %s", error.c_str());
    return;
  }
  jo::logInfoF("cloud: %zu point(s) from %zu scan(s) on the fused trajectory (skipped %zu) -> %s/map.pcd",
               cloud.size(), used_scans, skipped_scans, directory.c_str());
}

/// Append scans in [from, to) to a UI cloud at their fused body poses.
/// Intensity is kept for reflectivity colouring.
void appendFusedScanCloudEcef(const std::vector<LidarPoseFrame>& scans, std::size_t from,
                              std::size_t to, bool have_previous, double previous_stamp,
                              const Eigen::Matrix4d& previous_T, double current_stamp,
                              const Eigen::Matrix4d& current_T, const Eigen::Matrix4d& T_bl,
                              std::vector<float>* xyz, std::vector<float>* intensity) {
  if (xyz == nullptr || intensity == nullptr || scans.empty()) {
    return;
  }
  to = std::min(to, scans.size());
  for (std::size_t i = from; i < to; ++i) {
    const LidarPoseFrame& scan = scans[i];
    if (scan.points_world.empty()) {
      continue;
    }
    if (!have_previous && scan.stamp < current_stamp - 0.2) {
      continue;  // no fused pose before the first output epoch
    }
    // Piecewise-rigid mapper map correction anchored to the nearest fused epoch.
    // Re-poses registered world points rather than raw scan returns.
    const bool use_previous =
        have_previous && std::fabs(scan.stamp - previous_stamp) <=
                             std::fabs(scan.stamp - current_stamp);
    const double anchor_stamp = use_previous ? previous_stamp : current_stamp;
    const Eigen::Matrix4d& anchor_T = use_previous ? previous_T : current_T;
    Eigen::Matrix4d T_wb_anchor;
    if (!interpolateLidarBodyPose(scans, anchor_stamp, T_bl, &T_wb_anchor)) {
      continue;
    }
    const Eigen::Matrix4d T = anchor_T * T_wb_anchor.inverse();
    for (std::size_t j = 0; j < scan.points_world.size(); ++j) {
      const Eigen::Vector3d ecef = T.block<3, 3>(0, 0) * scan.points_world[j] +
                                   T.block<3, 1>(0, 3);
      xyz->push_back(static_cast<float>(ecef.x()));
      xyz->push_back(static_cast<float>(ecef.y()));
      xyz->push_back(static_cast<float>(ecef.z()));
      intensity->push_back(j < scan.intensity_world.size() ? scan.intensity_world[j] : 0.0f);
    }
  }
}

/// Append solved 10 Hz scan poses, keyed by raw scan stamp, to a UI cloud.
void appendSolvedScanCloudEcef(const std::vector<LidarPoseFrame>& scans, std::size_t from,
                               std::size_t to,
                               const std::unordered_map<double, Eigen::Matrix4d>& scan_poses,
                               std::vector<float>* xyz, std::vector<float>* intensity) {
  if (xyz == nullptr || intensity == nullptr) {
    return;
  }
  to = std::min(to, scans.size());
  for (std::size_t i = from; i < to; ++i) {
    const LidarPoseFrame& scan = scans[i];
    auto it = scan_poses.find(scan.stamp);
    if (it == scan_poses.end() || scan.points_body.empty()) {
      continue;
    }
    const Eigen::Matrix4d& T = it->second;
    for (std::size_t j = 0; j < scan.points_body.size(); ++j) {
      const Eigen::Vector3d ecef = T.block<3, 3>(0, 0) * scan.points_body[j] +
                                   T.block<3, 1>(0, 3);
      xyz->push_back(static_cast<float>(ecef.x()));
      xyz->push_back(static_cast<float>(ecef.y()));
      xyz->push_back(static_cast<float>(ecef.z()));
      intensity->push_back(j < scan.intensity.size() ? scan.intensity[j] : 0.0f);
    }
  }
}

/// Append the estimator's persistent keyframe map points as an ECEF display cloud.
/// Points are in the local ENU frame of T_ECEF_G with intensity in w.
void appendPersistentMapCloudEcef(const std::vector<Eigen::Vector4d>& points,
                                 const Eigen::Matrix4d& T_ECEF_G,
                                 const Eigen::Vector3d& centre_g, double radius,
                                 std::vector<float>* xyz, std::vector<float>* intensity) {
  if (xyz == nullptr || intensity == nullptr) return;
  const double radius_sq = radius > 0.0 ? radius * radius : 0.0;
  for (const Eigen::Vector4d& point : points) {
    if (radius_sq > 0.0 && (point.head<3>() - centre_g).squaredNorm() > radius_sq) continue;
    const Eigen::Vector3d ecef =
        T_ECEF_G.block<3, 3>(0, 0) * point.head<3>() + T_ECEF_G.block<3, 1>(0, 3);
    xyz->push_back(static_cast<float>(ecef.x()));
    xyz->push_back(static_cast<float>(ecef.y()));
    xyz->push_back(static_cast<float>(ecef.z()));
    intensity->push_back(static_cast<float>(point.w()));
  }
}

/// Accumulate persistent map points into a global voxel map.
/// The display map keeps the full route beyond the estimator's local radius.
void accumulatePersistentMapCloud(const std::vector<Eigen::Vector4d>& points,
                                  CloudAccumulator* cloud) {
  if (cloud == nullptr) return;
  for (const Eigen::Vector4d& point : points) {
    cloud->add(Eigen::Vector3d(point.x(), point.y(), point.z()), static_cast<float>(point.w()));
  }
}

void writeGnssLidarCloudFromMap(const Conf& conf, const std::string& repo_root,
                                const CloudAccumulator& cloud, const Eigen::Matrix4d& T_ECEF_G,
                                const char* mode) {
  if (conf.cloud_dir.empty() || cloud.empty()) return;
  std::string error;
  const std::string directory =
      cloudRunDirectory(repo_root, conf.cloud_dir, configStem(conf.path), &error);
  if (directory.empty()) {
    jo::logWarnF("cloud: %s", error.c_str());
    return;
  }
  CloudOutputInfo info;
  info.frame = "ENU";
  info.origin_ecef = T_ECEF_G.block<3, 1>(0, 3);
  info.config = conf.path;
  info.mode = mode;
  if (!writeCloudMap(directory, cloud, info, &error)) {
    jo::logWarnF("cloud: %s", error.c_str());
    return;
  }
  jo::logInfoF("cloud: %zu display map point(s) -> %s/map.pcd", cloud.size(),
               directory.c_str());
}

void writeGnssLidarCloudFromSolvedScans(
    const Conf& conf, const std::string& repo_root, const std::vector<LidarPoseFrame>& lidar_poses,
    const std::unordered_map<double, Eigen::Matrix4d>& scan_poses, const Eigen::Matrix4d& T_ECEF_G,
    const char* mode) {
  if (conf.cloud_dir.empty() || lidar_poses.empty() || scan_poses.empty()) {
    return;
  }
  std::string error;
  const std::string directory =
      cloudRunDirectory(repo_root, conf.cloud_dir, configStem(conf.path), &error);
  if (directory.empty()) {
    jo::logWarnF("cloud: %s", error.c_str());
    return;
  }
  std::vector<float> xyz;
  std::vector<float> intensity;
  appendSolvedScanCloudEcef(lidar_poses, 0, lidar_poses.size(), scan_poses, &xyz, &intensity);
  if (xyz.empty()) {
    return;
  }
  CloudAccumulator cloud(conf.cloud_voxel, static_cast<std::size_t>(conf.cloud_max_points));
  const Eigen::Matrix3d R_ecef_to_enu = T_ECEF_G.block<3, 3>(0, 0).transpose();
  const Eigen::Vector3d origin = T_ECEF_G.block<3, 1>(0, 3);
  for (std::size_t i = 0; i < xyz.size(); i += 3) {
    const Eigen::Vector3d ecef(xyz[i], xyz[i + 1], xyz[i + 2]);
    const Eigen::Vector3d enu = R_ecef_to_enu * (ecef - origin);
    cloud.add(enu, i / 3 < intensity.size() ? intensity[i / 3] : 0.0f);
  }
  CloudOutputInfo info;
  info.frame = "ENU";
  info.origin_ecef = origin;
  info.config = conf.path;
  info.mode = mode;
  if (!writeCloudMap(directory, cloud, info, &error)) {
    jo::logWarnF("cloud: %s", error.c_str());
    return;
  }
  jo::logInfoF("cloud: %zu point(s) from %zu solved 10 Hz scan state(s) -> %s/map.pcd",
               cloud.size(), scan_poses.size(), directory.c_str());
}

/// Mapper body pose at an arbitrary timestamp, interpolated between surrounding scans.
bool interpolateLidarBodyPose(const std::vector<LidarPoseFrame>& scans, double stamp,
                              const Eigen::Matrix4d& T_bl, Eigen::Matrix4d* out) {
  if (scans.empty() || out == nullptr) {
    return false;
  }
  auto it = std::lower_bound(scans.begin(), scans.end(), stamp,
                             [](const LidarPoseFrame& scan, double value) {
                               return scan.stamp < value;
                             });
  const Eigen::Matrix4d T_bl_inv = T_bl.inverse();
  if (it == scans.begin()) {
    *out = scans.front().pose * T_bl_inv;
    return out->allFinite();
  }
  if (it == scans.end()) {
    *out = scans.back().pose * T_bl_inv;
    return out->allFinite();
  }
  const LidarPoseFrame& after = *it;
  const LidarPoseFrame& before = *(it - 1);
  const double span = after.stamp - before.stamp;
  const double alpha =
      span > 1e-9 ? std::max(0.0, std::min(1.0, (stamp - before.stamp) / span)) : 0.0;
  const Eigen::Matrix4d T_before = before.pose * T_bl_inv;
  const Eigen::Matrix4d T_after = after.pose * T_bl_inv;
  const Eigen::Quaterniond q_before(T_before.block<3, 3>(0, 0));
  const Eigen::Quaterniond q_after(T_after.block<3, 3>(0, 0));
  const Eigen::Quaterniond q = q_before.slerp(alpha, q_after);
  out->setIdentity();
  out->block<3, 3>(0, 0) = q.normalized().toRotationMatrix();
  out->block<3, 1>(0, 3) =
      (1.0 - alpha) * T_before.block<3, 1>(0, 3) + alpha * T_after.block<3, 1>(0, 3);
  return out->allFinite();
}

/// One image in a local visual interval, with matches to the previous image.
/// T_wc_front is the epipolar front end's camera pose in its VO world.
struct VisualLocalFrame {
  double stamp = 0.0;
  Eigen::Matrix4d T_wc_front = Eigen::Matrix4d::Identity();
  std::vector<Eigen::Vector4d> matches;
  bool stationary = false;
};

/// Result of the local 20 Hz point-line BA in the camera frame.
struct LocalVisualBaResult {
  bool valid = false;
  Eigen::Matrix4d T_rel = Eigen::Matrix4d::Identity();
  double trans_sigma = 0.05;
  double rot_sigma = 0.00872664626;
  int frames = 0;
};

/// Run a local 20 Hz point-line BA over one GNSS interval and return one relative factor.
/// The first state is fixed at the previous low-rate camera pose.
bool runLocalVisualBa(const Conf& conf, const std::vector<VisualLocalFrame>& frames,
                      const Eigen::Matrix4d& T_Gc_anchor, const Eigen::Matrix4d& T_front_anchor,
                      bool have_front_anchor, double anchor_stamp, LocalVisualBaResult* out,
                      std::string* error) {
  if (out == nullptr) {
    return false;
  }
  *out = LocalVisualBaResult();
  if (frames.empty()) {
    if (error != nullptr) *error = "no image in the interval";
    return false;
  }
  const Eigen::Matrix4d& T_front_ref =
      have_front_anchor ? T_front_anchor : frames.front().T_wc_front;
  const Eigen::Matrix4d T_front_ref_inv = T_front_ref.inverse();

  VioOptions options;
  options.window = static_cast<int>(frames.size()) + 2;
  options.K << conf.camera.fx, 0.0, conf.camera.cx, 0.0, conf.camera.fy, conf.camera.cy, 0.0,
      0.0, 1.0;
  options.R_bc = Eigen::Matrix3d::Identity();
  options.t_bc = Eigen::Vector3d::Zero();
  options.bf = conf.camera.fx * conf.baseline;
  options.visual_sigma = conf.epipolar_vio_visual_sigma;
  options.visual_only = true;
  options.vo_anchor = false;
  options.anchor_per_frame = false;
  options.marginalize = false;
  options.full_slide = false;
  options.fix_oldest = true;
  options.fix_biases = true;
  options.initial_bg = Eigen::Vector3d::Zero();
  options.initial_ba = Eigen::Vector3d::Zero();
  options.bias_prior_sigma = 0.05;
  options.gnss = false;
  // Enable the point-line and visual-relative blocks for this camera-only window.
  options.lidar = true;
  options.lvi_visual = true;
  VioWindow window(options);

  const std::vector<VioImuSample> no_imu;
  VioInput anchor;
  anchor.stamp = anchor_stamp;
  anchor.T_wc = T_Gc_anchor;
  window.addFrame(anchor, no_imu);

  for (std::size_t k = 0; k < frames.size(); ++k) {
    const VisualLocalFrame& frame = frames[k];
    VioInput input;
    input.stamp = frame.stamp;
    input.T_wc = T_Gc_anchor * (T_front_ref_inv * frame.T_wc_front);
    input.matches = frame.matches;
    input.stationary = frame.stationary;
    input.has_visual_relative = true;
    if (k == 0) {
      input.visual_relative = T_front_ref_inv * frames.front().T_wc_front;
    } else {
      input.visual_relative =
          frames[k - 1].T_wc_front.inverse() * frames[k].T_wc_front;
    }
    input.visual_relative_trans_sigma = conf.lvi_visual_trans_sigma > 0.0
                                            ? conf.lvi_visual_trans_sigma
                                            : 0.05;
    input.visual_relative_rot_sigma =
        conf.lvi_visual_rot_deg * 3.14159265358979323846 / 180.0;
    window.addFrame(input, no_imu);
  }

  const VioState& state = window.state();
  if (!state.valid) {
    if (error != nullptr) *error = "local visual BA produced no state";
    return false;
  }
  const Eigen::Matrix4d T_rel = T_Gc_anchor.inverse() * state.T_wc;
  if (!T_rel.allFinite() || T_rel.block<3, 1>(0, 3).norm() > 200.0 ||
      T_rel.block<3, 3>(0, 0).determinant() < 0.5) {
    if (error != nullptr) *error = "local visual BA relative pose is not finite";
    return false;
  }
  const double rot_var =
      std::max(0.0, (state.pose_cov(0, 0) + state.pose_cov(1, 1) + state.pose_cov(2, 2)) / 3.0);
  const double trans_var =
      std::max(0.0, (state.pose_cov(3, 3) + state.pose_cov(4, 4) + state.pose_cov(5, 5)) / 3.0);
  double rot_sigma = std::sqrt(rot_var) * 2.0;
  double trans_sigma = std::sqrt(trans_var) * 2.0;
  rot_sigma = std::max(0.003, std::min(rot_sigma, 0.05));
  trans_sigma = std::max(0.02, std::min(trans_sigma, 0.50));
  out->valid = true;
  out->T_rel = T_rel;
  out->trans_sigma = trans_sigma;
  out->rot_sigma = rot_sigma;
  out->frames = static_cast<int>(frames.size());
  return true;
}

/// Result of the local high-rate LiDAR BA: relative body pose and compressed sigmas.
struct LocalLidarBaResult {
  bool valid = false;
  Eigen::Matrix4d T_rel = Eigen::Matrix4d::Identity();
  double trans_sigma = 0.05;
  double rot_sigma = 0.00872664626;
  int scans = 0;
};

/// Run a local 10 Hz LiDAR BA over one 1 Hz interval and return a relative-pose factor.
/// The interval is bracketed by synthetic frames at the low-rate epoch stamps.
bool runLocalLidarBa(const Conf& conf, const std::vector<LidarPoseFrame>& scans,
                     const std::vector<std::size_t>& scan_indices,
                     const Eigen::Matrix4d& T_Gb_anchor, const Eigen::Vector3d& v_Gb_anchor,
                     const Eigen::Matrix4d& T_bl, const std::vector<ImuSample>& imu,
                     double anchor_stamp, double end_stamp, LocalLidarBaResult* out,
                     std::string* error) {
  if (out == nullptr) {
    return false;
  }
  *out = LocalLidarBaResult();
  if (scan_indices.empty()) {
    if (error != nullptr) *error = "no scan in the interval";
    return false;
  }
  if (!(end_stamp > anchor_stamp + 1e-6)) {
    if (error != nullptr) *error = "non-positive interval";
    return false;
  }

  // Mapper body poses: T_bl is body <- LiDAR, so T_wb = T_wl * T_bl^-1.
  const Eigen::Matrix4d T_bl_inv = T_bl.inverse();
  std::vector<Eigen::Matrix4d> T_wb(scan_indices.size());
  for (std::size_t k = 0; k < scan_indices.size(); ++k) {
    T_wb[k] = scans[scan_indices[k]].pose * T_bl_inv;
  }
  Eigen::Matrix4d T_wb_anchor_epoch = T_wb.front();
  const bool have_anchor_pose =
      interpolateLidarBodyPose(scans, anchor_stamp - conf.imu.time_shift, T_bl,
                               &T_wb_anchor_epoch);
  const Eigen::Matrix4d& T_ref = T_wb_anchor_epoch;
  const Eigen::Matrix4d T_ref_inv = T_ref.inverse();
  const auto initialPose = [&](const Eigen::Matrix4d& T_wb_scan) {
    return T_Gb_anchor * (T_ref_inv * T_wb_scan);
  };

  // Local frames: [anchor, scans..., end?]; end is synthetic only when needed.
  const double last_scan_stamp = scans[scan_indices.back()].stamp + conf.imu.time_shift;
  const bool add_end = last_scan_stamp < end_stamp - 1e-3;
  const int local_frames = static_cast<int>(scan_indices.size()) + 1 + (add_end ? 1 : 0);

  VioOptions options;
  options.window = std::max(2, local_frames + 1);
  options.R_bc = Eigen::Matrix3d::Identity();
  options.t_bc = Eigen::Vector3d::Zero();
  options.bf = 1.0;
  options.lidar = true;
  options.joint_lidar_map = true;
  options.joint_lidar_voxel = 0.5;
  options.joint_lidar_max_points = std::max(50, std::min(conf.lidar_window_points, 200));
  options.joint_lidar_sigma = conf.lidar_window_point_sigma;
  options.joint_lidar_huber_delta = 3.0;
  options.lidar_relative_body = true;
  options.vo_anchor = false;
  options.anchor_per_frame = false;
  options.marginalize = false;
  options.full_slide = false;
  options.fix_oldest = true;
  // Strict local coupling includes IMU preintegration and locally estimated biases.
  // Anchor velocity comes from the low-rate state.
  options.visual_only = !conf.lidar_local_imu;
  options.use_initial_velocity = conf.lidar_local_imu;
  options.initial_velocity = v_Gb_anchor;
  options.fix_biases = false;
  options.initial_bg = Eigen::Vector3d::Zero();
  options.initial_ba = Eigen::Vector3d::Zero();
  options.bias_prior_sigma = 0.10;
  options.gnss = false;
  if (conf.lidar_local_imu) {
    options.calib = ORB_SLAM3::IMU::Calib(
        Sophus::SE3f(Eigen::Matrix3f::Identity(), Eigen::Vector3f::Zero()),
        static_cast<float>(conf.imu.noise_gyro), static_cast<float>(conf.imu.noise_acc),
        static_cast<float>(conf.imu.gyro_walk), static_cast<float>(conf.imu.acc_walk));
  }
  VioWindow window(options);

  std::vector<VioImuSample> samples;
  if (conf.lidar_local_imu) {
    auto it = std::lower_bound(imu.begin(), imu.end(), anchor_stamp,
                               [](const ImuSample& sample, double stamp) {
                                 return sample.stamp < stamp;
                               });
    for (; it != imu.end() && it->stamp <= end_stamp + 1e-9; ++it) {
      if (it->stamp <= anchor_stamp + 1e-9) {
        continue;
      }
      VioImuSample sample;
      sample.stamp = it->stamp;
      sample.accel = Eigen::Vector3d(it->accel.x, it->accel.y, it->accel.z);
      sample.gyro = Eigen::Vector3d(it->gyro.x, it->gyro.y, it->gyro.z);
      samples.push_back(sample);
    }
  }

  VioInput anchor_input;
  anchor_input.stamp = anchor_stamp;
  anchor_input.T_wc = T_Gb_anchor;
  window.addFrame(anchor_input, samples);

  for (std::size_t k = 0; k < scan_indices.size(); ++k) {
    const LidarPoseFrame& scan = scans[scan_indices[k]];
    const double stamp = scan.stamp + conf.imu.time_shift;
    if (stamp <= anchor_stamp + 1e-6 || stamp > end_stamp + 1e-6) {
      continue;
    }
    VioInput input;
    input.stamp = stamp;
    input.T_wc = initialPose(T_wb[k]);
    input.lidar_scan_body = scan.points_body;
    input.lidar_scan_intensity = scan.intensity;
    // Mapper relative pose is the local motion prior; k=0 anchors the chain to the epoch state.
    // Internal factors keep the 10 Hz shape with loose sigmas.
    if (k == 0 && have_anchor_pose) {
      input.has_lidar_relative = true;
      input.lidar_relative = T_ref_inv * T_wb.front();
      input.lidar_relative_trans_sigma = 0.20;
      input.lidar_relative_rot_sigma = 0.017453292519943295;
    } else if (k > 0) {
      input.has_lidar_relative = true;
      input.lidar_relative = T_wb[k - 1].inverse() * T_wb[k];
      input.lidar_relative_trans_sigma = 0.20;
      input.lidar_relative_rot_sigma = 0.017453292519943295;
    }
    window.addFrame(input, samples);
  }

  if (add_end) {
    Eigen::Matrix4d T_wb_end = T_wb.back();
    const bool have_end_pose =
        interpolateLidarBodyPose(scans, end_stamp - conf.imu.time_shift, T_bl, &T_wb_end);
    VioInput end_input;
    end_input.stamp = end_stamp;
    end_input.T_wc = initialPose(T_wb_end);
    if (have_end_pose) {
      end_input.has_lidar_relative = true;
      end_input.lidar_relative = T_wb.back().inverse() * T_wb_end;
      end_input.lidar_relative_trans_sigma = 0.20;
      end_input.lidar_relative_rot_sigma = 0.017453292519943295;
    }
    window.addFrame(end_input, samples);
  }

  const VioState& state = window.state();
  if (!state.valid) {
    if (error != nullptr) *error = "local BA produced no state";
    return false;
  }
  const Eigen::Matrix4d T_rel = T_Gb_anchor.inverse() * state.T_wc;
  const Eigen::Matrix3d R_rel = T_rel.block<3, 3>(0, 0);
  const Eigen::Vector3d t_rel = T_rel.block<3, 1>(0, 3);
  if (!T_rel.allFinite() || t_rel.norm() > 200.0 || R_rel.determinant() < 0.5) {
    if (error != nullptr) *error = "local BA relative pose is not finite";
    return false;
  }

  const double rot_var =
      std::max(0.0, (state.pose_cov(0, 0) + state.pose_cov(1, 1) + state.pose_cov(2, 2)) / 3.0);
  const double trans_var =
      std::max(0.0, (state.pose_cov(3, 3) + state.pose_cov(4, 4) + state.pose_cov(5, 5)) / 3.0);
  // The joint map is built in the same solve, so its marginal is optimistic.
  // Inflate and clamp sigmas so one interval cannot override DD/IMU.
  double rot_sigma = std::sqrt(rot_var) * 2.0;
  double trans_sigma = std::sqrt(trans_var) * 2.0;
  rot_sigma = std::max(0.002, std::min(rot_sigma, 0.05));
  trans_sigma = std::max(0.01, std::min(trans_sigma, 0.50));

  out->valid = true;
  out->T_rel = T_rel;
  out->trans_sigma = trans_sigma;
  out->rot_sigma = rot_sigma;
  out->scans = static_cast<int>(scan_indices.size());
  return true;
}


/// Run a multi-epoch GNSS+IMU window to obtain a smoothed absolute trajectory.
/// Serves as the initializer for the 4 s visual/LiDAR routes.
static bool runGiSmoothedWindow(
    const Conf& conf, const std::vector<GnssDdEpoch>& epochs,
    const std::vector<ImuSample>& imu,
    const std::vector<Eigen::Vector3d>& bootstrap_positions,
    std::vector<Eigen::Vector3d>* out_positions, std::string* error,
    const std::atomic<bool>* cancel = nullptr,
    const std::function<void(std::size_t, const Eigen::Vector3d&)>* on_position = nullptr) {
  if (out_positions == nullptr) return false;
  if (epochs.empty() || bootstrap_positions.size() != epochs.size() || imu.empty()) {
    if (error != nullptr) *error = "GI smoothed initializer: inconsistent inputs";
    return false;
  }
  if (cancel != nullptr && cancel->load()) {
    if (error != nullptr) *error = "cancelled";
    return false;
  }
  const bool gi_marginalize = conf.gnss_gi_marginalize;
  const bool gi_fix_biases = conf.gnss_gi_init_fix_biases;
  const double gi_imu_shift = conf.gnss_gi_init_imu_time_shift;
  const double gi_code_huber = conf.gnss_gi_init_code_huber > 0.0
                                   ? conf.gnss_gi_init_code_huber
                                   : conf.gnss_code_huber;
  const double gi_weight = conf.gnss_gi_init_weight > 0.0 ? conf.gnss_gi_init_weight
                                                          : conf.gnss_weight;
  const double gi_phase_sigma = conf.gnss_gi_init_phase_sigma > 0.0
                                    ? conf.gnss_gi_init_phase_sigma
                                    : conf.gnss_phase_sigma;
  const double gi_phase_scale =
      (gi_phase_sigma > 0.0 && conf.gnss_phase_sigma > 0.0)
          ? gi_phase_sigma / conf.gnss_phase_sigma
          : 1.0;
  std::vector<GnssDdEpoch> gi_epochs = epochs;
  if (std::fabs(gi_phase_scale - 1.0) > 1e-9) {
    for (GnssDdEpoch& ep : gi_epochs) {
      for (VioGnssPhase& ph : ep.phase) ph.sigma *= gi_phase_scale;
    }
  }
  // Run the GNSS-only bootstrap with the GI parameters and scaled phase sigmas.
  // Its first position is the GI window's fixed gauge.
  Conf gi_conf = conf;
  gi_conf.gnss_weight = gi_weight;
  gi_conf.gnss_code_huber = gi_code_huber;
  gi_conf.gnss_phase_sigma = gi_phase_sigma;
  std::vector<Eigen::Vector3d> gi_bootstrap;
  std::vector<Eigen::Matrix4d> gi_bootstrap_poses;
  bool gi_cancelled = false;
  std::string gi_boot_error;
  if (!runGnssOnlyWindow(gi_conf, gi_epochs, nullptr, nullptr, cancel, &gi_bootstrap,
                         &gi_bootstrap_poses, &gi_cancelled, &gi_boot_error)) {
    if (error != nullptr) *error = "GI smoothed initializer bootstrap: " + gi_boot_error;
    return false;
  }
  if (gi_cancelled || (cancel != nullptr && cancel->load())) {
    if (error != nullptr) *error = "cancelled";
    return false;
  }
  if (gi_bootstrap.size() != epochs.size()) {
    if (error != nullptr) *error = "GI smoothed initializer bootstrap did not cover every epoch";
    return false;
  }
  const Eigen::Vector3d origin_ecef = gi_bootstrap.front();
  const jo::Geodetic origin_geodetic = jo::ecefToGeodetic(origin_ecef);
  const Eigen::Matrix3d R_enu = jo::enuToEcefRotation(origin_geodetic);
  Eigen::Matrix4d T_ECEF_G = Eigen::Matrix4d::Identity();
  T_ECEF_G.block<3, 3>(0, 0) = R_enu;
  T_ECEF_G.block<3, 1>(0, 3) = origin_ecef;

  Eigen::Matrix3d R_G_body;
  std::string attitude_detail;
  if (!initialAttitudeForRoute(imu, gi_epochs, gi_bootstrap, origin_ecef, R_enu,
                               &R_G_body, &attitude_detail)) {
    if (error != nullptr) *error = "GI smoothed initializer: insufficient initialization data";
    return false;
  }

  Eigen::Vector3d accel_sum = Eigen::Vector3d::Zero();
  Eigen::Vector3d gyro_sum = Eigen::Vector3d::Zero();
  std::size_t static_count = 0;
  for (const ImuSample& sample : imu) {
    if (sample.stamp < epochs.front().stamp) continue;
    if (sample.stamp > epochs.front().stamp + 2.0) break;
    accel_sum += Eigen::Vector3d(sample.accel.x, sample.accel.y, sample.accel.z);
    gyro_sum += Eigen::Vector3d(sample.gyro.x, sample.gyro.y, sample.gyro.z);
    ++static_count;
  }
  Eigen::Vector3d accel_mean = Eigen::Vector3d::Zero();
  Eigen::Vector3d gyro_mean = Eigen::Vector3d::Zero();
  if (static_count > 0) {
    accel_mean = accel_sum / static_cast<double>(static_count);
    gyro_mean = gyro_sum / static_cast<double>(static_count);
  }

  VioOptions vio_options;
  vio_options.window = gi_marginalize
                           ? std::max(2, conf.gnss_gi_frames)
                           : std::max(2, std::min(conf.gnss_window, 32));
  vio_options.R_bc = Eigen::Matrix3d::Identity();
  vio_options.t_bc = Eigen::Vector3d::Zero();
  vio_options.bf = 1.0;
  vio_options.visual_only = false;
  vio_options.vo_anchor = false;
  vio_options.anchor_per_frame = false;
  vio_options.marginalize = gi_marginalize;
  vio_options.full_slide = false;
  if (gi_marginalize) {
    vio_options.allow_large_marginalize_window = true;
    vio_options.high_rate_block_schur = false;
    vio_options.fix_oldest = true;
    vio_options.fix_oldest_stationary = true;
    vio_options.carry_slide_velocity_bias_prior = true;
    vio_options.slide_velocity_sigma = 0.05;
    vio_options.fix_biases = gi_fix_biases;
    vio_options.initial_bg = gi_fix_biases ? gyro_mean : Eigen::Vector3d::Zero();
    vio_options.initial_ba =
        gi_fix_biases
            ? Eigen::Vector3d(accel_mean - Eigen::Vector3d(0.0, 0.0, conf.imu.gravity))
            : Eigen::Vector3d::Zero();
  } else {
    vio_options.fix_biases = gi_fix_biases;
    vio_options.initial_bg = Eigen::Vector3d::Zero();
    vio_options.initial_ba = Eigen::Vector3d::Zero();
  }
  vio_options.bias_prior_sigma = 0.1;
  vio_options.gnss = true;
  vio_options.gnss_weight = gi_weight;
  vio_options.gnss_code_huber_delta = gi_code_huber;
  vio_options.gnss_position_sigma = 0.0;
  vio_options.gnss_yaw_sigma = 0.0;
  vio_options.gnss_float_ambiguity = conf.gnss_float_ambiguity;
  vio_options.gnss_phase_gate = 1.0;
  vio_options.gnss_ambiguity_prior_sigma = conf.gnss_ambiguity_prior;
  applyGnssGateOverrides(conf, &vio_options);
  vio_options.gnss_lever =
      Eigen::Vector3d(conf.gnss_lever[0], conf.gnss_lever[1], conf.gnss_lever[2]);
  vio_options.calib = ORB_SLAM3::IMU::Calib(
      Sophus::SE3f(Eigen::Matrix3f::Identity(), Eigen::Vector3f::Zero()),
      static_cast<float>(conf.imu.noise_gyro), static_cast<float>(conf.imu.noise_acc),
      static_cast<float>(conf.imu.gyro_walk), static_cast<float>(conf.imu.acc_walk));
  VioWindow window(vio_options);
  window.setWorldToEcef(T_ECEF_G);

  out_positions->assign(epochs.size(), Eigen::Vector3d::Zero());
  bool have_previous = false;
  double previous_stamp = 0.0;
  Eigen::Vector3d previous_position_g = Eigen::Vector3d::Zero();
  Eigen::Vector3d bg = vio_options.initial_bg;
  bool any_valid = false;
  for (std::size_t i = 0; i < epochs.size(); ++i) {
    if (cancel != nullptr && cancel->load()) {
      if (error != nullptr) *error = "cancelled";
      return false;
    }
    const GnssDdEpoch& gi_epoch = gi_epochs[i];
    const double sensor_stamp = gi_epoch.stamp + gi_imu_shift;
    std::vector<VioImuSample> samples;
    if (have_previous && sensor_stamp > previous_stamp) {
      auto it = std::lower_bound(imu.begin(), imu.end(), previous_stamp,
                                 [](const ImuSample& sample, double stamp) {
                                   return sample.stamp < stamp;
                                 });
      double last_sample_stamp = previous_stamp;
      for (; it != imu.end() && it->stamp <= sensor_stamp; ++it) {
        if (it->stamp <= previous_stamp + 1e-9) continue;
        VioImuSample sample;
        sample.stamp = it->stamp;
        sample.accel = Eigen::Vector3d(it->accel.x, it->accel.y, it->accel.z);
        sample.gyro = Eigen::Vector3d(it->gyro.x, it->gyro.y, it->gyro.z);
        samples.push_back(sample);
        const double dt = std::max(0.0, it->stamp - last_sample_stamp);
        R_G_body = R_G_body * expSO3((sample.gyro - bg) * dt);
        last_sample_stamp = it->stamp;
      }
    }
    const Eigen::Vector3d p_G = R_enu.transpose() * (gi_bootstrap[i] - origin_ecef);
    double speed = 0.0;
    if (have_previous) {
      const double dt = std::max(1e-6, sensor_stamp - previous_stamp);
      speed = (p_G - previous_position_g).norm() / dt;
    }
    const bool stationary = have_previous && speed < 0.10;
    VioInput input;
    input.stamp = sensor_stamp;
    input.T_wc = Eigen::Matrix4d::Identity();
    input.T_wc.block<3, 3>(0, 0) = R_G_body;
    input.T_wc.block<3, 1>(0, 3) = p_G;
    input.stationary = stationary;
    if (conf.gnss_code) input.gnss_code = gi_epoch.code;
    if (conf.gnss_phase) input.gnss_phase = gi_epoch.phase;
    window.addFrame(input, samples);
    const VioState& state = window.state();
    if (state.valid) {
      const Eigen::Matrix4d T_ECEF_body = T_ECEF_G * state.T_wc;
      (*out_positions)[i] = T_ECEF_body.block<3, 1>(0, 3);
      R_G_body = state.T_wc.block<3, 3>(0, 0);
      bg = state.bg;
      any_valid = true;
    } else {
      (*out_positions)[i] = have_previous ? (T_ECEF_G.block<3, 1>(0, 3) +
                                             T_ECEF_G.block<3, 3>(0, 0) * previous_position_g)
                                          : gi_bootstrap[i];
    }
    if (on_position != nullptr) (*on_position)(i, (*out_positions)[i]);
    previous_position_g = p_G;
    previous_stamp = sensor_stamp;
    have_previous = true;
  }
  if (!any_valid) {
    if (error != nullptr) *error = "GI smoothed initializer: no valid state";
    return false;
  }
  return true;
}

/// Streams chronologically smoothed GI positions to the 4 s route.
class GiSmoothedProvider {
 public:
  GiSmoothedProvider(const Conf& conf, const std::vector<GnssDdEpoch>& epochs,
                     const std::vector<ImuSample>& imu,
                     const std::vector<Eigen::Vector3d>& bootstrap_positions)
      : conf_(conf),
        epochs_(epochs),
        imu_(imu),
        bootstrap_positions_(bootstrap_positions),
        positions_(epochs.size(), Eigen::Vector3d::Zero()) {}
  ~GiSmoothedProvider() {
    cancel();
    join();
  }
  GiSmoothedProvider(const GiSmoothedProvider&) = delete;
  GiSmoothedProvider& operator=(const GiSmoothedProvider&) = delete;

  void start() {
    if (worker_.joinable()) return;
    worker_ = std::thread([this]() { workerMain(); });
  }
  void cancel() { cancel_.store(true); }
  void join() {
    if (worker_.joinable()) worker_.join();
  }
  bool done() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return done_;
  }
  bool failed() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return !error_.empty();
  }
  std::string errorText() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return error_;
  }
  bool waitForCount(std::size_t count, const std::atomic<bool>* external_cancel,
                    std::string* error) {
    std::unique_lock<std::mutex> lock(mutex_);
    while (produced_ < count && !done_ && !cancel_.load()) {
      if (external_cancel != nullptr && external_cancel->load()) {
        if (error != nullptr) *error = "cancelled";
        return false;
      }
      cv_.wait_for(lock, std::chrono::milliseconds(50));
    }
    if (produced_ >= count) return true;
    if (error != nullptr) {
      *error = error_.empty() ? (cancel_.load() ? "cancelled" : "GI smoother ended early")
                              : error_;
    }
    return false;
  }
  bool waitForMore(std::size_t previous, std::size_t* produced,
                   const std::atomic<bool>* external_cancel, std::string* error) {
    std::unique_lock<std::mutex> lock(mutex_);
    while (produced_ <= previous && !done_ && !cancel_.load()) {
      if (external_cancel != nullptr && external_cancel->load()) {
        if (error != nullptr) *error = "cancelled";
        return false;
      }
      cv_.wait_for(lock, std::chrono::milliseconds(50));
    }
    if (produced != nullptr) *produced = produced_;
    if (produced_ > previous) return true;
    if (error != nullptr) {
      *error = error_.empty() ? (cancel_.load() ? "cancelled" : "GI smoother ended early")
                              : error_;
    }
    return false;
  }
  bool copyPrefix(std::size_t count, std::vector<Eigen::Vector3d>* out,
                  const std::atomic<bool>* external_cancel, std::string* error) {
    if (out == nullptr) return false;
    if (!waitForCount(count, external_cancel, error)) return false;
    std::lock_guard<std::mutex> lock(mutex_);
    out->assign(positions_.begin(),
                positions_.begin() + static_cast<std::ptrdiff_t>(count));
    return true;
  }
  bool position(std::size_t index, Eigen::Vector3d* out,
                const std::atomic<bool>* external_cancel, std::string* error) {
    if (out == nullptr) return false;
    if (!waitForCount(index + 1, external_cancel, error)) return false;
    std::lock_guard<std::mutex> lock(mutex_);
    *out = positions_[index];
    return true;
  }

 private:
  void workerMain() {
    std::vector<Eigen::Vector3d> worker_positions;
    std::string error;
    const std::function<void(std::size_t, const Eigen::Vector3d&)> callback =
        [this](std::size_t index, const Eigen::Vector3d& value) {
          std::lock_guard<std::mutex> lock(mutex_);
          if (index < positions_.size()) {
            positions_[index] = value;
            if (index + 1 > produced_) produced_ = index + 1;
          }
          cv_.notify_all();
        };
    const bool ok = runGiSmoothedWindow(conf_, epochs_, imu_, bootstrap_positions_,
                                        &worker_positions, &error, &cancel_, &callback);
    {
      std::lock_guard<std::mutex> lock(mutex_);
      done_ = true;
      if (!ok) {
        error_ = error.empty() ? (cancel_.load() ? "cancelled" : "GI smoother failed") : error;
      }
    }
    cv_.notify_all();
  }

  Conf conf_;
  const std::vector<GnssDdEpoch>& epochs_;
  const std::vector<ImuSample>& imu_;
  const std::vector<Eigen::Vector3d>& bootstrap_positions_;
  std::vector<Eigen::Vector3d> positions_;
  mutable std::mutex mutex_;
  std::condition_variable cv_;
  std::size_t produced_ = 0;
  bool done_ = false;
  std::string error_;
  std::atomic<bool> cancel_{false};
  std::thread worker_;
};

/// Waits for the GI stream prefix that yields the same strict GNSS course.
static bool initialAttitudeStreaming(GiSmoothedProvider* provider,
                                     const std::vector<ImuSample>& imu,
                                     const std::vector<GnssDdEpoch>& epochs,
                                     const Eigen::Vector3d& origin_ecef,
                                     const Eigen::Matrix3d& R_enu,
                                     const std::atomic<bool>* cancel,
                                     Eigen::Matrix3d* R_G_body, std::string* detail,
                                     bool* cancelled) {
  if (cancelled != nullptr) *cancelled = false;
  if (provider == nullptr || epochs.size() < 2 || R_G_body == nullptr) return false;
  const double first_stamp = epochs.front().stamp;
  const double accel_until = first_stamp + 2.0;
  Eigen::Vector3d accel_sum = Eigen::Vector3d::Zero();
  std::size_t accel_count = 0;
  for (const ImuSample& sample : imu) {
    if (sample.stamp < first_stamp) continue;
    if (sample.stamp > accel_until) break;
    accel_sum += Eigen::Vector3d(sample.accel.x, sample.accel.y, sample.accel.z);
    ++accel_count;
  }
  Eigen::Matrix3d R0 = Eigen::Matrix3d::Identity();
  if (accel_count > 0) {
    const Eigen::Vector3d g_body = -(accel_sum / static_cast<double>(accel_count));
    if (g_body.norm() > 5.0 && g_body.norm() < 15.0) {
      R0 = Eigen::Quaterniond::FromTwoVectors(
               g_body.normalized(), Eigen::Vector3d(0.0, 0.0, -1.0))
               .toRotationMatrix();
    }
  }
  std::size_t previous = 0;
  std::vector<Eigen::Vector3d> prefix;
  std::string error;
  while (true) {
    if (cancel != nullptr && cancel->load()) {
      if (cancelled != nullptr) *cancelled = true;
      return false;
    }
    std::size_t available = 0;
    const bool advanced = provider->waitForMore(previous, &available, cancel, &error);
    if (cancel != nullptr && cancel->load()) {
      if (cancelled != nullptr) *cancelled = true;
      return false;
    }
    if (!advanced) {
      if (!provider->failed() && provider->done()) {
        std::vector<Eigen::Vector3d> all;
        if (provider->copyPrefix(epochs.size(), &all, cancel, &error)) {
          return initialAttitudeForRoute(imu, epochs, all, origin_ecef, R_enu, R_G_body,
                                         detail);
        }
      }
      if (cancelled != nullptr && error == "cancelled") *cancelled = true;
      return false;
    }
    previous = available;
    if (available < std::min<std::size_t>(48, epochs.size())) continue;
    if (!provider->copyPrefix(available, &prefix, cancel, &error)) continue;
    std::vector<double> stamps(available);
    std::vector<Eigen::Vector3d> enu(available);
    for (std::size_t i = 0; i < available; ++i) {
      stamps[i] = epochs[i].stamp;
      enu[i] = R_enu.transpose() * (prefix[i] - origin_ecef);
    }
    Eigen::Matrix3d candidate;
    std::string attempt;
    if (estimateInitialAttitude(imu, stamps, enu, R0, &candidate, &attempt, 4.0, 12.0, 1.0,
                                2.0)) {
      *R_G_body = candidate;
      if (detail != nullptr) *detail = attempt;
      return true;
    }
  }
}

RunResult runGnssInertialEpipolarConf(const Conf& conf, const std::string& repo_root,
                                     const std::string& solution,
                                     void (*progress)(const ProgressInfo&, void*),
                                     void* progress_user, const std::atomic<bool>* cancel) {
  RunResult result;
  const auto started = std::chrono::steady_clock::now();
  std::string error;
  constexpr double kPi = 3.14159265358979323846;
  const bool use_lidar = (conf.mode == Mode::kGnssInertialLidarEpipolar);
  const bool local_ba = conf.lidar_local_ba && use_lidar;
  const bool visual_local_ba = conf.visual_local_ba;
  // Strict 4 s GVLI: one state per 10 Hz LiDAR scan.
  // 20 Hz image matches and 1 Hz DD are interpolated between scan states.
  const bool high_rate4s = conf.gnss_lidar_4s_window && use_lidar;
  const bool high_rate_visual = conf.gnss_visual_4s_window && !use_lidar;
  // The front end tracks every 20 Hz image; only matched observations enter the graph.
  std::vector<FrameRef> left;
  if (!collectFrames(conf, &left, &error)) {
    result.error = "frames: " + error;
    return result;
  }
  std::vector<FrameRef> right;
  if (!collectFramesRight(conf, &right, &error)) {
    result.error = "right frames: " + error;
    return result;
  }
  std::vector<int> right_for;
  pairStereoFrames(left, right, &right_for);
  jo::logInfoF("gnss-ie: %zu left frame(s), %zu right, %zu paired", left.size(), right.size(),
               right_for.size());

  std::vector<GnssDdEpoch> all_epochs;
  if (!prepareEpochs(conf, &all_epochs, &error)) {
    result.error = "gnss dd: " + error;
    return result;
  }
  std::vector<GnssDdEpoch> epochs;
  if (!selectEpochs(conf, all_epochs, &epochs, &error)) {
    result.error = "gnss selection: " + error;
    return result;
  }
  std::vector<ImuSample> imu;
  if (!collectImu(conf, &imu, &error) || imu.empty()) {
    result.error = "gnss-ie: " + (error.empty() ? std::string("no IMU samples") : error);
    return result;
  }

  std::vector<Eigen::Vector3d> initial_positions;
  std::vector<Eigen::Matrix4d> initial_poses;
  bool init_cancelled = false;
  if (!runGnssOnlyWindow(conf, epochs, nullptr, nullptr, cancel, &initial_positions,
                         &initial_poses, &init_cancelled, &error)) {
    result.error = "gnss-ie initialisation: " + error;
    return result;
  }
  if (initial_positions.size() != epochs.size()) {
    result.error = "gnss-ie initialisation: the GNSS window did not cover every epoch";
    return result;
  }
  if (init_cancelled) {
    result.cancelled = true;
    return result;
  }
  const bool streaming_gi = conf.gnss_gi_init && conf.gnss_gi_streaming &&
                           (high_rate4s || high_rate_visual);
  const auto gi_started = std::chrono::steady_clock::now();
  std::unique_ptr<GiSmoothedProvider> gi_provider;
  if (streaming_gi) {
    gi_provider = std::make_unique<GiSmoothedProvider>(conf, epochs, imu, initial_positions);
    gi_provider->start();
  } else if (conf.gnss_gi_init) {
    std::vector<Eigen::Vector3d> gi_positions;
    std::string gi_error;
    if (runGiSmoothedWindow(conf, epochs, imu, initial_positions, &gi_positions, &gi_error)) {
      initial_positions = std::move(gi_positions);
      jo::logInfoF("gnss-ie: GI smoothed initializer %.1f s",
                   std::chrono::duration<double>(std::chrono::steady_clock::now() - gi_started).count());
    } else {
      jo::logWarnF("gnss-ie: GI smoothed initializer failed (%s); using bootstrap",
                   gi_error.c_str());
    }
  }

  // This 4 s branch loads scans lazily and uses the online persistent map.
  std::vector<LidarPoseFrame> lidar_poses;
  std::vector<LidarPoseFrame> display_poses;
  bool use_mapper_display = false;
  if (use_lidar && !high_rate4s && !high_rate_visual) {
    if (!buildLidarPoses(conf, &lidar_poses, &error)) {
      result.error = "gnss-ile LiDAR: " + error;
      return result;
    }
    jo::logInfoF("gnss-ile: %zu LiDAR scan pose(s), %.1f .. %.1f", lidar_poses.size(),
                 lidar_poses.front().stamp, lidar_poses.back().stamp);
  }
  std::vector<std::pair<double, std::string>> scan_files;
  Eigen::Matrix4d T_bl = Eigen::Matrix4d::Identity();
  Eigen::Matrix3d R_bl = Eigen::Matrix3d::Identity();
  Eigen::Vector3d t_bl = Eigen::Vector3d::Zero();
  for (int r = 0; r < 3; ++r) {
    for (int c = 0; c < 3; ++c) {
      T_bl(r, c) = conf.r_bl[r * 3 + c];
    }
    T_bl(r, 3) = conf.t_bl[r];
  }
  R_bl = T_bl.block<3, 3>(0, 0);
  t_bl = T_bl.block<3, 1>(0, 3);
  if (use_lidar) {
    if (!listLidarScans(conf.lidar_dir, &scan_files, &error) || scan_files.empty()) {
      result.error = "gnss-ile LiDAR: " + (error.empty() ? std::string("no scans") : error);
      return result;
    }
    jo::logInfoF("gnss-ile: %zu LiDAR scan(s), %.1f .. %.1f; lazy online loading",
                 scan_files.size(), scan_files.front().first, scan_files.back().first);
  }

  Eigen::Vector3d origin_ecef = initial_positions.front();
  if (gi_provider) {
    Eigen::Vector3d gi_origin;
    std::string origin_error;
    if (gi_provider->position(0, &gi_origin, cancel, &origin_error)) {
      origin_ecef = gi_origin;
    } else if (cancel != nullptr && cancel->load()) {
      result.cancelled = true;
      return result;
    }
  }
  const jo::Geodetic origin_geodetic = jo::ecefToGeodetic(origin_ecef);
  const Eigen::Matrix3d R_enu = jo::enuToEcefRotation(origin_geodetic);
  Eigen::Matrix3d initial_R_G_body;
  std::string initial_attitude_detail;
  if (gi_provider) {
    bool gi_attitude_cancelled = false;
    if (initialAttitudeStreaming(gi_provider.get(), imu, epochs, origin_ecef, R_enu, cancel,
                                 &initial_R_G_body, &initial_attitude_detail,
                                 &gi_attitude_cancelled)) {
      jo::logInfoF("gnss-ie: GI smoothed initializer ready %.1f s",
                   std::chrono::duration<double>(std::chrono::steady_clock::now() - gi_started).count());
    } else if (gi_attitude_cancelled || (cancel != nullptr && cancel->load())) {
      result.cancelled = true;
      return result;
    } else {
      const std::string gi_error = gi_provider->errorText();
      gi_provider.reset();
      jo::logWarnF("gnss-ie: GI smoothed initializer failed (%s); using bootstrap",
                   gi_error.c_str());
      if (!initialAttitudeForRoute(imu, epochs, initial_positions, origin_ecef, R_enu,
                                   &initial_R_G_body, &initial_attitude_detail)) {
        result.error = "gnss-ie initial attitude: insufficient GNSS/IMU initialization data";
        return result;
      }
    }
  } else if (!initialAttitudeForRoute(imu, epochs, initial_positions, origin_ecef, R_enu,
                                      &initial_R_G_body, &initial_attitude_detail)) {
    result.error = "gnss-ie initial attitude: insufficient GNSS/IMU initialization data";
    return result;
  }
  jo::logInfoF("gnss-ie: truth-free initial attitude: %s", initial_attitude_detail.c_str());
  Eigen::Matrix4d T_ECEF_G = Eigen::Matrix4d::Identity();
  T_ECEF_G.block<3, 3>(0, 0) = R_enu;
  T_ECEF_G.block<3, 1>(0, 3) = origin_ecef;

  bool gi_fallback_logged = false;
  const auto giPositionAtEpoch = [&](std::size_t index) -> Eigen::Vector3d {
    if (gi_provider) {
      Eigen::Vector3d position;
      std::string gi_error;
      if (gi_provider->position(index, &position, cancel, &gi_error)) return position;
      if (!gi_fallback_logged) {
        jo::logWarnF("gnss-ie: GI smoothed position unavailable at epoch %zu (%s); using bootstrap",
                     index, gi_error.c_str());
        gi_fallback_logged = true;
      }
    }
    return initial_positions[index];
  };

  const Eigen::Matrix3d R_bc = rotationRowMajor(conf.camera.r_bc);
  Eigen::Matrix4d T_bc = Eigen::Matrix4d::Identity();
  T_bc.block<3, 3>(0, 0) = R_bc;
  T_bc.block<3, 1>(0, 3) =
      Eigen::Vector3d(conf.camera.t_bc[0], conf.camera.t_bc[1], conf.camera.t_bc[2]);

  VioOptions vio_options;
  vio_options.window = std::max(2, std::min(conf.gnss_window, 32));
  vio_options.K << conf.camera.fx, 0.0, conf.camera.cx, 0.0, conf.camera.fy, conf.camera.cy, 0.0,
      0.0, 1.0;
  vio_options.R_bc = R_bc;
  vio_options.t_bc = T_bc.block<3, 1>(0, 3);
  vio_options.bf = conf.camera.fx * conf.baseline;
  vio_options.visual_sigma = conf.epipolar_vio_visual_sigma;
  vio_options.visual_huber_delta = conf.epipolar_vio_visual_huber;
  // `lidar` also enables the visual-relative edge block in VioWindow.
  // The joint map is gated by `use_lidar`.
  vio_options.lidar = use_lidar || visual_local_ba;
  vio_options.joint_lidar_map = use_lidar;
  // The window state is the camera pose; the local BA returns a body-relative pose
  // converted with T_bc before use as a sensor-relative edge.
  vio_options.lidar_relative_body = false;
  vio_options.joint_lidar_sigma = conf.lidar_window_point_sigma;
  vio_options.joint_lidar_max_points = 300;
  vio_options.lvi_visual = true;  // runner always has the epipolar front end
  vio_options.lidar_relative_trans_sigma = conf.lidar_window_relative_trans;
  vio_options.lidar_relative_rot_sigma =
      conf.lidar_window_relative_rot_deg * 3.14159265358979323846 / 180.0;
  vio_options.visual_only = false;
  vio_options.vo_anchor = false;
  vio_options.anchor_per_frame = false;
  vio_options.marginalize = false;
  vio_options.full_slide = false;
  vio_options.fix_oldest = true;
  vio_options.fix_biases = conf.gnss_fix_biases;

  vio_options.initial_bg = Eigen::Vector3d::Zero();
  vio_options.initial_ba = Eigen::Vector3d::Zero();
  vio_options.bias_prior_sigma = 0.1;
  vio_options.gnss = true;
  vio_options.gnss_weight = conf.gnss_weight;
  vio_options.gnss_code_huber_delta = conf.gnss_code_huber;
  vio_options.gnss_position_sigma = conf.gnss_position_sigma;
  vio_options.gnss_yaw_sigma = 0.0;       // attitude comes from IMU/gravity and visual factors
  vio_options.gnss_gauge_rot_sigma = conf.gnss_gauge_rot_deg * 3.14159265358979323846 / 180.0;
  vio_options.gnss_float_ambiguity = conf.gnss_float_ambiguity;  // float ambiguity; fixed arcs use ambiguity_fixed
  vio_options.gnss_phase_gate = 1.0;
  vio_options.gnss_ambiguity_prior_sigma = conf.gnss_ambiguity_prior;  // prior sigma for unfixed phase bias
  applyGnssGateOverrides(conf, &vio_options);
  vio_options.gnss_lever =
      Eigen::Vector3d(conf.gnss_lever[0], conf.gnss_lever[1], conf.gnss_lever[2]);
  vio_options.calib = ORB_SLAM3::IMU::Calib(
      Sophus::SE3f(R_bc.cast<float>(), vio_options.t_bc.cast<float>()),
      static_cast<float>(conf.imu.noise_gyro), static_cast<float>(conf.imu.noise_acc),
      static_cast<float>(conf.imu.gyro_walk), static_cast<float>(conf.imu.acc_walk));

  if (high_rate4s || high_rate_visual) {
    // Strict 4 s high-rate window: 10 Hz scan or image states with 20 Hz observations.
    // 1 Hz DD epochs are interpolated between the same states.
    vio_options.window =
        high_rate_visual
            ? std::max(10, conf.gnss_visual_4s_frames)
            : std::max(10, conf.gnss_lidar_4s_frames /
                               std::max(1, conf.gnss_lidar_4s_scan_keyframe));
    if (high_rate4s) {
      vio_options.lidar = true;
      vio_options.joint_lidar_map = false;
      vio_options.joint_lidar_persistent =
          !conf.gnss_lidar_4s_mapper_points && !conf.gnss_lidar_4s_rebuild_map;
      vio_options.joint_lidar_rebuild =
          !conf.gnss_lidar_4s_mapper_points && conf.gnss_lidar_4s_rebuild_map;
      vio_options.lidar_point_sigma = 0.10;
      vio_options.lidar_point_huber_delta = 3.0;
      vio_options.joint_lidar_map_cap = 800000;
      vio_options.lidar_plane_body = conf.gnss_lidar_4s_mapper_points;
      vio_options.joint_lidar_voxel = 0.5;
      vio_options.joint_lidar_max_points = 60;
      vio_options.joint_lidar_sigma = conf.lidar_window_point_sigma;
      vio_options.joint_lidar_huber_delta = 3.0;
      vio_options.solver_gauss_newton = conf.gnss_lidar_4s_gauss_newton;
      vio_options.solver_iterations = conf.gnss_lidar_4s_solver_iterations;
    } else {
      // Visual-only: point-line edges are the geometric constraint; disable LiDAR blocks.
      vio_options.lidar = false;
      vio_options.joint_lidar_map = false;
      vio_options.joint_lidar_persistent = false;
      vio_options.lidar_plane_body = false;
      vio_options.solver_gauss_newton = conf.gnss_visual_4s_gauss_newton;
      vio_options.solver_iterations = conf.gnss_visual_4s_solver_iterations;
    }
    vio_options.min_imu_dt = 1e-6;
    vio_options.compute_covariance = false;
    vio_options.marginalize = true;
    vio_options.full_slide = false;
    vio_options.allow_large_marginalize_window = true;
    vio_options.high_rate_block_schur = true;
    vio_options.fix_oldest = true;
    vio_options.fix_oldest_stationary = true;
    vio_options.carry_slide_velocity_bias_prior = true;
    vio_options.slide_velocity_sigma = 0.05;
    vio_options.fix_biases = true;
    vio_options.imu_rotation_noise_scale = conf.gnss_4s_imu_rotation_scale;
    vio_options.imu_velocity_noise_scale = conf.gnss_4s_imu_velocity_scale;
    vio_options.imu_position_noise_scale = conf.gnss_4s_imu_position_scale;
    vio_options.imu_scale_states = false;
    vio_options.imu_scale_fixed = false;
    vio_options.initial_gyro_scale = Eigen::Vector3d::Ones();
    vio_options.initial_accel_scale = Eigen::Vector3d::Ones();
    vio_options.imu_scale_prior_sigma = 0.005;
    std::vector<double> early_stamps(epochs.size());
    for (std::size_t i = 0; i < epochs.size(); ++i) early_stamps[i] = epochs[i].stamp;
    const double static_window = staticBiasWindow(early_stamps, initial_positions, 30.0);
    Eigen::Vector3d static_gyro = Eigen::Vector3d::Zero();
    Eigen::Vector3d static_accel = Eigen::Vector3d::Zero();
    std::size_t static_count = 0;
    for (const ImuSample& sample : imu) {
      if (sample.stamp < epochs.front().stamp) continue;
      if (sample.stamp > epochs.front().stamp + static_window) break;
      static_gyro += Eigen::Vector3d(sample.gyro.x, sample.gyro.y, sample.gyro.z);
      static_accel += Eigen::Vector3d(sample.accel.x, sample.accel.y, sample.accel.z);
      ++static_count;
    }
    if (static_count > 0) {
      static_gyro /= static_cast<double>(static_count);
      static_accel /= static_cast<double>(static_count);
    }
    static_gyro *= conf.imu_gyro_scale;
    static_accel *= conf.imu_accel_scale;
    const Eigen::Vector3d gravity_body =
        initial_R_G_body.transpose() * Eigen::Vector3d(0.0, 0.0, conf.imu.gravity);
    if (startsMoving(early_stamps, initial_positions)) {
      vio_options.initial_bg = Eigen::Vector3d::Zero();
      vio_options.initial_ba = Eigen::Vector3d::Zero();
      jo::logInfoF("gnss-ie: moving start; using zero IMU bias");
    } else {
      vio_options.initial_bg = static_gyro;
      vio_options.initial_ba = static_accel - gravity_body;
    }
  }

  jo::logInfoF("gnss-ie: creating window, frames=%d", vio_options.window);
  VioWindow window(vio_options);
  window.setWorldToEcef(T_ECEF_G);
  jo::logInfoF("gnss-ie: window ready");

  EpipolarVoOptions eo;
  eo.fx = conf.camera.fx;
  eo.fy = conf.camera.fy;
  eo.cx = conf.camera.cx;
  eo.cy = conf.camera.cy;
  eo.width = conf.camera.width;
  eo.height = conf.camera.height;
  eo.baseline = conf.baseline;
  eo.max_features = static_cast<std::size_t>(std::max(200, conf.epipolar_features));
  eo.keyframe_distance = conf.epipolar_keyframe_distance;
  eo.keyframe_angle = conf.epipolar_keyframe_degrees * kPi / 180.0;
  eo.window_mode = conf.epipolar_window == "on" ? 1 : (conf.epipolar_window == "off" ? 2 : 0);
  eo.window_frames = conf.epipolar_window_frames;
  eo.pnp_radius = conf.epipolar_pnp_radius;
  eo.pnp_features = conf.epipolar_pnp_features;
  eo.pnp_max_depth = conf.epipolar_pnp_max_depth;
  eo.stationary_flow = conf.epipolar_stationary_flow;
  eo.debug = conf.debug_every > 0;
  eo.epipolar_mask = conf.epipolar_pointline_mask;
  EpipolarVo vo(eo);
  jo::logInfoF("gnss-ie: front end ready");

  const std::size_t first_used = std::min(
      static_cast<std::size_t>(std::max(0, conf.start_frame)), left.empty() ? 0 : left.size() - 1);
  const double end_stamp = conf.duration > 0.0 ? left[first_used].stamp + conf.duration : 1.0e18;
  // Display map: dense PCD/panel uses the cached mapper map configured by `display_map`,
  // falling back to the per-scan display cloud below without a cache.

  std::vector<double> pose_stamps;
  std::vector<Eigen::Matrix4d> pose_T;
  std::unordered_map<int, cv::Point2f> previous_tracks;
  cv::Mat ui_left_image;
  cv::Mat ui_right_image;
  std::vector<cv::Point2f> ui_left_points;
  std::vector<cv::Point2f> ui_right_points;
  std::vector<float> ui_left_scratch;
  std::vector<float> ui_right_scratch;
  Eigen::Matrix4d previous_lidar_pose = Eigen::Matrix4d::Identity();
  Eigen::Matrix4d T_G_lidar = Eigen::Matrix4d::Identity();
  bool have_previous_lidar = false;
  bool have_T_G_lidar = false;
  std::size_t lidar_edges = 0;
  int previous_lidar_index = -1;
  std::vector<std::pair<Eigen::Vector3d, Eigen::Vector3d>> map_pairs;
  Eigen::Matrix4d T_ECEF_map = Eigen::Matrix4d::Identity();
  bool have_map_fit = false;
  bool have_window_frame = false;
  bool have_previous_epoch = false;
  double previous_stamp = 0.0;
  Eigen::Vector3d previous_position_g = Eigen::Vector3d::Zero();
  Eigen::Matrix4d previous_camera_pose = Eigen::Matrix4d::Identity();
  Eigen::Matrix3d R_G_body = Eigen::Matrix3d::Identity();
  Eigen::Vector3d bg = Eigen::Vector3d::Zero();
  int previous_epoch_index = -1;
  std::size_t matches_total = 0;
  std::size_t added = 0;

  // Publish the latest stereo pair at the image rate; the front end tracks every image.
  // State for the 1 Hz route's compressed local factors.
  Eigen::Matrix4d previous_body_pose = Eigen::Matrix4d::Identity();
  Eigen::Vector3d previous_velocity_g = Eigen::Vector3d::Zero();
  std::vector<VisualLocalFrame> visual_interval;
  std::unordered_map<int, cv::Point2f> previous_image_tracks;
  Eigen::Matrix4d previous_front_pose = Eigen::Matrix4d::Identity();
  bool have_previous_front = false;
  std::size_t local_ba_edges = 0;
  std::size_t local_ba_failures = 0;
  std::size_t visual_local_ba_edges = 0;
  std::size_t visual_local_ba_failures = 0;

  const auto publish_image = [&](std::size_t image_index, double stamp) {
    if (progress == nullptr) {
      return;
    }
    ProgressInfo info;
    info.frame = image_index;
    info.frames = left.size();
    info.stamp = stamp;
    info.tracked = false;
    if (!ui_left_image.empty() && ui_left_image.isContinuous() &&
        ui_left_image.type() == CV_8UC1) {
      info.gray = ui_left_image.data;
      info.width = ui_left_image.cols;
      info.height = ui_left_image.rows;
      info.gray_mat = ui_left_image;
      ui_left_scratch.clear();
      ui_left_scratch.reserve(ui_left_points.size() * 2);
      for (const cv::Point2f& p : ui_left_points) {
        ui_left_scratch.push_back(p.x);
        ui_left_scratch.push_back(p.y);
      }
      info.keypoints_xy = ui_left_scratch.empty() ? nullptr : ui_left_scratch.data();
      info.keypoint_count = ui_left_points.size();
    }
    if (!ui_right_image.empty() && ui_right_image.isContinuous() &&
        ui_right_image.type() == CV_8UC1) {
      info.gray_right = ui_right_image.data;
      info.width_right = ui_right_image.cols;
      info.height_right = ui_right_image.rows;
      info.gray_right_mat = ui_right_image;
      ui_right_scratch.clear();
      ui_right_scratch.reserve(ui_right_points.size() * 2);
      for (const cv::Point2f& p : ui_right_points) {
        ui_right_scratch.push_back(p.x);
        ui_right_scratch.push_back(p.y);
      }
      info.keypoints_right_xy = ui_right_scratch.empty() ? nullptr : ui_right_scratch.data();
      info.keypoint_right_count = ui_right_points.size();
    }
    progress(info, progress_user);
  };
  if (high_rate4s) {
    // Solve on a worker; results carry epoch stamps and are drained later.
    // The GVI branch below uses a synchronous outer window.
    AsyncVioWindow async_window(vio_options);
    async_window.setWorldToEcef(T_ECEF_G);
    auto& window = async_window;
    // Strict GVLI: 10 Hz scan states plus 20 Hz image observations.
    // Matches and DD epochs are interpolated from bracketing scan states in one graph.
    const double shift = conf.imu.time_shift;
    std::unordered_map<int, cv::Point2f> previous_image_tracks;
    std::size_t image_index = first_used;
    std::size_t scan_index = 0;
    while (scan_index < scan_files.size() &&
           scan_files[scan_index].first < left[first_used].stamp - 0.06) {
      ++scan_index;
    }
    if (scan_index >= scan_files.size()) {
      result.error = "gnss-il4e: no LiDAR scan covers the first image";
      return result;
    }
    std::size_t epoch_index = 0;
    while (epoch_index < epochs.size() &&
           epochs[epoch_index].stamp < left[first_used].stamp - 1e-6) {
      ++epoch_index;
    }
    const auto positionAt = [&](double raw) -> Eigen::Vector3d {
      if (epochs.empty()) return Eigen::Vector3d::Zero();
      if (raw <= epochs.front().stamp) return giPositionAtEpoch(0);
      if (raw >= epochs.back().stamp) return giPositionAtEpoch(epochs.size() - 1);
      auto it = std::upper_bound(epochs.begin(), epochs.end(), raw,
                                 [](double value, const GnssDdEpoch& e) { return value < e.stamp; });
      const std::size_t after = static_cast<std::size_t>(it - epochs.begin());
      const std::size_t before = after - 1;
      const double span = epochs[after].stamp - epochs[before].stamp;
      const double a = span > 1e-9 ? (raw - epochs[before].stamp) / span : 0.0;
      return (1.0 - a) * giPositionAtEpoch(before) + a * giPositionAtEpoch(after);
    };
    const auto velocityAt = [&](double raw) -> Eigen::Vector3d {
      if (epochs.size() < 2) return Eigen::Vector3d::Zero();
      auto it = std::upper_bound(epochs.begin(), epochs.end(), raw,
                                 [](double value, const GnssDdEpoch& e) { return value < e.stamp; });
      std::size_t after = static_cast<std::size_t>(it - epochs.begin());
      if (after >= epochs.size()) after = epochs.size() - 1;
      const std::size_t before = after > 0 ? after - 1 : 0;
      const double span = epochs[after].stamp - epochs[before].stamp;
      if (span <= 1e-6) return Eigen::Vector3d::Zero();
      return R_enu.transpose() *
             ((giPositionAtEpoch(after) - giPositionAtEpoch(before)) / span);
    };

    // Rigid mapper-world to ECEF fit from the GNSS-only positions.
    // Aligns the live map while keeping the mapper geometry.
    Eigen::Matrix4d T_ECEF_map = Eigen::Matrix4d::Identity();
    bool have_map_fit = false;
    if (use_mapper_display && !display_poses.empty()) {
      std::vector<std::pair<Eigen::Vector3d, Eigen::Vector3d>> map_pairs;
      map_pairs.reserve(display_poses.size());
      for (const LidarPoseFrame& frame : display_poses) {
        const Eigen::Vector3d body =
            (frame.pose * T_bl.inverse()).block<3, 1>(0, 3);
        map_pairs.emplace_back(body, positionAt(frame.stamp));
      }
      have_map_fit = fitRigidMap(map_pairs, &T_ECEF_map);
      if (!have_map_fit) {
        jo::logWarnF("gnss-il4e: display mapper alignment failed; falling back to online scan cloud");
        use_mapper_display = false;
        display_poses.clear();
      } else {
        jo::logInfoF("gnss-il4e: display mapper aligned with %zu GNSS scan pairs",
                     map_pairs.size());
      }
    }

    Eigen::Matrix3d R_G_body = initial_R_G_body;
    const Eigen::Vector3d bg = vio_options.initial_bg;
    double previous_scan_raw = scan_files[scan_index].first;
    double last_stamp = previous_scan_raw + shift;
    Eigen::Vector3d last_p_G =
        R_enu.transpose() * (positionAt(previous_scan_raw) - origin_ecef);
    bool have_previous = false;
    int previous_image_scan = -1;
    double previous_image_ratio = 1.0;
    std::vector<VioVisualInterp> pending_visuals;
    std::vector<double> pose_stamps;
    std::vector<Eigen::Matrix4d> pose_T;
    Eigen::Matrix4d last_reported_T = Eigen::Matrix4d::Identity();
    double last_reported_stamp = 0.0;
    bool have_reported_T = false;
    std::size_t rejected_outputs = 0;
    std::size_t output_count = 0;
    std::size_t progress_scan_cursor = 0;
    std::unordered_map<double, Eigen::Matrix4d> solved_scan_poses;
    // Live map: recent mapper world points aligned to ECEF with the mapper->GNSS fit,
    // clipped to 60 m around the fused pose.
    std::deque<std::pair<Eigen::Vector3f, float> > lidar_view_points;
    std::vector<float> lidar_view_xyz;
    std::vector<float> lidar_view_intensity;
    std::size_t lidar_view_generation = 0;
    std::size_t mapper_cloud_cursor = 0;
    Eigen::Matrix4d mapper_previous_T = Eigen::Matrix4d::Identity();
    double mapper_previous_stamp = 0.0;
    bool mapper_have_previous = false;
    // Display map built from raw scan points at the online fused scan poses.
    CloudAccumulator display_map(conf.cloud_voxel,
                                 static_cast<std::size_t>(conf.cloud_max_points));
    bool use_cached_display = false;
    if (!conf.display_map.empty()) {
      std::string cache_path = conf.display_map;
      const bool absolute = !cache_path.empty() &&
                            (cache_path[0] == '/' || cache_path.find(':') != std::string::npos);
      if (!absolute) cache_path = repo_root + "/" + cache_path;
      CloudMap cached_map;
      std::string cache_error;
      if (loadCloudMap(cache_path, &cached_map, &cache_error) && !cached_map.points.empty()) {
        const Eigen::Matrix3d R_ecef_enu = T_ECEF_G.block<3, 3>(0, 0);
        const Eigen::Vector3d shift =
            R_ecef_enu.transpose() *
            (cached_map.origin_ecef - T_ECEF_G.block<3, 1>(0, 3));
        for (std::size_t k = 0; k < cached_map.points.size(); ++k) {
          display_map.add(Eigen::Vector3d(cached_map.points[k] + shift),
                          k < cached_map.intensity.size() ? cached_map.intensity[k] : 0.0f);
        }
        use_cached_display = true;
        jo::logInfoF("gnss-il4e: display map cache %zu point(s) from %s", display_map.size(),
                     cache_path.c_str());
      } else {
        jo::logWarnF("gnss-il4e: display map cache unavailable (%s)", cache_error.c_str());
      }
    }
    struct DisplayScan {
      std::vector<Eigen::Vector3d> body;
      std::vector<float> intensity;
      std::vector<float> rel_time;
    };
    std::map<double, DisplayScan> display_scans;
    std::unique_ptr<OnlineDisplayMapper> display_mapper;
    if (use_lidar && !high_rate4s) display_mapper.reset(new OnlineDisplayMapper(conf, T_bl));
    const float kLidarViewRadius = 60.0f;
    const std::size_t kLidarViewMaxPoints = 40000;
    // Runtime breakdown: 20 Hz front end vs per-epoch solve.
    double image_seconds = 0.0;
    double solve_seconds = 0.0;
    std::size_t image_count = 0;

    const auto processImages = [&](double up_to, double previous_scan, double current_scan,
                                   int current_scan_index) -> bool {
      while (image_index < left.size() &&
             left[image_index].stamp <= up_to + 1e-6) {
        if (cancel != nullptr && cancel->load()) {
          result.cancelled = true;
          return false;
        }
        const std::size_t image_i = image_index;
        ++image_index;
        if (right_for[image_i] < 0) continue;
        const auto image_started = std::chrono::steady_clock::now();
        cv::Mat image_left, image_right;
        if (!readFrame(conf, left[image_i], &image_left, &error) ||
            !readFrame(conf, right[static_cast<std::size_t>(right_for[image_i])], &image_right,
                       &error)) {
          continue;
        }
        if (image_left.channels() == 3) cv::cvtColor(image_left, image_left, cv::COLOR_BGR2GRAY);
        if (image_right.channels() == 3) cv::cvtColor(image_right, image_right, cv::COLOR_BGR2GRAY);
        EpipolarVoFrame frame;
        if (!vo.process(image_left, image_right, nullptr, 0.0, &frame)) continue;
        const std::vector<EpipolarTrack> tracks = vo.tracks();
        std::vector<Eigen::Vector4d> matches;
        matches.reserve(tracks.size());
        for (const EpipolarTrack& t : tracks) {
          auto it = previous_image_tracks.find(t.id);
          if (it == previous_image_tracks.end()) continue;
          matches.emplace_back(it->second.x, it->second.y, t.left.x, t.left.y);
        }
        const std::size_t visual_cap = static_cast<std::size_t>(
            std::max(20, conf.gnss_lidar_4s_visual_matches));
        if (matches.size() > visual_cap) {
          std::vector<Eigen::Vector4d> capped;
          capped.reserve(visual_cap);
          const std::size_t stride = (matches.size() + visual_cap - 1) / visual_cap;
          for (std::size_t q = 0; q < matches.size() && capped.size() < visual_cap; q += stride) {
            capped.push_back(matches[q]);
          }
          matches.swap(capped);
        }
        previous_image_tracks.clear();
        previous_image_tracks.reserve(tracks.size());
        for (const EpipolarTrack& t : tracks) previous_image_tracks.emplace(t.id, t.left);
        ui_left_image = image_left;
        ui_right_image = image_right;
        ui_left_points = frame.left_points;
        ui_right_points = frame.right_points;
        publish_image(image_i, left[image_i].stamp);
        image_seconds +=
            std::chrono::duration<double>(std::chrono::steady_clock::now() - image_started).count();
        ++image_count;

        const double t = left[image_i].stamp;
        const double span = current_scan - previous_scan;
        const double curr_ratio =
            span > 1e-9 ? (t - previous_scan - shift) / span : 1.0;
        const double clamped_curr = std::min(1.0, std::max(0.0, curr_ratio));
        bool crosses = false;
        double prev_ratio = 0.0;
        if (previous_image_scan == current_scan_index) {
          prev_ratio = previous_image_ratio;
          crosses = false;
        } else if (previous_image_scan == current_scan_index - 1) {
          prev_ratio = previous_image_ratio;
          crosses = true;
        } else {
          previous_image_scan = current_scan_index;
          previous_image_ratio = clamped_curr;
          continue;
        }
        if (!matches.empty()) {
          VioVisualInterp observation;
          observation.matches = std::move(matches);
          observation.prev_ratio = std::min(1.0, std::max(0.0, prev_ratio));
          observation.curr_ratio = clamped_curr;
          observation.prev_in_previous_interval = crosses;
          pending_visuals.push_back(std::move(observation));
        }
        previous_image_scan = current_scan_index;
        previous_image_ratio = clamped_curr;
      }
      return true;
    };

    std::map<double, Eigen::Matrix4d> display_latest_poses;
    Eigen::Matrix4d display_previous_pose = Eigen::Matrix4d::Identity();
    double display_previous_raw = 0.0;
    bool display_have_previous = false;
    const auto projectDisplayScans = [&](double before_raw, bool flush) {
      auto scan_it = display_scans.begin();
      while (scan_it != display_scans.end()) {
        const double raw = scan_it->first;
        if (!flush && raw >= before_raw - 1e-9) break;
        auto pose_it = display_latest_poses.find(raw);
        if (pose_it == display_latest_poses.end()) {
          scan_it = display_scans.erase(scan_it);
          continue;
        }
        const DisplayScan& scan = scan_it->second;
        const Eigen::Matrix4d& T_wb = pose_it->second;
        const double span = raw - display_previous_raw;
        bool interpolate = display_have_previous && span > 1e-6 && span < 0.5;
        const Eigen::Matrix3d R_current = T_wb.block<3, 3>(0, 0);
        const Eigen::Vector3d t_current = T_wb.block<3, 1>(0, 3);
        if (interpolate) {
          const Eigen::Matrix3d R_prev = display_previous_pose.block<3, 3>(0, 0);
          const Eigen::Vector3d t_prev = display_previous_pose.block<3, 1>(0, 3);
          const Eigen::Vector3d delta = t_current - t_prev;
          Eigen::Quaterniond q_rel(R_prev.transpose() * R_current);
          q_rel.normalize();
          const double angle = 2.0 * std::acos(std::min(1.0, std::fabs(q_rel.w())));
          if (delta.norm() > 2.0 || angle > 0.35) interpolate = false;
        }
        constexpr int kDeskewBins = 32;
        std::array<Eigen::Matrix3d, kDeskewBins> R_bins;
        std::array<Eigen::Vector3d, kDeskewBins> t_bins;
        if (interpolate) {
          const Eigen::Matrix3d R_previous = display_previous_pose.block<3, 3>(0, 0);
          const Eigen::Vector3d t_previous = display_previous_pose.block<3, 1>(0, 3);
          Eigen::Quaterniond q_relative(R_previous.transpose() * R_current);
          q_relative.normalize();
          const Eigen::Vector3d delta_t = t_current - t_previous;
          for (int b = 0; b < kDeskewBins; ++b) {
            const double ratio = (b + 0.5) / kDeskewBins;
            const Eigen::Quaterniond q_at =
                Eigen::Quaterniond::Identity().slerp(ratio, q_relative);
            R_bins[b] = R_previous * q_at.toRotationMatrix();
            t_bins[b] = t_previous + ratio * delta_t;
          }
        }
        for (std::size_t q = 0; q < scan.body.size(); ++q) {
          Eigen::Matrix3d R_at = R_current;
          Eigen::Vector3d t_at = t_current;
          if (interpolate && q < scan.rel_time.size()) {
            const double ratio = std::min(
                1.0, std::max(0.0, (static_cast<double>(scan.rel_time[q]) + span) / span));
            const int bin = std::min(
                kDeskewBins - 1, std::max(0, static_cast<int>(ratio * kDeskewBins)));
            R_at = R_bins[bin];
            t_at = t_bins[bin];
          }
          Eigen::Vector3d world = R_at * scan.body[q] + t_at;
          if (interpolate) {
            const Eigen::Vector3d rigid = R_current * scan.body[q] + t_current;
            if ((world - rigid).squaredNorm() > 16.0) world = rigid;
          }
          display_map.add(world, q < scan.intensity.size() ? scan.intensity[q] : 0.0f);
        }
        display_previous_pose = T_wb;
        display_previous_raw = raw;
        display_have_previous = true;
        scan_it = display_scans.erase(scan_it);
      }
    };

    auto emitSolved = [&](const std::vector<double>& stamps,
                          const std::vector<VioState>& states,
                          const std::vector<std::pair<double, Eigen::Matrix4d>>& frame_poses) {
      // frame_poses lists the current window in time order; each result repeats the whole window.
      for (const auto& entry : frame_poses) {
        const double raw = entry.first - shift;
        solved_scan_poses[raw] = T_ECEF_G * entry.second;
        display_latest_poses[raw] = entry.second;
      }
      if (!frame_poses.empty()) {
        projectDisplayScans(frame_poses.front().first - shift, false);
      }
      for (std::size_t k = 0; k < stamps.size(); ++k) {
        const double epoch_stamp = stamps[k];
        VioState state;
        if (k < states.size()) {
          state = states[k];
        } else {
          state = window.state();
          if (state.valid) {
            state.T_wc = state.T_wc * T_bc.inverse();  // camera -> body for the reported pose
          }
        }
        if (!state.valid) {
          jo::logWarnF("gnss-il4e: epoch %.3f produced no window state", epoch_stamp);
          continue;
        }
        const Eigen::Matrix4d T_ECEF_body = T_ECEF_G * state.T_wc;
        // Reject implausible fused-state jumps from the published trajectory.
        // The estimator keeps its own state and can recover on the next healthy solve.
        Eigen::Matrix4d T_report = T_ECEF_body;
        bool report_state = true;
        if (have_reported_T && epoch_stamp > last_reported_stamp + 1e-9) {
          const double dt = epoch_stamp - last_reported_stamp;
          const Eigen::Vector3d delta =
              T_ECEF_body.block<3, 1>(0, 3) - last_reported_T.block<3, 1>(0, 3);
          const double speed = delta.norm() / dt;
          const double vertical_speed = std::fabs(delta.z()) / dt;
          if (speed > 20.0 || (dt < 2.0 && vertical_speed > 15.0)) {
            report_state = false;
            ++rejected_outputs;
            if (rejected_outputs == 1 || rejected_outputs % 20 == 0) {
              jo::logWarnF(
                  "gnss-il4e: output %.3f rejected (speed %.1f m/s, vz %.1f m/s); dropping output",
                  epoch_stamp, speed, vertical_speed);
            }
          }
        }
        if (report_state) {
          last_reported_T = T_ECEF_body;
          last_reported_stamp = epoch_stamp;
          have_reported_T = true;
          pose_stamps.push_back(epoch_stamp);
          pose_T.push_back(T_report);
        } else {
          // Keep publishing the map slice around the last accepted pose when the fused state is rejected.
          T_report = last_reported_T;
        }
        ++output_count;
        // UI local layer: 60 m neighbourhood of the accumulated display map, sent at 1 Hz.
        bool cloud_updated = false;
        if (display_mapper) {
          lidar_view_xyz.clear();
          lidar_view_intensity.clear();
          // Fit the display map to GNSS-only reference positions (`positionAt`), not the fused pose.
          // The local slice is centred on the reference position.
          const Eigen::Vector3d map_centre = positionAt(epoch_stamp);
          display_mapper->appendLocalEcef(map_centre, kLidarViewRadius,
                                          kLidarViewMaxPoints, &lidar_view_xyz,
                                          &lidar_view_intensity);
          if (lidar_view_xyz.empty()) {
            // If the GNSS-only reference is stale, fall back to the fused position.
            display_mapper->appendLocalEcef(T_report.block<3, 1>(0, 3), kLidarViewRadius,
                                            kLidarViewMaxPoints, &lidar_view_xyz,
                                            &lidar_view_intensity);
          }
          // Periodically refresh the full accumulated map so long runs do not leave UI gaps.
          const bool periodic_refresh = output_count % 20 == 0;
          const bool sparse_slice =
              lidar_view_xyz.size() / 3 < kLidarViewMaxPoints / 4;
          if (display_mapper && (periodic_refresh || (sparse_slice && output_count % 5 == 0))) {
            display_mapper->appendLocalEcef(positionAt(epoch_stamp), 1.0e9, 1000000,
                                            &lidar_view_xyz, &lidar_view_intensity);
            if (!lidar_view_xyz.empty() && periodic_refresh) {
              jo::logInfoF("gnss-il4e: display map refresh %zu point(s) at %.1f%s",
                           lidar_view_xyz.size() / 3, epoch_stamp,
                           sparse_slice ? " (sparse local slice)" : "");
            }
          }
          if (!lidar_view_xyz.empty()) {
            ++lidar_view_generation;
            cloud_updated = true;
          }
        } else if (use_mapper_display) {
          // Feed newly current mapper scans, each re-posed at the nearest fused body epoch.
          // The UI accumulates these; the saved PCD uses the same source.
          auto it = std::upper_bound(display_poses.begin(), display_poses.end(), epoch_stamp,
                                     [](double value, const LidarPoseFrame& frame) {
                                       return value < frame.stamp;
                                     });
          const std::size_t to = static_cast<std::size_t>(it - display_poses.begin());
          lidar_view_xyz.clear();
          lidar_view_intensity.clear();
          if (to > mapper_cloud_cursor) {
            for (std::size_t s = mapper_cloud_cursor; s < to; ++s) {
              const LidarPoseFrame& frame = display_poses[s];
              for (std::size_t j = 0; j < frame.points_world.size(); ++j) {
                const Eigen::Vector3d ecef =
                    T_ECEF_map.block<3, 3>(0, 0) * frame.points_world[j] +
                    T_ECEF_map.block<3, 1>(0, 3);
                lidar_view_xyz.push_back(static_cast<float>(ecef.x()));
                lidar_view_xyz.push_back(static_cast<float>(ecef.y()));
                lidar_view_xyz.push_back(static_cast<float>(ecef.z()));
                lidar_view_intensity.push_back(
                    j < frame.intensity_world.size() ? frame.intensity_world[j] : 0.0f);
              }
            }
            mapper_cloud_cursor = to;
            if (!lidar_view_xyz.empty()) {
              ++lidar_view_generation;
              cloud_updated = true;
            }
          }
        } else {
          const bool refresh_cloud = true;
          if (refresh_cloud) {
            // display_map is in the local ENU-aligned frame; match the fused pose in that frame.
            const Eigen::Vector3d centre =
                R_enu.transpose() *
                (T_report.block<3, 1>(0, 3) - T_ECEF_G.block<3, 1>(0, 3));
            const std::vector<CloudPoint>& map_points = display_map.points();
            std::size_t inside = 0;
            for (const CloudPoint& cp : map_points) {
              if ((cp.p.cast<double>() - centre).norm() <= kLidarViewRadius) ++inside;
            }
            const std::size_t stride =
                std::max<std::size_t>(1, (inside + kLidarViewMaxPoints - 1) / kLidarViewMaxPoints);
            lidar_view_xyz.clear();
            lidar_view_intensity.clear();
            std::size_t seen = 0;
            for (const CloudPoint& cp : map_points) {
              const Eigen::Vector3d world = cp.p.cast<double>();
              if ((world - centre).norm() > kLidarViewRadius) continue;
              if ((seen++ % stride) != 0) continue;
              const Eigen::Vector3d ecef =
                  T_ECEF_G.block<3, 3>(0, 0) * world + T_ECEF_G.block<3, 1>(0, 3);
              lidar_view_xyz.push_back(static_cast<float>(ecef.x()));
              lidar_view_xyz.push_back(static_cast<float>(ecef.y()));
              lidar_view_xyz.push_back(static_cast<float>(ecef.z()));
              lidar_view_intensity.push_back(cp.intensity);
            }
            ++lidar_view_generation;
            cloud_updated = !lidar_view_xyz.empty();
          }
        }
        if (progress != nullptr) {
          ProgressInfo info;
          info.frame = output_count;
          info.frames = epochs.size();
          info.stamp = epoch_stamp;
          info.tracked = report_state;
          info.x = T_report(0, 3);
          info.y = T_report(1, 3);
          info.z = T_report(2, 3);
          if (!lidar_view_xyz.empty() && cloud_updated) {
            info.cloud_xyz = lidar_view_xyz.data();
            info.cloud_intensity = lidar_view_intensity.data();
            info.cloud_count = lidar_view_xyz.size() / 3;
            info.cloud_generation = lidar_view_generation;
          }
          progress(info, progress_user);
        }
        if (conf.debug_every > 0 &&
            (output_count < 5 ||
             output_count % static_cast<std::size_t>(conf.debug_every) == 0)) {
          jo::logInfoF("gnss-il4e: epoch %.1f window %d p (%.2f %.2f %.2f) lidar_map %d",
                       epoch_stamp, window.frames(), T_ECEF_body(0, 3), T_ECEF_body(1, 3),
                       T_ECEF_body(2, 3), state.lidar_map_edges);
        }
      }
    };

    for (; scan_index < scan_files.size(); ++scan_index) {
      {
        AsyncSolveResult solved;
        while (window.popResult(&solved)) {
          emitSolved(solved.stamps, solved.states, solved.frame_poses);
        }
      }

      const double raw = scan_files[scan_index].first;
      if (raw > end_stamp + 1e-6) break;
      LidarScan loaded_scan;
      if (!loadGreatLidarScan(scan_files[scan_index].second, conf.lidar_min_range,
                              conf.lidar_max_range, &loaded_scan, &error)) {
        jo::logWarnF("gnss-il4e: scan %zu: %s", scan_index, error.c_str());
        continue;
      }
      loaded_scan.stamp = raw;
      if (display_mapper) {
        display_mapper->addScan(loaded_scan, raw, positionAt(raw));
      }
      LidarPoseFrame scan;
      scan.stamp = raw;
      const std::size_t max_points = 1000;
      const std::size_t stride =
          std::max<std::size_t>(1, (loaded_scan.points.size() + max_points - 1) / max_points);
      scan.points_body.reserve(std::min(max_points, loaded_scan.points.size()));
      scan.intensity.reserve(std::min(max_points, loaded_scan.points.size()));
      for (std::size_t k = 0; k < loaded_scan.points.size() && scan.points_body.size() < max_points;
           k += stride) {
        const Eigen::Vector3d p(loaded_scan.points[k].p.x(), loaded_scan.points[k].p.y(),
                                loaded_scan.points[k].p.z());
        scan.points_body.push_back(R_bl * p + t_bl);
        scan.intensity.push_back(loaded_scan.points[k].intensity);
      }
      // Display cloud uses every raw scan point in the body frame, not the factor subsample.
      if (!use_mapper_display && !use_cached_display && !display_mapper &&
          scan_index % static_cast<std::size_t>(std::max(1, conf.gnss_lidar_4s_scan_keyframe)) == 0) {
        DisplayScan display_scan;
        display_scan.body.reserve(loaded_scan.points.size());
        display_scan.intensity.reserve(loaded_scan.points.size());
        display_scan.rel_time.reserve(loaded_scan.points.size());
        for (const auto& point : loaded_scan.points) {
          const Eigen::Vector3d p(point.p.x(), point.p.y(), point.p.z());
          display_scan.body.push_back(
              T_bl.block<3, 3>(0, 0) * p + T_bl.block<3, 1>(0, 3));
          display_scan.intensity.push_back(point.intensity);
          display_scan.rel_time.push_back(point.rel_time);
        }
        display_scans[raw] = std::move(display_scan);
      }
      if (!processImages(raw, previous_scan_raw, raw, static_cast<int>(scan_index))) break;
      const int scan_keyframe = std::max(1, conf.gnss_lidar_4s_scan_keyframe);
      if (scan_index % static_cast<std::size_t>(scan_keyframe) != 0) {
        // Non-keyframe: image/feature tracking continues but no state/IMU/DD/LiDAR vertex is added.
        // previous_scan_raw stays at the last keyframe.
        continue;
      }
      const double stamp = raw + shift;
      if (stamp <= last_stamp + 1e-9) {
        previous_scan_raw = raw;
        continue;
      }
      std::vector<VioImuSample> samples;
      {
        double previous = last_stamp;
        auto it = std::lower_bound(imu.begin(), imu.end(), last_stamp,
                                   [](const ImuSample& s, double t) { return s.stamp < t; });
        VioImuSample last_sample;
        bool have_last = false;
        for (; it != imu.end() && it->stamp <= stamp + 1e-9; ++it) {
          if (it->stamp <= last_stamp + 1e-9) continue;
          const double end = std::min(it->stamp, stamp);
          const double dt = end - previous;
          if (dt <= 1e-9) continue;
          last_sample.stamp = end;
          last_sample.accel = Eigen::Vector3d(it->accel.x, it->accel.y, it->accel.z);
          last_sample.gyro = Eigen::Vector3d(it->gyro.x, it->gyro.y, it->gyro.z);
          samples.push_back(last_sample);
          R_G_body = R_G_body * expSO3((last_sample.gyro - bg) * dt);
          previous = end;
          have_last = true;
          if (end >= stamp - 1e-9) break;
        }
        if (previous < stamp - 1e-9) {
          if (!have_last) {
            auto before = std::lower_bound(imu.begin(), imu.end(), stamp,
                                           [](const ImuSample& s, double t) {
                                             return s.stamp < t;
                                           });
            if (before != imu.begin()) {
              --before;
              last_sample.accel =
                  Eigen::Vector3d(before->accel.x, before->accel.y, before->accel.z);
              last_sample.gyro =
                  Eigen::Vector3d(before->gyro.x, before->gyro.y, before->gyro.z);
              have_last = true;
            }
          }
          if (have_last) {
            const double dt = stamp - previous;
            last_sample.stamp = stamp;
            samples.push_back(last_sample);
            R_G_body = R_G_body * expSO3((last_sample.gyro - bg) * dt);
          }
        }
      }
      const Eigen::Vector3d p_G = R_enu.transpose() * (positionAt(raw) - origin_ecef);
      double speed = 0.0;
      if (have_previous) {
        speed = (p_G - last_p_G).norm() / std::max(1e-6, stamp - last_stamp);
      }
      Eigen::Matrix4d T_Gb = Eigen::Matrix4d::Identity();
      T_Gb.block<3, 3>(0, 0) = R_G_body;
      T_Gb.block<3, 1>(0, 3) = p_G;
      const Eigen::Matrix4d T_Gc = T_Gb * T_bc;

      std::vector<std::pair<const GnssDdEpoch*, double>> attached;
      while (epoch_index < epochs.size() && epochs[epoch_index].stamp <= raw + 1e-6) {
        const GnssDdEpoch& gnss_epoch = epochs[epoch_index];
        if (gnss_epoch.gap_before > 1.2) {
          // Do not stitch the first epoch after a GNSS gap onto a stale 1 s interpolation interval.
          jo::logWarnF("gnss-il4e: GNSS gap %.2f s before %.3f; skipping the first epoch",
                       gnss_epoch.gap_before, gnss_epoch.stamp);
          ++epoch_index;
          continue;
        }
        const double span = raw - previous_scan_raw;
        const double ratio =
            span > 1e-9 ? (gnss_epoch.stamp - previous_scan_raw - shift) / span : 1.0;
        attached.emplace_back(&gnss_epoch, std::min(1.0, std::max(0.0, ratio)));
        ++epoch_index;
      }

      VioInput input;
      input.stamp = stamp;
      input.T_wc = T_Gc;
      input.stationary = have_previous && speed < 0.10;
      if (conf.gnss_4s_free_oldest || conf.gnss_position_sigma > 0.0) {
        input.has_gnss_position = true;
        input.gnss_position_ecef = T_ECEF_G.block<3, 3>(0, 0) * p_G + T_ECEF_G.block<3, 1>(0, 3);
      }
      // Visual keyframes: every Nth scan state carries point-line factors;
      // the scan/IMU/GNSS chain stays at 10 Hz.
      const int visual_keyframe = conf.gnss_lidar_4s_visual_keyframe;
      if (visual_keyframe > 0 && !pending_visuals.empty() &&
          static_cast<int>(scan_index) % visual_keyframe == 0) {
        input.visual_interp = std::move(pending_visuals);
      }
      pending_visuals.clear();
      input.lidar_scan_body = scan.points_body;
      input.lidar_scan_intensity = scan.intensity;
      for (const auto& entry : attached) {
        VioInterpGnss epoch;
        epoch.ratio = entry.second;
        if (conf.gnss_code) epoch.code = entry.first->code;
        if (conf.gnss_phase) epoch.phase = entry.first->phase;
        input.gnss_interp.push_back(std::move(epoch));
      }
      if (conf.gnss_4s_velocity_prior_sigma > 0.0) {
        Eigen::Matrix<double, 6, 6> covariance = Eigen::Matrix<double, 6, 6>::Zero();
        const double sv = conf.gnss_4s_velocity_prior_sigma;
        const double sb = 0.50;
        covariance.block<3, 3>(0, 0) = sv * sv * Eigen::Matrix3d::Identity();
        covariance.block<3, 3>(3, 3) = sb * sb * Eigen::Matrix3d::Identity();
        input.has_velocity_bias_prior = true;
        input.velocity_bias_prior.head<3>() = velocityAt(raw);
        input.velocity_bias_prior.tail<3>() = vio_options.initial_ba;
        input.velocity_bias_information = covariance.inverse();
      }
      window.addFrame(input, samples, false);
      last_stamp = stamp;
      last_p_G = p_G;
      previous_scan_raw = raw;
      have_previous = true;

      if (attached.empty()) continue;
      std::vector<double> solve_stamps;
      solve_stamps.reserve(attached.size());
      for (const auto& entry : attached) solve_stamps.push_back(entry.first->stamp);
      const auto solve_started = std::chrono::steady_clock::now();
      window.solve(solve_stamps);
      solve_seconds +=
          std::chrono::duration<double>(std::chrono::steady_clock::now() - solve_started).count();
      if (epoch_index >= epochs.size()) break;
    }

    // Drain the solve worker's last queued epoch and append its solved states.
    while (!window.idle()) {
      std::this_thread::sleep_for(std::chrono::milliseconds(5));
      AsyncSolveResult solved;
      while (window.popResult(&solved)) {
        emitSolved(solved.stamps, solved.states, solved.frame_poses);
      }
    }
    {
      AsyncSolveResult solved;
      while (window.popResult(&solved)) {
        emitSolved(solved.stamps, solved.states, solved.frame_poses);
      }
    }

    if (pose_stamps.empty()) {
      result.error = "gnss-il4e: no epoch produced a pose";
      return result;
    }
    projectDisplayScans(0.0, true);
    bool display_written = false;
    if (display_mapper) {
      display_written = display_mapper->writeMap(conf, repo_root, T_ECEF_G,
                                                 "gnss-inertial-lidar-epipolar-4s");
    }
    if (!display_written && use_mapper_display && !display_poses.empty()) {
      writeGnssLidarCloud(conf, repo_root, display_poses, T_ECEF_map, have_map_fit, T_ECEF_G,
                          Eigen::Matrix4d::Identity(), display_poses.front().stamp,
                          display_poses.back().stamp, "gnss-inertial-lidar-epipolar-4s");
    } else if (!display_written) {
      writeGnssLidarCloudFromMap(conf, repo_root, display_map, T_ECEF_G,
                                 "gnss-inertial-lidar-epipolar-4s");
    }
    if (!writeTrajectory(solution, pose_stamps, pose_T, &error)) {
      result.error = error;
      return result;
    }
    result.frames = pose_stamps.size();
    result.poses = pose_stamps.size();
    result.solution_path = solution;
    result.ok = result.poses > 0 || result.cancelled;
    result.wall_seconds =
        std::chrono::duration<double>(std::chrono::steady_clock::now() - started).count();
    jo::logInfoF("gnss-il4e: %zu epoch(s), %zu pose(s), %zu output rejection(s), %.1f s",
                 epochs.size(), pose_stamps.size(), rejected_outputs, result.wall_seconds);
    jo::logInfoF("gnss-il4e timing: %zu image(s) %.1f s (%.1f ms/image), solve %.1f s, rest %.1f s",
                 image_count, image_seconds,
                 image_count > 0 ? 1000.0 * image_seconds / static_cast<double>(image_count) : 0.0,
                 solve_seconds, result.wall_seconds - image_seconds - solve_seconds);
    return result;
  }

  if (high_rate_visual) {
    AsyncVioWindow async_window(vio_options);
    async_window.setWorldToEcef(T_ECEF_G);
    auto& window = async_window;

    // Strict 4 s visual window: 10 Hz image states plus 20 Hz point-line observations.
    // Matches and 1 Hz DD epochs attach to image states in one graph with IMU.
    const double shift = conf.imu.time_shift;
    const double state_dt = 0.1;
    std::unordered_map<int, cv::Point2f> previous_image_tracks;
    std::size_t image_index = first_used;
    std::size_t epoch_index = 0;
    while (epoch_index < epochs.size() &&
           epochs[epoch_index].stamp < left[first_used].stamp - 1e-6) {
      ++epoch_index;
    }
    const auto positionAt = [&](double raw) -> Eigen::Vector3d {
      if (epochs.empty()) return Eigen::Vector3d::Zero();
      if (raw <= epochs.front().stamp) return giPositionAtEpoch(0);
      if (raw >= epochs.back().stamp) return giPositionAtEpoch(epochs.size() - 1);
      auto it = std::upper_bound(epochs.begin(), epochs.end(), raw,
                                 [](double value, const GnssDdEpoch& e) { return value < e.stamp; });
      const std::size_t after = static_cast<std::size_t>(it - epochs.begin());
      const std::size_t before = after - 1;
      const double span = epochs[after].stamp - epochs[before].stamp;
      const double a = span > 1e-9 ? (raw - epochs[before].stamp) / span : 0.0;
      return (1.0 - a) * giPositionAtEpoch(before) + a * giPositionAtEpoch(after);
    };
    const auto velocityAt = [&](double raw) -> Eigen::Vector3d {
      if (epochs.size() < 2) return Eigen::Vector3d::Zero();
      auto it = std::upper_bound(epochs.begin(), epochs.end(), raw,
                                 [](double value, const GnssDdEpoch& e) { return value < e.stamp; });
      std::size_t after = static_cast<std::size_t>(it - epochs.begin());
      if (after >= epochs.size()) after = epochs.size() - 1;
      const std::size_t before = after > 0 ? after - 1 : 0;
      const double span = epochs[after].stamp - epochs[before].stamp;
      if (span <= 1e-6) return Eigen::Vector3d::Zero();
      return R_enu.transpose() *
             ((giPositionAtEpoch(after) - giPositionAtEpoch(before)) / span);
    };

    Eigen::Matrix3d R_G_body = initial_R_G_body;
    const Eigen::Vector3d bg = vio_options.initial_bg;
    double previous_state_raw = left[first_used].stamp;
    double last_stamp = previous_state_raw + shift;
    Eigen::Vector3d last_p_G =
        R_enu.transpose() * (positionAt(previous_state_raw) - origin_ecef);
    bool have_previous = false;
    int previous_image_state = -1;
    double previous_image_ratio = 1.0;
    std::vector<VioVisualInterp> pending_visuals;
    std::vector<double> pose_stamps;
    std::vector<Eigen::Matrix4d> pose_T;
    std::size_t output_count = 0;
    double image_seconds = 0.0;
    double solve_seconds = 0.0;
    std::size_t image_count = 0;

    const auto processImages = [&](double up_to, double previous_state, double current_state,
                                   int current_state_index) -> bool {
      while (image_index < left.size() && left[image_index].stamp <= up_to + 1e-6) {
        if (cancel != nullptr && cancel->load()) {
          result.cancelled = true;
          return false;
        }
        const std::size_t image_i = image_index;
        ++image_index;
        if (right_for[image_i] < 0) continue;
        const auto image_started = std::chrono::steady_clock::now();
        cv::Mat image_left, image_right;
        if (!readFrame(conf, left[image_i], &image_left, &error) ||
            !readFrame(conf, right[static_cast<std::size_t>(right_for[image_i])], &image_right,
                       &error)) {
          continue;
        }
        if (image_left.channels() == 3) cv::cvtColor(image_left, image_left, cv::COLOR_BGR2GRAY);
        if (image_right.channels() == 3) cv::cvtColor(image_right, image_right, cv::COLOR_BGR2GRAY);
        EpipolarVoFrame frame;
        if (!vo.process(image_left, image_right, nullptr, 0.0, &frame)) continue;
        const std::vector<EpipolarTrack> tracks = vo.tracks();
        std::vector<Eigen::Vector4d> matches;
        matches.reserve(tracks.size());
        for (const EpipolarTrack& t : tracks) {
          auto it = previous_image_tracks.find(t.id);
          if (it == previous_image_tracks.end()) continue;
          matches.emplace_back(it->second.x, it->second.y, t.left.x, t.left.y);
        }
        const std::size_t visual_cap = static_cast<std::size_t>(
            std::max(20, conf.gnss_visual_4s_matches));
        if (matches.size() > visual_cap) {
          std::vector<Eigen::Vector4d> capped;
          capped.reserve(visual_cap);
          const std::size_t stride = (matches.size() + visual_cap - 1) / visual_cap;
          for (std::size_t q = 0; q < matches.size() && capped.size() < visual_cap; q += stride) {
            capped.push_back(matches[q]);
          }
          matches.swap(capped);
        }
        previous_image_tracks.clear();
        previous_image_tracks.reserve(tracks.size());
        for (const EpipolarTrack& t : tracks) previous_image_tracks.emplace(t.id, t.left);
        ui_left_image = image_left;
        ui_right_image = image_right;
        ui_left_points = frame.left_points;
        ui_right_points = frame.right_points;
        publish_image(image_i, left[image_i].stamp);
        image_seconds +=
            std::chrono::duration<double>(std::chrono::steady_clock::now() - image_started).count();
        ++image_count;

        const double t = left[image_i].stamp;
        const double span = current_state - previous_state;
        const double clamped_curr =
            span > 1e-9 ? std::min(1.0, std::max(0.0, (t - previous_state - shift) / span)) : 1.0;
        bool crosses = false;
        double prev_ratio = 0.0;
        if (previous_image_state == current_state_index) {
          prev_ratio = previous_image_ratio;
          crosses = false;
        } else if (previous_image_state == current_state_index - 1) {
          prev_ratio = previous_image_ratio;
          crosses = true;
        } else {
          previous_image_state = current_state_index;
          previous_image_ratio = clamped_curr;
          continue;
        }
        if (!matches.empty()) {
          VioVisualInterp observation;
          observation.matches = std::move(matches);
          observation.prev_ratio = std::min(1.0, std::max(0.0, prev_ratio));
          observation.curr_ratio = clamped_curr;
          observation.prev_in_previous_interval = crosses;
          pending_visuals.push_back(std::move(observation));
        }
        previous_image_state = current_state_index;
        previous_image_ratio = clamped_curr;
      }
      return true;
    };

    // Prime the front end at the first state image; no track matches yet.
    if (!processImages(previous_state_raw, previous_state_raw, previous_state_raw, 0)) {
      return result;
    }
    {
      Eigen::Matrix4d T_Gb = Eigen::Matrix4d::Identity();
      T_Gb.block<3, 3>(0, 0) = R_G_body;
      T_Gb.block<3, 1>(0, 3) = last_p_G;
      VioInput input;
      input.stamp = last_stamp;
      input.T_wc = T_Gb * T_bc;
      input.stationary = false;
      window.addFrame(input, {}, false);
      have_previous = true;
    }
    std::size_t state_index = 0;
    double target_raw = previous_state_raw + state_dt;
    auto emitSolved = [&](const std::vector<double>& stamps,
                          const std::vector<VioState>& states) {
      for (std::size_t k = 0; k < stamps.size(); ++k) {
        const double epoch_stamp = stamps[k];
        VioState state;
        if (k < states.size()) {
          state = states[k];
        } else {
          state = window.state();
          if (state.valid) {
            state.T_wc = state.T_wc * T_bc.inverse();
          }
        }
        if (!state.valid) {
          jo::logWarnF("gnss-ie vis4s: epoch %.3f produced no window state", epoch_stamp);
          continue;
        }
        const Eigen::Matrix4d T_ECEF_body = T_ECEF_G * state.T_wc;
        pose_stamps.push_back(epoch_stamp);
        pose_T.push_back(T_ECEF_body);
        R_G_body = state.T_wc.block<3, 3>(0, 0);
        ++output_count;
        if (progress != nullptr) {
          ProgressInfo info;
          info.frame = output_count;
          info.frames = epochs.size();
          info.stamp = epoch_stamp;
          info.tracked = true;
          info.x = T_ECEF_body(0, 3);
          info.y = T_ECEF_body(1, 3);
          info.z = T_ECEF_body(2, 3);
          progress(info, progress_user);
        }
        if (conf.debug_every > 0 &&
            (output_count < 5 ||
             output_count % static_cast<std::size_t>(conf.debug_every) == 0)) {
          jo::logInfoF("gnss-ie vis4s: epoch %.1f window %d p (%.2f %.2f %.2f)", epoch_stamp,
                       window.frames(), T_ECEF_body(0, 3), T_ECEF_body(1, 3),
                       T_ECEF_body(2, 3));
        }
      }
    };

    while (true) {
      {
        AsyncSolveResult solved;
        while (window.popResult(&solved)) emitSolved(solved.stamps, solved.states);
      }

      if (cancel != nullptr && cancel->load()) {
        result.cancelled = true;
        break;
      }
      std::size_t next_state = image_index;
      while (next_state < left.size() && left[next_state].stamp + 1e-9 < target_raw) {
        ++next_state;
      }
      if (next_state >= left.size()) break;
      const double raw = left[next_state].stamp;
      if (raw > end_stamp + 1e-6) break;
      if (!processImages(raw, previous_state_raw, raw, static_cast<int>(state_index + 1))) {
        break;
      }
      const double stamp = raw + shift;
      if (stamp <= last_stamp + 1e-9) {
        previous_state_raw = raw;
        target_raw = raw + state_dt;
        continue;
      }
      std::vector<VioImuSample> samples;
      {
        double previous = last_stamp;
        auto it = std::lower_bound(imu.begin(), imu.end(), last_stamp,
                                   [](const ImuSample& s, double t) { return s.stamp < t; });
        for (; it != imu.end() && it->stamp <= stamp + 1e-9; ++it) {
          if (it->stamp <= last_stamp + 1e-9) continue;
          const double end = std::min(it->stamp, stamp);
          const double dt = end - previous;
          if (dt <= 1e-9) break;
          VioImuSample sample;
          sample.stamp = end;
          sample.accel = Eigen::Vector3d(it->accel.x, it->accel.y, it->accel.z);
          sample.gyro = Eigen::Vector3d(it->gyro.x, it->gyro.y, it->gyro.z);
          samples.push_back(sample);
          R_G_body = R_G_body * expSO3((sample.gyro - bg) * dt);
          previous = end;
          if (end >= stamp - 1e-9) break;
        }
      }
      const Eigen::Vector3d p_G = R_enu.transpose() * (positionAt(raw) - origin_ecef);
      double speed = 0.0;
      if (have_previous) {
        speed = (p_G - last_p_G).norm() / std::max(1e-6, stamp - last_stamp);
      }
      Eigen::Matrix4d T_Gb = Eigen::Matrix4d::Identity();
      T_Gb.block<3, 3>(0, 0) = R_G_body;
      T_Gb.block<3, 1>(0, 3) = p_G;

      std::vector<std::pair<const GnssDdEpoch*, double>> attached;
      while (epoch_index < epochs.size() && epochs[epoch_index].stamp <= raw + 1e-6) {
        const double span = raw - previous_state_raw;
        const double ratio =
            span > 1e-9 ? (epochs[epoch_index].stamp - previous_state_raw - shift) / span : 1.0;
        attached.emplace_back(&epochs[epoch_index], std::min(1.0, std::max(0.0, ratio)));
        ++epoch_index;
      }

      VioInput input;
      input.stamp = stamp;
      input.T_wc = T_Gb * T_bc;
      input.stationary = have_previous && speed < 0.10;
      if (conf.gnss_4s_free_oldest || conf.gnss_position_sigma > 0.0) {
        input.has_gnss_position = true;
        input.gnss_position_ecef = T_ECEF_G.block<3, 3>(0, 0) * p_G + T_ECEF_G.block<3, 1>(0, 3);
      }
      const int visual_keyframe = std::max(1, conf.gnss_visual_4s_visual_keyframe);
      if (!pending_visuals.empty() &&
          static_cast<int>(state_index) % visual_keyframe == 0) {
        input.visual_interp = std::move(pending_visuals);
      }
      pending_visuals.clear();
      for (const auto& entry : attached) {
        VioInterpGnss epoch;
        epoch.ratio = entry.second;
        if (conf.gnss_code) epoch.code = entry.first->code;
        if (conf.gnss_phase) epoch.phase = entry.first->phase;
        input.gnss_interp.push_back(std::move(epoch));
      }
      if (conf.gnss_4s_velocity_prior_sigma > 0.0) {
        Eigen::Matrix<double, 6, 6> covariance = Eigen::Matrix<double, 6, 6>::Zero();
        const double sv = conf.gnss_4s_velocity_prior_sigma;
        const double sb = 0.50;
        covariance.block<3, 3>(0, 0) = sv * sv * Eigen::Matrix3d::Identity();
        covariance.block<3, 3>(3, 3) = sb * sb * Eigen::Matrix3d::Identity();
        input.has_velocity_bias_prior = true;
        input.velocity_bias_prior.head<3>() = velocityAt(raw);
        input.velocity_bias_prior.tail<3>() = vio_options.initial_ba;
        input.velocity_bias_information = covariance.inverse();
      }
      window.addFrame(input, samples, false);
      last_stamp = stamp;
      last_p_G = p_G;
      previous_state_raw = raw;
      have_previous = true;
      ++state_index;
      target_raw = raw + state_dt;

      if (attached.empty()) continue;
      std::vector<double> solve_stamps;
      solve_stamps.reserve(attached.size());
      for (const auto& entry : attached) solve_stamps.push_back(entry.first->stamp);
      const auto solve_started = std::chrono::steady_clock::now();
      window.solve(solve_stamps);
      solve_seconds +=
          std::chrono::duration<double>(std::chrono::steady_clock::now() - solve_started).count();
      if (epoch_index >= epochs.size()) break;
    }

    while (!window.idle()) {
      std::this_thread::sleep_for(std::chrono::milliseconds(5));
      AsyncSolveResult solved;
      while (window.popResult(&solved)) emitSolved(solved.stamps, solved.states);
    }
    {
      AsyncSolveResult solved;
      while (window.popResult(&solved)) emitSolved(solved.stamps, solved.states);
    }

    if (pose_stamps.empty()) {
      result.error = "gnss-ie vis4s: no epoch produced a pose";
      return result;
    }
    writeGnssLidarCloudOnTrajectory(conf, repo_root, lidar_poses, pose_stamps, pose_T, T_ECEF_G,
                                    "gnss-inertial-lidar-epipolar-4s");
    if (!writeTrajectory(solution, pose_stamps, pose_T, &error)) {
      result.error = error;
      return result;
    }
    result.frames = pose_stamps.size();
    result.poses = pose_stamps.size();
    result.solution_path = solution;
    result.ok = result.poses > 0 || result.cancelled;
    result.wall_seconds =
        std::chrono::duration<double>(std::chrono::steady_clock::now() - started).count();
    jo::logInfoF("gnss-ie vis4s: %zu epoch(s), %zu pose(s), %.1f s", epochs.size(),
                 pose_stamps.size(), result.wall_seconds);
    jo::logInfoF("gnss-ie vis4s timing: %zu image(s) %.1f s (%.1f ms/image), solve %.1f s, "
                 "rest %.1f s",
                 image_count, image_seconds,
                 image_count > 0 ? 1000.0 * image_seconds / static_cast<double>(image_count) : 0.0,
                 solve_seconds, result.wall_seconds - image_seconds - solve_seconds);
    return result;
  }

  for (std::size_t i = first_used; i < left.size(); ++i) {
    if (left[i].stamp > end_stamp) {
      break;
    }
    if (cancel != nullptr && cancel->load()) {
      result.cancelled = true;
      break;
    }
    if (right_for[i] < 0) {
      continue;
    }
    cv::Mat image_left, image_right;
    if (!readFrame(conf, left[i], &image_left, &error) ||
        !readFrame(conf, right[static_cast<std::size_t>(right_for[i])], &image_right, &error)) {
      jo::logWarnF("gnss-ie: frame %zu: %s", i, error.c_str());
      continue;
    }
    if (image_left.channels() == 3) cv::cvtColor(image_left, image_left, cv::COLOR_BGR2GRAY);
    if (image_right.channels() == 3) cv::cvtColor(image_right, image_right, cv::COLOR_BGR2GRAY);

    EpipolarVoFrame frame;
    if (!vo.process(image_left, image_right, nullptr, 0.0, &frame)) {
      continue;
    }
    if (visual_local_ba) {
      std::vector<Eigen::Vector4d> image_matches;
      const std::vector<EpipolarTrack> image_tracks = vo.tracks();
      image_matches.reserve(image_tracks.size());
      for (const EpipolarTrack& track : image_tracks) {
        auto previous = previous_image_tracks.find(track.id);
        if (previous == previous_image_tracks.end()) {
          continue;
        }
        image_matches.emplace_back(previous->second.x, previous->second.y, track.left.x,
                                   track.left.y);
      }
      VisualLocalFrame visual_frame;
      visual_frame.stamp = left[i].stamp;
      visual_frame.T_wc_front = frame.T_wc;
      visual_frame.matches = std::move(image_matches);
      visual_frame.stationary = frame.stationary;
      visual_interval.push_back(std::move(visual_frame));
      previous_image_tracks.clear();
      previous_image_tracks.reserve(image_tracks.size());
      for (const EpipolarTrack& track : image_tracks) {
        previous_image_tracks.emplace(track.id, track.left);
      }
    }
    ui_left_image = image_left;
    ui_right_image = image_right;
    ui_left_points = frame.left_points;
    ui_right_points = frame.right_points;
    publish_image(i, left[i].stamp);

    // Attach each image to the nearest GNSS epoch within one image interval.
    // The front end runs on every image to keep track ids alive.
    int epoch_index = -1;
    {
      auto it = std::lower_bound(epochs.begin(), epochs.end(), left[i].stamp,
                                 [](const GnssDdEpoch& e, double stamp) {
                                   return e.stamp < stamp;
                                 });
      double best = 0.031;
      if (it != epochs.end() && std::fabs(it->stamp - left[i].stamp) < best) {
        best = std::fabs(it->stamp - left[i].stamp);
        epoch_index = static_cast<int>(it - epochs.begin());
      }
      if (it != epochs.begin()) {
        --it;
        if (std::fabs(it->stamp - left[i].stamp) < best) {
          epoch_index = static_cast<int>(it - epochs.begin());
        }
      }
    }
    if (epoch_index < 0 || epoch_index == previous_epoch_index) {
      continue;
    }

    const std::vector<EpipolarTrack> tracks = vo.tracks();
    std::vector<Eigen::Vector4d> matches;
    matches.reserve(tracks.size());
    for (const EpipolarTrack& t : tracks) {
      auto it = previous_tracks.find(t.id);
      if (it == previous_tracks.end()) {
        continue;
      }
      matches.emplace_back(it->second.x, it->second.y, t.left.x, t.left.y);
    }

    const GnssDdEpoch& epoch = epochs[static_cast<std::size_t>(epoch_index)];
    const double sensor_stamp = epoch.stamp + conf.imu.time_shift;
    std::vector<VioImuSample> samples;
    if (have_previous_epoch && sensor_stamp > previous_stamp) {
      auto it = std::lower_bound(imu.begin(), imu.end(), previous_stamp,
                                 [](const ImuSample& sample, double stamp) {
                                   return sample.stamp < stamp;
                                 });
      double last_sample_stamp = previous_stamp;
      for (; it != imu.end() && it->stamp <= sensor_stamp; ++it) {
        if (it->stamp <= previous_stamp + 1e-9) {
          continue;
        }
        VioImuSample sample;
        sample.stamp = it->stamp;
        sample.accel = Eigen::Vector3d(it->accel.x, it->accel.y, it->accel.z);
        sample.gyro = Eigen::Vector3d(it->gyro.x, it->gyro.y, it->gyro.z);
        samples.push_back(sample);
        const double dt = std::max(0.0, it->stamp - last_sample_stamp);
        R_G_body = R_G_body * expSO3((sample.gyro - bg) * dt);
        last_sample_stamp = it->stamp;
      }
    }

    if (!have_window_frame) {
      R_G_body = initial_R_G_body;
    }

    const Eigen::Vector3d p_G =
        R_enu.transpose() * (initial_positions[static_cast<std::size_t>(epoch_index)] - origin_ecef);
    double speed = 0.0;
    if (have_previous_epoch) {
      const double dt = std::max(1e-6, sensor_stamp - previous_stamp);
      speed = (p_G - previous_position_g).norm() / dt;
    }
    const bool stationary = have_previous_epoch && speed < 0.10;

    Eigen::Matrix4d T_Gb = Eigen::Matrix4d::Identity();
    T_Gb.block<3, 3>(0, 0) = R_G_body;
    T_Gb.block<3, 1>(0, 3) = p_G;
    const Eigen::Matrix4d T_Gc = T_Gb * T_bc;
    Eigen::Matrix4d input_lidar_relative = Eigen::Matrix4d::Identity();
    std::vector<Eigen::Vector3d> input_lidar_scan;
    std::vector<float> input_lidar_intensity;
    bool have_input_lidar_relative = false;

    Eigen::Matrix4d current_lidar_T_wl = Eigen::Matrix4d::Identity();
    std::vector<Eigen::Vector3d> current_scan_body;
    std::vector<float> current_scan_intensity;
    int current_lidar_index = -1;
    bool have_current_lidar = false;
    if (use_lidar) {
      int lidar_index = -1;
      auto it = std::lower_bound(lidar_poses.begin(), lidar_poses.end(), epoch.stamp,
                                 [](const LidarPoseFrame& p, double stamp) {
                                   return p.stamp < stamp;
                                 });
      double best = 0.12;
      if (it != lidar_poses.end() && std::fabs(it->stamp - epoch.stamp) < best) {
        best = std::fabs(it->stamp - epoch.stamp);
        lidar_index = static_cast<int>(it - lidar_poses.begin());
      }
      if (it != lidar_poses.begin()) {
        --it;
        if (std::fabs(it->stamp - epoch.stamp) < best) {
          lidar_index = static_cast<int>(it - lidar_poses.begin());
        }
      }
      if (lidar_index >= 0) {
        const LidarPoseFrame& lidar_frame = lidar_poses[static_cast<std::size_t>(lidar_index)];
        const Eigen::Matrix4d& T_wl = lidar_frame.pose;
        if (!have_T_G_lidar) {
          T_G_lidar = T_Gb * T_bl * T_wl.inverse();
          have_T_G_lidar = true;
        }
        current_lidar_T_wl = T_wl;
        current_lidar_index = lidar_index;
        have_current_lidar = true;
        if (!lidar_frame.points_body.empty()) {
          input_lidar_scan = lidar_frame.points_body;
          input_lidar_intensity = lidar_frame.intensity;
          current_scan_body = lidar_frame.points_body;
          current_scan_intensity = lidar_frame.intensity;
          ++lidar_edges;
        }
        if (!local_ba && have_previous_lidar && input_lidar_scan.empty()) {
          const Eigen::Matrix4d T_lprev_lcur = previous_lidar_pose.inverse() * T_wl;
          input_lidar_relative = T_bl * T_lprev_lcur * T_bl.inverse();
          have_input_lidar_relative = true;
        }
        previous_lidar_pose = T_wl;
        have_previous_lidar = true;
      }
    }

    // Reject 1 Hz matches that disagree with the IMU or pure-GNSS prediction.
    if (have_previous_epoch && !matches.empty()) {
      const Eigen::Matrix3d K = vio_options.K;
      const Eigen::Matrix3d K_inv = K.inverse();
      const Eigen::Matrix3d Rcw_i = previous_camera_pose.block<3, 3>(0, 0).transpose();
      const Eigen::Vector3d tcw_i = -Rcw_i * previous_camera_pose.block<3, 1>(0, 3);
      const Eigen::Matrix3d Rcw_j = T_Gc.block<3, 3>(0, 0).transpose();
      const Eigen::Vector3d tcw_j = -Rcw_j * T_Gc.block<3, 1>(0, 3);
      const Eigen::Matrix3d R_ji = Rcw_j * Rcw_i.transpose();
      const Eigen::Vector3d t_ji = tcw_j - R_ji * tcw_i;
      Eigen::Matrix3d tx;
      tx << 0.0, -t_ji.z(), t_ji.y(), t_ji.z(), 0.0, -t_ji.x(), -t_ji.y(), t_ji.x(), 0.0;
      const Eigen::Matrix3d F = K_inv.transpose() * tx * R_ji * K_inv;
      std::vector<Eigen::Vector4d> filtered;
      filtered.reserve(matches.size());
      for (const Eigen::Vector4d& m : matches) {
        const Eigen::Vector3d x_prev(m(0), m(1), 1.0);
        const Eigen::Vector3d x_cur(m(2), m(3), 1.0);
        const Eigen::Vector3d l = F * x_prev;
        const double norm = std::hypot(l.x(), l.y());
        if (norm > 1e-9 && std::fabs(x_cur.dot(l)) / norm <= 3.0) {
          filtered.push_back(m);
        }
      }
      matches.swap(filtered);
    }

    // Local 20 Hz point-line BA over images since the previous epoch, compressed to one relative factor.
    // Front-end relative poses anchor the chain; point-line rows supply high-rate geometry.
    LocalVisualBaResult visual_rel;
    bool have_visual_rel = false;
    if (visual_local_ba && have_previous_epoch && !visual_interval.empty()) {
      std::string visual_error;
      if (runLocalVisualBa(conf, visual_interval, previous_camera_pose, previous_front_pose,
                           have_previous_front, previous_stamp, &visual_rel, &visual_error)) {
        have_visual_rel = true;
        ++visual_local_ba_edges;
        if (conf.debug_every > 0 &&
            (i < 5 || i % static_cast<std::size_t>(conf.debug_every) == 0)) {
          jo::logInfoF("gnss-ie local-visual: epoch %.1f %d image(s) rel t %.3f m sigma %.3f/%.4f",
                       epoch.stamp, visual_rel.frames,
                       visual_rel.T_rel.block<3, 1>(0, 3).norm(), visual_rel.trans_sigma,
                       visual_rel.rot_sigma);
        }
      } else {
        ++visual_local_ba_failures;
        if (conf.debug_every > 0) {
          jo::logWarnF("gnss-ie local-visual: epoch %.1f failed: %s", epoch.stamp,
                       visual_error.c_str());
        }
      }
    }

    // Local 10 Hz LiDAR BA over the interval, compressed to one camera-relative factor.
    // The local graph is in the body frame; T_bc converts the result to the camera frame.
    LocalLidarBaResult local_rel;
    bool have_local_rel = false;
    if (local_ba && have_previous_epoch) {
      const double shift = conf.imu.time_shift;
      std::vector<std::size_t> local_scan_indices;
      auto scan_it = std::lower_bound(lidar_poses.begin(), lidar_poses.end(), previous_stamp + 1e-6,
                                      [shift](const LidarPoseFrame& scan, double stamp) {
                                        return scan.stamp + shift < stamp;
                                      });
      for (; scan_it != lidar_poses.end() && scan_it->stamp + shift <= sensor_stamp + 1e-6;
           ++scan_it) {
        if (scan_it->stamp + shift > previous_stamp + 1e-6) {
          local_scan_indices.push_back(
              static_cast<std::size_t>(scan_it - lidar_poses.begin()));
        }
      }
      std::string local_error;
      if (runLocalLidarBa(conf, lidar_poses, local_scan_indices, previous_body_pose,
                          previous_velocity_g, T_bl, imu, previous_stamp, sensor_stamp,
                          &local_rel, &local_error)) {
        have_local_rel = true;
        ++local_ba_edges;
        if (conf.debug_every > 0 &&
            (i < 5 || i % static_cast<std::size_t>(conf.debug_every) == 0)) {
          jo::logInfoF("gnss-ile local-ba: epoch %.1f %d scan(s) rel t %.3f m sigma %.3f/%.4f",
                       epoch.stamp, local_rel.scans,
                       local_rel.T_rel.block<3, 1>(0, 3).norm(), local_rel.trans_sigma,
                       local_rel.rot_sigma);
        }
      } else {
        ++local_ba_failures;
        if (conf.debug_every > 0) {
          jo::logWarnF("gnss-ile local-ba: epoch %.1f failed: %s", epoch.stamp,
                       local_error.c_str());
        }
      }
    }

    VioInput input;
    input.stamp = sensor_stamp;
    input.T_wc = T_Gc;
    input.stationary = stationary;
    input.matches = matches;
    if (!input_lidar_scan.empty()) {
      input.lidar_scan_body = input_lidar_scan;
      input.lidar_scan_intensity = input_lidar_intensity;
    }
    if (have_local_rel) {
      const Eigen::Matrix4d T_bc_inv = T_bc.inverse();
      input.has_lidar_relative = true;
      input.lidar_relative = T_bc_inv * local_rel.T_rel * T_bc;
      input.lidar_relative_trans_sigma = local_rel.trans_sigma;
      input.lidar_relative_rot_sigma = local_rel.rot_sigma;
    } else if (have_input_lidar_relative) {
      input.has_lidar_relative = true;
      input.lidar_relative = input_lidar_relative;
      input.lidar_relative_trans_sigma = conf.lidar_window_relative_trans;
      input.lidar_relative_rot_sigma =
          conf.lidar_window_relative_rot_deg * 3.14159265358979323846 / 180.0;
    }
    if (have_visual_rel) {
      input.has_visual_relative = true;
      input.visual_relative = visual_rel.T_rel;
      input.visual_relative_trans_sigma = visual_rel.trans_sigma;
      input.visual_relative_rot_sigma = visual_rel.rot_sigma;
    }
    if (conf.gnss_code) input.gnss_code = epoch.code;
    if (conf.gnss_phase) input.gnss_phase = epoch.phase;

    window.addFrame(input, samples);
    const VioState& state = window.state();
    if (!state.valid) {
      jo::logWarnF("gnss-ie: epoch %.3f produced no window state", epoch.stamp);
      continue;
    }
    const Eigen::Matrix4d T_Gb_solved = state.T_wc * T_bc.inverse();
    const Eigen::Matrix4d T_ECEF_body = T_ECEF_G * T_Gb_solved;
    const bool progress_have_previous = have_previous_epoch;
    const Eigen::Matrix4d progress_previous_body = previous_body_pose;
    const double progress_previous_raw = previous_stamp - conf.imu.time_shift;
    pose_stamps.push_back(epoch.stamp);
    pose_T.push_back(T_ECEF_body);
    if (current_lidar_index >= 0) {
      map_pairs.emplace_back(
          lidar_poses[static_cast<std::size_t>(current_lidar_index)].pose.block<3, 1>(0, 3),
          T_ECEF_body.block<3, 1>(0, 3));
      if (fitRigidMap(map_pairs, &T_ECEF_map)) {
        have_map_fit = true;
      }
    }
    R_G_body = T_Gb_solved.block<3, 3>(0, 0);
    bg = state.bg;
    previous_body_pose = state.T_wc * T_bc.inverse();
    previous_position_g = p_G;
    previous_stamp = sensor_stamp;
    previous_epoch_index = epoch_index;
    previous_camera_pose = state.T_wc;
    previous_velocity_g = state.v_wb;
    previous_front_pose = frame.T_wc;
    have_previous_front = true;
    have_previous_epoch = true;
    have_window_frame = true;
    if (visual_local_ba) {
      visual_interval.clear();
    }
    matches_total += matches.size();
    ++added;

    previous_tracks.clear();
    previous_tracks.reserve(tracks.size());
    for (const EpipolarTrack& t : tracks) {
      previous_tracks.emplace(t.id, t.left);
    }

    if (conf.debug_every > 0 && (added <= 5 || added % static_cast<std::size_t>(conf.debug_every) == 0)) {
      const Eigen::Vector3d ecef_p = T_ECEF_body.block<3, 1>(0, 3);
      jo::logInfoF(
          "gnss-ie: epoch %.1f matches %zu tracks %zu, window (%.2f %.2f %.2f), v %.2f, "
          "bg (%.4f %.4f %.4f)",
          epoch.stamp, matches.size(), tracks.size(), ecef_p.x(), ecef_p.y(), ecef_p.z(),
          state.v_wb.norm(), state.bg.x(), state.bg.y(), state.bg.z());
    }
    if (progress != nullptr) {
      ProgressInfo info;
      info.frame = i;
      info.frames = left.size();
      info.stamp = epoch.stamp;
      info.tracked = true;
      info.x = T_ECEF_body(0, 3);
      info.y = T_ECEF_body(1, 3);
      info.z = T_ECEF_body(2, 3);
      // All 10 Hz scans since the last epoch, re-posed at interpolated fused body poses.
      std::vector<float> view_xyz;
      std::vector<float> view_intensity;
      if (current_lidar_index >= 0) {
        const Eigen::Matrix4d previous_ecef_body = T_ECEF_G * progress_previous_body;
        appendFusedScanCloudEcef(
            lidar_poses, static_cast<std::size_t>(previous_lidar_index + 1),
            static_cast<std::size_t>(current_lidar_index + 1), progress_have_previous,
            progress_previous_raw, previous_ecef_body, epoch.stamp, T_ECEF_body, T_bl, &view_xyz,
            &view_intensity);
        previous_lidar_index = current_lidar_index;
      }
      if (!view_xyz.empty()) {
        info.cloud_xyz = view_xyz.data();
        info.cloud_intensity = view_intensity.data();
        info.cloud_count = view_xyz.size() / 3;
        info.cloud_generation = added;
      }
      progress(info, progress_user);
    }
  }

  if (pose_stamps.empty()) {
    result.error = "gnss-ie: no epoch produced a pose";
    return result;
  }
  writeGnssLidarCloudOnTrajectory(conf, repo_root, lidar_poses, pose_stamps, pose_T, T_ECEF_G,
                                  "gnss-inertial-lidar-epipolar");
  if (!writeTrajectory(solution, pose_stamps, pose_T, &error)) {
    result.error = error;
    return result;
  }
  result.frames = added;
  result.poses = pose_stamps.size();
  result.solution_path = solution;
  result.ok = result.poses > 0 || result.cancelled;
  result.wall_seconds =
      std::chrono::duration<double>(std::chrono::steady_clock::now() - started).count();
  jo::logInfoF("gnss-ie: %zu epoch frame(s), %zu pose(s), %.1f point-line match(es), %zu LiDAR "
               "edge(s), %zu local-BA factor(s) (%zu failed), %.1f s",
               added, pose_stamps.size(), static_cast<double>(matches_total), lidar_edges,
               local_ba_edges, local_ba_failures, result.wall_seconds);
  if (visual_local_ba) {
    jo::logInfoF("gnss-ie: %zu local visual-BA factor(s), %zu failed", visual_local_ba_edges,
                 visual_local_ba_failures);
  }
  return result;
}

/// GIL: GNSS+IMU backbone with LiDAR scan-to-map relative poses on the body pose state.
/// Only the relative pose enters the window; the LiDAR map never anchors the trajectory.
RunResult runGnssInertialLidarConf(const Conf& conf, const std::string& repo_root,
                                   const std::string& solution,
                                   void (*progress)(const ProgressInfo&, void*),
                                   void* progress_user, const std::atomic<bool>* cancel) {
  RunResult result;
  const auto started = std::chrono::steady_clock::now();
  std::string error;

  std::vector<GnssDdEpoch> all_epochs;
  if (!prepareEpochs(conf, &all_epochs, &error)) {
    result.error = "gnss dd: " + error;
    return result;
  }
  std::vector<GnssDdEpoch> epochs;
  if (!selectEpochs(conf, all_epochs, &epochs, &error)) {
    result.error = "gnss selection: " + error;
    return result;
  }
  std::vector<ImuSample> imu;
  if (!collectImu(conf, &imu, &error) || imu.empty()) {
    result.error = "gnss-il: " + (error.empty() ? std::string("no IMU samples") : error);
    return result;
  }
  std::vector<LidarPoseFrame> lidar_poses;
  if (!buildLidarPoses(conf, &lidar_poses, &error)) {
    result.error = "gnss-il LiDAR: " + error;
    return result;
  }
  jo::logInfoF("gnss-il: %zu LiDAR scan pose(s), %.1f .. %.1f", lidar_poses.size(),
               lidar_poses.front().stamp, lidar_poses.back().stamp);

  std::vector<Eigen::Vector3d> initial_positions;
  std::vector<Eigen::Matrix4d> initial_poses;
  bool init_cancelled = false;
  if (!runGnssOnlyWindow(conf, epochs, nullptr, nullptr, cancel, &initial_positions,
                         &initial_poses, &init_cancelled, &error)) {
    result.error = "gnss-il initialisation: " + error;
    return result;
  }
  if (initial_positions.size() != epochs.size()) {
    result.error = "gnss-il initialisation: the GNSS window did not cover every epoch";
    return result;
  }
  if (init_cancelled) {
    result.cancelled = true;
    return result;
  }

  const Eigen::Vector3d origin_ecef = initial_positions.front();
  const jo::Geodetic origin_geodetic = jo::ecefToGeodetic(origin_ecef);
  const Eigen::Matrix3d R_enu = jo::enuToEcefRotation(origin_geodetic);
  Eigen::Matrix3d initial_R_G_body;
  std::string initial_attitude_detail;
  if (!initialAttitudeForRoute(imu, epochs, initial_positions, origin_ecef, R_enu,
                               &initial_R_G_body, &initial_attitude_detail)) {
    result.error = "gnss-il initial attitude: insufficient GNSS/IMU initialization data";
    return result;
  }
  jo::logInfoF("gnss-il: truth-free initial attitude: %s", initial_attitude_detail.c_str());
  Eigen::Matrix4d T_ECEF_G = Eigen::Matrix4d::Identity();
  T_ECEF_G.block<3, 3>(0, 0) = R_enu;
  T_ECEF_G.block<3, 1>(0, 3) = origin_ecef;

  Eigen::Matrix4d T_bl = Eigen::Matrix4d::Identity();
  for (int r = 0; r < 3; ++r) {
    for (int c = 0; c < 3; ++c) {
      T_bl(r, c) = conf.r_bl[r * 3 + c];
    }
    T_bl(r, 3) = conf.t_bl[r];
  }

  const bool local_ba = conf.lidar_local_ba;
  VioOptions vio_options;
  vio_options.window = std::max(2, std::min(conf.gnss_window, 32));
  vio_options.R_bc = Eigen::Matrix3d::Identity();
  vio_options.t_bc = Eigen::Vector3d::Zero();
  vio_options.bf = 1.0;
  vio_options.lidar = true;
  // The local BA supplies a compressed relative factor from all 10 Hz scans.
  // The 1 Hz joint map uses the epoch scan directly.
  vio_options.joint_lidar_map = true;
  vio_options.joint_lidar_sigma = conf.lidar_window_point_sigma;
  vio_options.joint_lidar_max_points = 300;
  vio_options.lidar_relative_body = local_ba;
  vio_options.lvi_visual = false;
  vio_options.visual_only = false;
  vio_options.vo_anchor = false;
  vio_options.anchor_per_frame = false;
  vio_options.marginalize = false;
  vio_options.full_slide = false;
  vio_options.fix_oldest = true;
  vio_options.fix_biases = conf.gnss_fix_biases;
  vio_options.initial_bg = Eigen::Vector3d::Zero();
  vio_options.initial_ba = Eigen::Vector3d::Zero();
  vio_options.bias_prior_sigma = 0.1;
  vio_options.lidar_relative_trans_sigma = conf.lidar_window_relative_trans;
  vio_options.lidar_relative_rot_sigma =
      conf.lidar_window_relative_rot_deg * 3.14159265358979323846 / 180.0;
  vio_options.gnss = true;
  vio_options.gnss_weight = conf.gnss_weight;
  vio_options.gnss_code_huber_delta = conf.gnss_code_huber;
  vio_options.gnss_position_sigma = 0.0;
  vio_options.gnss_yaw_sigma = 0.0;
  vio_options.gnss_float_ambiguity = conf.gnss_float_ambiguity;  // float ambiguity; fixed arcs use ambiguity_fixed
  vio_options.gnss_phase_gate = 1.0;
  vio_options.gnss_ambiguity_prior_sigma = conf.gnss_ambiguity_prior;  // prior sigma for unfixed phase bias
  applyGnssGateOverrides(conf, &vio_options);
  vio_options.gnss_lever =
      Eigen::Vector3d(conf.gnss_lever[0], conf.gnss_lever[1], conf.gnss_lever[2]);
  vio_options.calib = ORB_SLAM3::IMU::Calib(
      Sophus::SE3f(Eigen::Matrix3f::Identity(), Eigen::Vector3f::Zero()),
      static_cast<float>(conf.imu.noise_gyro), static_cast<float>(conf.imu.noise_acc),
      static_cast<float>(conf.imu.gyro_walk), static_cast<float>(conf.imu.acc_walk));
  VioWindow window(vio_options);
  window.setWorldToEcef(T_ECEF_G);

  std::vector<double> pose_stamps;
  std::vector<Eigen::Matrix4d> pose_T;
  bool have_previous = false;
  double previous_stamp = 0.0;
  Eigen::Vector3d previous_position_g = Eigen::Vector3d::Zero();
  Eigen::Vector3d previous_velocity_g = Eigen::Vector3d::Zero();
  Eigen::Matrix3d R_G_body = Eigen::Matrix3d::Identity();
  Eigen::Vector3d bg = Eigen::Vector3d::Zero();
  Eigen::Vector3d ba = Eigen::Vector3d::Zero();
  Eigen::Matrix4d previous_body_pose = Eigen::Matrix4d::Identity();
  Eigen::Matrix4d previous_lidar_pose = Eigen::Matrix4d::Identity();
  Eigen::Matrix4d T_G_lidar = Eigen::Matrix4d::Identity();
  bool have_previous_lidar = false;
  bool have_T_G_lidar = false;
  std::size_t lidar_edges = 0;
  std::size_t local_ba_edges = 0;
  std::size_t local_ba_failures = 0;
  int previous_lidar_index = -1;
  std::vector<std::pair<Eigen::Vector3d, Eigen::Vector3d>> map_pairs;
  Eigen::Matrix4d T_ECEF_map = Eigen::Matrix4d::Identity();
  bool have_map_fit = false;
  for (std::size_t i = 0; i < epochs.size(); ++i) {

    if (cancel != nullptr && cancel->load()) {
      result.cancelled = true;
      break;
    }
    const double sensor_stamp = epochs[i].stamp + conf.imu.time_shift;
    std::vector<VioImuSample> samples;
    if (have_previous && sensor_stamp > previous_stamp) {
      auto it = std::lower_bound(imu.begin(), imu.end(), previous_stamp,
                                 [](const ImuSample& sample, double stamp) {
                                   return sample.stamp < stamp;
                                 });
      double last_sample_stamp = previous_stamp;
      for (; it != imu.end() && it->stamp <= sensor_stamp; ++it) {
        if (it->stamp <= previous_stamp + 1e-9) {
          continue;
        }
        VioImuSample sample;
        sample.stamp = it->stamp;
        sample.accel = Eigen::Vector3d(it->accel.x, it->accel.y, it->accel.z);
        sample.gyro = Eigen::Vector3d(it->gyro.x, it->gyro.y, it->gyro.z);
        samples.push_back(sample);
        const double dt = std::max(0.0, it->stamp - last_sample_stamp);
        R_G_body = R_G_body * expSO3((sample.gyro - bg) * dt);
        last_sample_stamp = it->stamp;
      }
    }
    if (!have_previous) {
      R_G_body = initial_R_G_body;
    }

    const Eigen::Vector3d p_G =
        R_enu.transpose() * (initial_positions[i] - origin_ecef);
    double speed = 0.0;
    if (have_previous) {
      const double dt = std::max(1e-6, sensor_stamp - previous_stamp);
      speed = (p_G - previous_position_g).norm() / dt;
    }
    const bool stationary = have_previous && speed < 0.10;

    Eigen::Matrix4d T_Gb = Eigen::Matrix4d::Identity();
    T_Gb.block<3, 3>(0, 0) = R_G_body;
    T_Gb.block<3, 1>(0, 3) = p_G;

    VioInput input;
    input.stamp = sensor_stamp;
    input.T_wc = T_Gb;  // R_bc = I: the vertex is the body pose
    input.stationary = stationary;
    if (conf.gnss_code) input.gnss_code = epochs[i].code;
    if (conf.gnss_phase) input.gnss_phase = epochs[i].phase;

    // Local high-rate LiDAR BA for this interval, compressed to one relative-pose factor.
    // Start state is the previous 1 Hz body pose; scans are the 10 Hz scans up to this epoch.
    if (local_ba && have_previous) {
      const double shift = conf.imu.time_shift;
      std::vector<std::size_t> local_scan_indices;
      auto it = std::lower_bound(lidar_poses.begin(), lidar_poses.end(), previous_stamp + 1e-6,
                                 [shift](const LidarPoseFrame& scan, double stamp) {
                                   return scan.stamp + shift < stamp;
                                 });
      for (; it != lidar_poses.end() && it->stamp + shift <= sensor_stamp + 1e-6; ++it) {
        if (it->stamp + shift > previous_stamp + 1e-6) {
          local_scan_indices.push_back(static_cast<std::size_t>(it - lidar_poses.begin()));
        }
      }
      LocalLidarBaResult local_rel;
      std::string local_error;
      if (runLocalLidarBa(conf, lidar_poses, local_scan_indices, previous_body_pose,
                          previous_velocity_g, T_bl, imu, previous_stamp, sensor_stamp,
                          &local_rel, &local_error)) {
        input.has_lidar_relative = true;
        input.lidar_relative = local_rel.T_rel;
        input.lidar_relative_trans_sigma = local_rel.trans_sigma;
        input.lidar_relative_rot_sigma = local_rel.rot_sigma;
        ++local_ba_edges;
        if (conf.debug_every > 0 && (i < 5 || i % static_cast<std::size_t>(conf.debug_every) == 0)) {
          jo::logInfoF("gnss-il local-ba: epoch %.1f %d scan(s) rel t %.3f m sigma %.3f/%.4f",
                       epochs[i].stamp, local_rel.scans, local_rel.T_rel.block<3, 1>(0, 3).norm(),
                       local_rel.trans_sigma, local_rel.rot_sigma);
        }
      } else {
        ++local_ba_failures;
        if (conf.debug_every > 0) {
          jo::logWarnF("gnss-il local-ba: epoch %.1f failed: %s", epochs[i].stamp,
                       local_error.c_str());
        }
      }
    }

    int lidar_index = -1;
    Eigen::Matrix4d current_lidar_T_wl = Eigen::Matrix4d::Identity();
    std::vector<Eigen::Vector3d> current_scan_body;
    std::vector<float> current_scan_intensity;
    bool have_current_lidar = false;
    {
      auto it = std::lower_bound(lidar_poses.begin(), lidar_poses.end(), epochs[i].stamp,
                                 [](const LidarPoseFrame& p, double stamp) {
                                   return p.stamp < stamp;
                                 });
      double best = 0.12;
      if (it != lidar_poses.end() && std::fabs(it->stamp - epochs[i].stamp) < best) {
        best = std::fabs(it->stamp - epochs[i].stamp);
        lidar_index = static_cast<int>(it - lidar_poses.begin());
      }
      if (it != lidar_poses.begin()) {
        --it;
        if (std::fabs(it->stamp - epochs[i].stamp) < best) {
          lidar_index = static_cast<int>(it - lidar_poses.begin());
        }
      }
    }
    if (lidar_index >= 0) {
      const LidarPoseFrame& lidar_frame = lidar_poses[static_cast<std::size_t>(lidar_index)];
      const Eigen::Matrix4d& T_wl = lidar_frame.pose;
      if (!have_T_G_lidar) {
        T_G_lidar = T_Gb * T_bl * T_wl.inverse();
        have_T_G_lidar = true;
      }
      current_lidar_T_wl = T_wl;
      have_current_lidar = true;
      if (!lidar_frame.points_body.empty()) {
        input.lidar_scan_body = lidar_frame.points_body;
        input.lidar_scan_intensity = lidar_frame.intensity;
        current_scan_body = lidar_frame.points_body;
        current_scan_intensity = lidar_frame.intensity;
        ++lidar_edges;
      }
      if (!local_ba && have_previous_lidar && input.lidar_scan_body.empty()) {
        const Eigen::Matrix4d T_lprev_lcur = previous_lidar_pose.inverse() * T_wl;
        input.has_lidar_relative = true;
        input.lidar_relative = T_bl * T_lprev_lcur * T_bl.inverse();
        input.lidar_relative_trans_sigma = conf.lidar_window_relative_trans;
        input.lidar_relative_rot_sigma =
            conf.lidar_window_relative_rot_deg * 3.14159265358979323846 / 180.0;
      }
      previous_lidar_pose = T_wl;
      have_previous_lidar = true;
    }

    window.addFrame(input, samples);
    const VioState& state = window.state();
    if (!state.valid) {
      jo::logWarnF("gnss-il: epoch %.3f produced no window state", epochs[i].stamp);
      continue;
    }
    const Eigen::Matrix4d T_ECEF_body = T_ECEF_G * state.T_wc;
    const bool progress_have_previous = have_previous;
    const Eigen::Matrix4d progress_previous_body = previous_body_pose;
    const double progress_previous_raw = previous_stamp - conf.imu.time_shift;
    pose_stamps.push_back(epochs[i].stamp);
    pose_T.push_back(T_ECEF_body);
    if (lidar_index >= 0) {
      map_pairs.emplace_back(lidar_poses[static_cast<std::size_t>(lidar_index)].pose.block<3, 1>(0, 3),
                             T_ECEF_body.block<3, 1>(0, 3));
      if (fitRigidMap(map_pairs, &T_ECEF_map)) {
        have_map_fit = true;
      }
    }
    R_G_body = state.T_wc.block<3, 3>(0, 0);
    bg = state.bg;
    ba = state.ba;
    previous_body_pose = state.T_wc;
    previous_velocity_g = state.v_wb;
    previous_position_g = p_G;
    previous_stamp = sensor_stamp;
    have_previous = true;

    if (conf.debug_every > 0 && (i < 5 || i % static_cast<std::size_t>(conf.debug_every) == 0)) {
      const Eigen::Vector3d p = T_ECEF_body.block<3, 1>(0, 3);
      jo::logInfoF("gnss-il: epoch %.1f lidar %d edges %zu window (%.2f %.2f %.2f) v %.2f",
                   epochs[i].stamp, lidar_index, lidar_edges, p.x(), p.y(), p.z(),
                   state.v_wb.norm());
    }
    if (progress != nullptr) {
      ProgressInfo info;
      info.frame = i + 1;
      info.frames = epochs.size();
      info.stamp = epochs[i].stamp;
      info.tracked = true;
      info.x = T_ECEF_body(0, 3);
      info.y = T_ECEF_body(1, 3);
      info.z = T_ECEF_body(2, 3);
      // All 10 Hz scans since the last epoch, re-posed on the fused trajectory.
      std::vector<float> view_xyz;
      std::vector<float> view_intensity;
      if (lidar_index >= 0) {
        const Eigen::Matrix4d previous_ecef_body = T_ECEF_G * progress_previous_body;
        appendFusedScanCloudEcef(
            lidar_poses, static_cast<std::size_t>(previous_lidar_index + 1),
            static_cast<std::size_t>(lidar_index + 1), progress_have_previous,
            progress_previous_raw, previous_ecef_body, epochs[i].stamp, T_ECEF_body, T_bl, &view_xyz,
            &view_intensity);
        previous_lidar_index = lidar_index;
      }
      if (!view_xyz.empty()) {
        info.cloud_xyz = view_xyz.data();
        info.cloud_intensity = view_intensity.data();
        info.cloud_count = view_xyz.size() / 3;
        info.cloud_generation = i + 1;
      }
      progress(info, progress_user);
    }
  }

  if (pose_stamps.empty()) {
    result.error = "gnss-il: no epoch produced a pose";
    return result;
  }
  writeGnssLidarCloudOnTrajectory(conf, repo_root, lidar_poses, pose_stamps, pose_T, T_ECEF_G,
                                  "gnss-inertial-lidar");
  if (!writeTrajectory(solution, pose_stamps, pose_T, &error)) {
    result.error = error;
    return result;
  }
  result.frames = pose_stamps.size();
  result.poses = pose_stamps.size();
  result.solution_path = solution;
  result.ok = result.poses > 0 || result.cancelled;
  result.wall_seconds =
      std::chrono::duration<double>(std::chrono::steady_clock::now() - started).count();
  jo::logInfoF("gnss-il: %zu epoch(s), %zu pose(s), %zu LiDAR edge(s), %zu local-BA factor(s) "
               "(%zu failed), %.1f s",
               epochs.size(), pose_stamps.size(), lidar_edges, local_ba_edges, local_ba_failures,
               result.wall_seconds);
  return result;
}

/// Strict GIL window: one 4 s graph with 10 Hz body states and a state at each GNSS epoch.
/// DD, IMU preintegration and the joint point-to-plane map share this VioWindow.
RunResult runGnssInertialLidar4sConf(const Conf& conf, const std::string& repo_root,
                                     const std::string& solution,
                                     void (*progress)(const ProgressInfo&, void*),
                                     void* progress_user, const std::atomic<bool>* cancel) {
  RunResult result;
  const auto started = std::chrono::steady_clock::now();
  std::string error;

  std::vector<GnssDdEpoch> all_epochs;
  if (!prepareEpochs(conf, &all_epochs, &error)) {
    result.error = "gnss dd: " + error;
    return result;
  }
  std::vector<GnssDdEpoch> epochs;
  if (!selectEpochs(conf, all_epochs, &epochs, &error)) {
    result.error = "gnss selection: " + error;
    return result;
  }
  std::vector<ImuSample> imu;
  if (!collectImu(conf, &imu, &error) || imu.empty()) {
    result.error = "gnss-il4: " + (error.empty() ? std::string("no IMU samples") : error);
    return result;
  }
  // GLI uses the same online point-plane and persistent-map chain as GVIL.
  // Scans are loaded lazily from the online persistent map.
  std::vector<std::pair<double, std::string>> scan_files;
  if (!listLidarScans(conf.lidar_dir, &scan_files, &error) || scan_files.empty()) {
    result.error = "gnss-il4 LiDAR: " + (error.empty() ? std::string("no scans") : error);
    return result;
  }
  jo::logInfoF("gnss-il4: %zu LiDAR scan(s), %.1f .. %.1f; lazy online loading",
               scan_files.size(), scan_files.front().first, scan_files.back().first);
  // Kept empty for diagnostic-only paths that take a mapper frame list.
  std::vector<LidarPoseFrame> lidar_poses;

  std::vector<Eigen::Vector3d> initial_positions;
  std::vector<Eigen::Matrix4d> initial_poses;
  bool init_cancelled = false;
  if (!runGnssOnlyWindow(conf, epochs, nullptr, nullptr, cancel, &initial_positions,
                         &initial_poses, &init_cancelled, &error)) {
    result.error = "gnss-il4 initialisation: " + error;
    return result;
  }
  if (initial_positions.size() != epochs.size()) {
    result.error = "gnss-il4 initialisation: the GNSS window did not cover every epoch";
    return result;
  }
  if (init_cancelled) {
    result.cancelled = true;
    return result;
  }
  const auto gi_started = std::chrono::steady_clock::now();
  std::unique_ptr<GiSmoothedProvider> gi_provider;
  if (conf.gnss_gi_init && conf.gnss_gi_streaming) {
    gi_provider = std::make_unique<GiSmoothedProvider>(conf, epochs, imu, initial_positions);
    gi_provider->start();
  } else if (conf.gnss_gi_init) {
    std::vector<Eigen::Vector3d> gi_positions;
    std::string gi_error;
    if (runGiSmoothedWindow(conf, epochs, imu, initial_positions, &gi_positions, &gi_error)) {
      initial_positions = std::move(gi_positions);
      jo::logInfoF("gnss-il4: GI smoothed initializer %.1f s",
                   std::chrono::duration<double>(std::chrono::steady_clock::now() - gi_started).count());
    } else {
      jo::logWarnF("gnss-il4: GI smoothed initializer failed (%s); using bootstrap",
                   gi_error.c_str());
    }
  }

  Eigen::Vector3d origin_ecef = initial_positions.front();
  if (gi_provider) {
    Eigen::Vector3d gi_origin;
    std::string origin_error;
    if (gi_provider->position(0, &gi_origin, cancel, &origin_error)) {
      origin_ecef = gi_origin;
    } else if (cancel != nullptr && cancel->load()) {
      result.cancelled = true;
      return result;
    }
  }
  const jo::Geodetic origin_geodetic = jo::ecefToGeodetic(origin_ecef);
  const Eigen::Matrix3d R_enu = jo::enuToEcefRotation(origin_geodetic);
  Eigen::Matrix4d T_ECEF_G = Eigen::Matrix4d::Identity();
  T_ECEF_G.block<3, 3>(0, 0) = R_enu;
  T_ECEF_G.block<3, 1>(0, 3) = origin_ecef;

  bool gi_fallback_logged = false;
  const auto giPositionAtEpoch = [&](std::size_t index) -> Eigen::Vector3d {
    if (gi_provider) {
      Eigen::Vector3d position;
      std::string gi_error;
      if (gi_provider->position(index, &position, cancel, &gi_error)) return position;
      if (!gi_fallback_logged) {
        jo::logWarnF("gnss-il4: GI smoothed position unavailable at epoch %zu (%s); using bootstrap",
                     index, gi_error.c_str());
        gi_fallback_logged = true;
      }
    }
    return initial_positions[index];
  };
  const auto giEnuAtEpoch = [&](std::size_t index) -> Eigen::Vector3d {
    return R_enu.transpose() * (giPositionAtEpoch(index) - origin_ecef);
  };

  Eigen::Matrix3d initial_R_G_body;
  std::string initial_attitude_detail;
  if (gi_provider) {
    bool gi_attitude_cancelled = false;
    if (initialAttitudeStreaming(gi_provider.get(), imu, epochs, origin_ecef, R_enu, cancel,
                                 &initial_R_G_body, &initial_attitude_detail,
                                 &gi_attitude_cancelled)) {
      jo::logInfoF("gnss-il4: GI smoothed initializer ready %.1f s",
                   std::chrono::duration<double>(std::chrono::steady_clock::now() - gi_started).count());
    } else if (gi_attitude_cancelled || (cancel != nullptr && cancel->load())) {
      result.cancelled = true;
      return result;
    } else {
      const std::string gi_error = gi_provider->errorText();
      gi_provider.reset();
      jo::logWarnF("gnss-il4: GI smoothed initializer failed (%s); using bootstrap",
                   gi_error.c_str());
      if (!initialAttitudeForRoute(imu, epochs, initial_positions, origin_ecef, R_enu,
                                   &initial_R_G_body, &initial_attitude_detail)) {
        result.error = "gnss-il4 initial attitude: insufficient GNSS/IMU initialization data";
        return result;
      }
    }
  } else if (!initialAttitudeForRoute(imu, epochs, initial_positions, origin_ecef, R_enu,
                                      &initial_R_G_body, &initial_attitude_detail)) {
    result.error = "gnss-il4 initial attitude: insufficient GNSS/IMU initialization data";
    return result;
  }
  jo::logInfoF("gnss-il4: truth-free initial attitude: %s", initial_attitude_detail.c_str());
  const auto interpolatePosition = [&](double stamp) -> Eigen::Vector3d {
    if (stamp <= epochs.front().stamp) return giEnuAtEpoch(0);
    if (stamp >= epochs.back().stamp) return giEnuAtEpoch(epochs.size() - 1);
    auto it = std::upper_bound(epochs.begin(), epochs.end(), stamp,
                               [](double value, const GnssDdEpoch& epoch) {
                                 return value < epoch.stamp;
                               });
    const std::size_t after = static_cast<std::size_t>(it - epochs.begin());
    const std::size_t before = after - 1;
    const double span = epochs[after].stamp - epochs[before].stamp;
    const double a = span > 1e-9 ? (stamp - epochs[before].stamp) / span : 0.0;
    return Eigen::Vector3d((1.0 - a) * giEnuAtEpoch(before) + a * giEnuAtEpoch(after));
  };

  Eigen::Matrix4d T_bl = Eigen::Matrix4d::Identity();
  for (int r = 0; r < 3; ++r) {
    for (int c = 0; c < 3; ++c) {
      T_bl(r, c) = conf.r_bl[r * 3 + c];
    }
    T_bl(r, 3) = conf.t_bl[r];
  }

  // Display/saved map: the same cached mapper map as GVIL; feeds the UI and PCD only.
  // Point-plane factors use the online persistent map built from scan.points_body.
  CloudAccumulator display_map(conf.cloud_voxel,
                               static_cast<std::size_t>(conf.cloud_max_points));
  bool use_cached_display = false;
  if (!conf.display_map.empty()) {
    std::string cache_path = conf.display_map;
    const bool absolute = !cache_path.empty() &&
                          (cache_path[0] == '/' || cache_path.find(':') != std::string::npos);
    if (!absolute) cache_path = repo_root + "/" + cache_path;
    CloudMap cached_map;
    std::string cache_error;
    if (loadCloudMap(cache_path, &cached_map, &cache_error) && !cached_map.points.empty()) {
      const Eigen::Matrix3d R_ecef_enu = T_ECEF_G.block<3, 3>(0, 0);
      const Eigen::Vector3d shift =
          R_ecef_enu.transpose() * (cached_map.origin_ecef - T_ECEF_G.block<3, 1>(0, 3));
      for (std::size_t k = 0; k < cached_map.points.size(); ++k) {
        display_map.add(Eigen::Vector3d(cached_map.points[k] + shift),
                        k < cached_map.intensity.size() ? cached_map.intensity[k] : 0.0f);
      }
      use_cached_display = true;
      jo::logInfoF("gnss-il4: display map cache %zu point(s) from %s", display_map.size(),
                   cache_path.c_str());
    } else {
      jo::logWarnF("gnss-il4: display map cache unavailable (%s)", cache_error.c_str());
    }
  }

  struct DisplayScan {
    std::vector<Eigen::Vector3d> body;
    std::vector<float> intensity;
    std::vector<double> rel_time;
  };
  std::map<double, DisplayScan> display_scans;

  if (conf.imu_probe) {
    // Compare raw 0.1 s IMU preintegration with the mapper's body relative motion.
    Eigen::Vector3d probe_gyro = Eigen::Vector3d::Zero();
    Eigen::Vector3d probe_accel = Eigen::Vector3d::Zero();
    std::size_t probe_count = 0;
    for (const ImuSample& sample : imu) {
      if (sample.stamp < epochs.front().stamp) continue;
      if (sample.stamp > epochs.front().stamp + 2.0) break;
      probe_gyro += Eigen::Vector3d(sample.gyro.x, sample.gyro.y, sample.gyro.z);
      probe_accel += Eigen::Vector3d(sample.accel.x, sample.accel.y, sample.accel.z);
      ++probe_count;
    }
    if (probe_count > 0) {
      probe_gyro /= static_cast<double>(probe_count);
      probe_accel /= static_cast<double>(probe_count);
    }
    const Eigen::Vector3d probe_ba =
        probe_accel - Eigen::Vector3d(0.0, 0.0, conf.imu.gravity);
    const ORB_SLAM3::IMU::Bias bias(static_cast<float>(probe_ba.x()),
                                    static_cast<float>(probe_ba.y()),
                                    static_cast<float>(probe_ba.z()),
                                    static_cast<float>(probe_gyro.x()),
                                    static_cast<float>(probe_gyro.y()),
                                    static_cast<float>(probe_gyro.z()));
    const ORB_SLAM3::IMU::Calib calib(
        Sophus::SE3f(Eigen::Matrix3f::Identity(), Eigen::Vector3f::Zero()),
        static_cast<float>(conf.imu.noise_gyro), static_cast<float>(conf.imu.noise_acc),
        static_cast<float>(conf.imu.gyro_walk), static_cast<float>(conf.imu.acc_walk));
    const double shift = conf.imu.time_shift;
    const Eigen::Vector3d gravity(0.0, 0.0, -conf.imu.gravity);
    // Map the mapper body trajectory into ENU using the IMU/GNSS initial attitude.
    Eigen::Matrix4d T_Gb_first = Eigen::Matrix4d::Identity();
    T_Gb_first.block<3, 3>(0, 0) = initial_R_G_body;
    T_Gb_first.block<3, 1>(0, 3) = giEnuAtEpoch(0);
    std::size_t first_scan = 0;
    while (first_scan < lidar_poses.size() &&
           lidar_poses[first_scan].stamp < epochs.front().stamp) {
      ++first_scan;
    }
    if (first_scan >= lidar_poses.size()) {
      result.error = "imu-probe: no scan after the first epoch";
      return result;
    }
    const Eigen::Matrix4d T_wb_first = lidar_poses[first_scan].pose * T_bl.inverse();
    const Eigen::Matrix4d T_wb_first_inv = T_wb_first.inverse();
    auto bodyPose = [&](std::size_t k) {
      return T_Gb_first * (T_wb_first_inv * (lidar_poses[k].pose * T_bl.inverse()));
    };
    auto bodyVelocity = [&](std::size_t k) -> Eigen::Vector3d {
      const std::size_t i0 = k == 0 ? 0 : k - 1;
      const std::size_t i1 = std::min(k + 1, lidar_poses.size() - 1);
      const double dt = lidar_poses[i1].stamp - lidar_poses[i0].stamp;
      if (dt <= 1e-9) return Eigen::Vector3d::Zero();
      return Eigen::Vector3d((bodyPose(i1).block<3, 1>(0, 3) -
                              bodyPose(i0).block<3, 1>(0, 3)) / dt);
    };
    int logged = 0;
    std::vector<Eigen::Vector3d> rot_errors;
    std::vector<Eigen::Vector3d> pos_errors;
    Eigen::Matrix3d c_rot_sum = Eigen::Matrix3d::Zero();
    Eigen::Matrix3d c_vel_sum = Eigen::Matrix3d::Zero();
    Eigen::Matrix3d c_pos_sum = Eigen::Matrix3d::Zero();
    double gyro_dot = 0.0, gyro_sq = 0.0, acc_dot = 0.0, acc_sq = 0.0;
    for (std::size_t k = 1; k + 1 < lidar_poses.size(); ++k) {
      const double t0 = lidar_poses[k - 1].stamp + shift;
      const double t1 = lidar_poses[k].stamp + shift;
      const double dt = t1 - t0;
      if (dt < 0.05 || dt > 0.20) continue;
      const Eigen::Matrix4d T0 = bodyPose(k - 1);
      const Eigen::Matrix4d T1 = bodyPose(k);
      const Eigen::Vector3d p0 = T0.block<3, 1>(0, 3);
      const Eigen::Vector3d p1 = T1.block<3, 1>(0, 3);
      const double speed = (p1 - p0).norm() / dt;
      if (speed < 2.0) continue;
      ORB_SLAM3::IMU::Preintegrated pre(bias, calib);
      auto it = std::lower_bound(imu.begin(), imu.end(), t0,
                                 [](const ImuSample& sample, double stamp) {
                                   return sample.stamp < stamp;
                                 });
      double previous = t0;
      for (; it != imu.end() && it->stamp <= t1 + 1e-9; ++it) {
        if (it->stamp <= t0 + 1e-9) continue;
        const double end = std::min(it->stamp, t1);
        const double step = end - previous;
        if (step <= 1e-9) break;
        pre.IntegrateNewMeasurement(
            Eigen::Vector3f(it->accel.x, it->accel.y, it->accel.z),
            Eigen::Vector3f(it->gyro.x, it->gyro.y, it->gyro.z), static_cast<float>(step));
        previous = end;
        if (end >= t1 - 1e-9) break;
      }
      if (pre.dT <= 1e-6f) continue;
      const Eigen::Matrix3d dR = pre.GetDeltaRotation(bias).cast<double>();
      const Eigen::Vector3d dV = pre.GetDeltaVelocity(bias).cast<double>();
      const Eigen::Vector3d dP = pre.GetDeltaPosition(bias).cast<double>();
      const Eigen::Matrix3d R0 = T0.block<3, 3>(0, 0);
      const Eigen::Matrix3d R1 = T1.block<3, 3>(0, 0);
      const Eigen::Matrix3d dR_mapper = R0.transpose() * R1;
      const Eigen::Vector3d rot_err = ORB_SLAM3::LogSO3(dR.transpose() * dR_mapper);
      const Eigen::Vector3d rot_imu = ORB_SLAM3::LogSO3(dR);
      const Eigen::Vector3d rot_mapper = ORB_SLAM3::LogSO3(dR_mapper);
      const Eigen::Vector3d v0 = bodyVelocity(k - 1);
      const Eigen::Vector3d v1 = bodyVelocity(k);
      const Eigen::Vector3d dv_expected = R0.transpose() * (v1 - v0 - gravity * dt);
      const Eigen::Vector3d dp_expected =
          R0.transpose() * (p1 - p0 - v0 * dt - 0.5 * gravity * dt * dt);
      gyro_dot += rot_imu.dot(rot_mapper);
      gyro_sq += rot_imu.squaredNorm();
      acc_dot += dV.dot(dv_expected);
      acc_sq += dV.squaredNorm();
      rot_errors.push_back(rot_err);
      pos_errors.push_back(dP - dp_expected);
      c_rot_sum += pre.C.block<3, 3>(0, 0).cast<double>();
      c_vel_sum += pre.C.block<3, 3>(3, 3).cast<double>();
      c_pos_sum += pre.C.block<3, 3>(6, 6).cast<double>();
      if (logged < 5) {
        jo::logInfoF("imu-probe: t %.1f speed %.2f dt %.3f imu_rot %.3f mapper_rot %.3f "
                     "rot_err %.4f dv_err %.3f dp_err %.3f",
                     lidar_poses[k].stamp, speed, dt,
                     Eigen::AngleAxisd(dR).angle(), Eigen::AngleAxisd(dR_mapper).angle(),
                     rot_err.norm(), (dV - dv_expected).norm(), (dP - dp_expected).norm());
        ++logged;
      }
    }
    if (!rot_errors.empty()) {
      Eigen::Vector3d rot_mean = Eigen::Vector3d::Zero();
      Eigen::Vector3d pos_mean = Eigen::Vector3d::Zero();
      for (const Eigen::Vector3d& e : rot_errors) rot_mean += e;
      for (const Eigen::Vector3d& e : pos_errors) pos_mean += e;
      rot_mean /= static_cast<double>(rot_errors.size());
      pos_mean /= static_cast<double>(pos_errors.size());
      Eigen::Matrix3d rot_cov = Eigen::Matrix3d::Zero();
      Eigen::Matrix3d pos_cov = Eigen::Matrix3d::Zero();
      for (std::size_t k = 0; k < rot_errors.size(); ++k) {
        const Eigen::Vector3d dr = rot_errors[k] - rot_mean;
        const Eigen::Vector3d dp = pos_errors[k] - pos_mean;
        rot_cov += dr * dr.transpose();
        pos_cov += dp * dp.transpose();
      }
      const double count = static_cast<double>(rot_errors.size());
      rot_cov /= count;
      pos_cov /= count;
      c_rot_sum /= count;
      c_vel_sum /= count;
      c_pos_sum /= count;
      const double rot_emp =
          std::sqrt(std::max(1e-18, (rot_cov(0, 0) + rot_cov(1, 1) + rot_cov(2, 2)) / 3.0));
      const double pos_emp =
          std::sqrt(std::max(1e-18, (pos_cov(0, 0) + pos_cov(1, 1) + pos_cov(2, 2)) / 3.0));
      const double rot_model =
          std::sqrt(std::max(1e-18, (c_rot_sum(0, 0) + c_rot_sum(1, 1) + c_rot_sum(2, 2)) / 3.0));
      const double vel_model =
          std::sqrt(std::max(1e-18, (c_vel_sum(0, 0) + c_vel_sum(1, 1) + c_vel_sum(2, 2)) / 3.0));
      const double pos_model =
          std::sqrt(std::max(1e-18, (c_pos_sum(0, 0) + c_pos_sum(1, 1) + c_pos_sum(2, 2)) / 3.0));
      jo::logInfoF("imu-cal: N=%zu rot_emp=%.3g rot_model=%.3g rot_factor=%.3g "
                   "vel_model=%.3g pos_emp=%.3g pos_model=%.3g pos_factor=%.3g",
                   rot_errors.size(), rot_emp, rot_model, rot_emp / rot_model, vel_model,
                   pos_emp, pos_model, pos_emp / pos_model);
      jo::logInfoF("imu-scale: gyro=%.6f accel=%.6f (dot/sq %.3g %.3g %.3g %.3g)",
                   gyro_sq > 0.0 ? gyro_dot / gyro_sq : 1.0,
                   acc_sq > 0.0 ? acc_dot / acc_sq : 1.0, gyro_dot, gyro_sq, acc_dot, acc_sq);
    }

    result.ok = true;
    result.wall_seconds =
        std::chrono::duration<double>(std::chrono::steady_clock::now() - started).count();
    jo::logInfoF("imu-probe: done");
    return result;
  }

  const int kWindowFrames = std::max(10, conf.gnss_lidar_4s_frames);
  VioOptions vio_options;
  vio_options.window = kWindowFrames;
  vio_options.R_bc = Eigen::Matrix3d::Identity();
  vio_options.t_bc = Eigen::Vector3d::Zero();
  vio_options.bf = 1.0;
  vio_options.lidar = true;
  vio_options.joint_lidar_map = false;
  // Rebuild the local point-to-plane map from optimized window/keyframe poses each solve.
  vio_options.joint_lidar_persistent =
      !conf.gnss_lidar_4s_mapper_points && !conf.gnss_lidar_4s_rebuild_map;
  vio_options.joint_lidar_rebuild =
      !conf.gnss_lidar_4s_mapper_points && conf.gnss_lidar_4s_rebuild_map;
  vio_options.lidar_point_sigma = 0.10;
  vio_options.lidar_point_huber_delta = 3.0;
  vio_options.joint_lidar_map_cap = 800000;
  vio_options.lidar_plane_body = conf.gnss_lidar_4s_mapper_points;
  vio_options.joint_lidar_voxel = 0.5;
  // 45 overlapping scans at 300 points overcount the same planes;
  // use the 1 Hz route's point density instead.
  vio_options.joint_lidar_max_points = 60;
  vio_options.joint_lidar_sigma = conf.lidar_window_point_sigma;
  vio_options.joint_lidar_huber_delta = 3.0;
  // Skip only degenerate intervals; a 0.10 s threshold also drops valid 0.1009 s intervals.
  vio_options.min_imu_dt = 1e-6;
  vio_options.compute_covariance = false;  // unused for the trajectory; skip the dense eigen solve
  vio_options.solver_gauss_newton = conf.gnss_lidar_4s_gauss_newton;
  vio_options.solver_iterations = conf.gnss_lidar_4s_solver_iterations;
  vio_options.visual_only = false;
  vio_options.vo_anchor = false;
  vio_options.anchor_per_frame = false;
  // Marginalize scans that leave the 4 s window into a prior on the boundary scan.
  // The prior carries velocity direction across the window slide.
  vio_options.marginalize = true;
  vio_options.full_slide = false;
  vio_options.allow_large_marginalize_window = true;
  vio_options.high_rate_block_schur = true;
  // The oldest scan is the absolute gauge, fixed at its GNSS-only pose.
  // Position and attitude come from the GNSS-only initialization above.
  vio_options.fix_oldest = true;
  // While parked there is no yaw observation; anchoring the oldest parked pose
  // keeps the heading at the IMU/gravity initial attitude until motion.
  vio_options.fix_oldest_stationary = true;
  // Same-instant velocity gauge across the slide.
  vio_options.carry_slide_velocity_bias_prior = true;
  vio_options.slide_velocity_sigma = 0.05;
  // Hold the parked-start gyro bias estimate.
  vio_options.fix_biases = true;
  // Estimate IMU biases over the parked prefix when the vehicle starts stationary.
  std::vector<double> early_stamps(epochs.size());
  for (std::size_t i = 0; i < epochs.size(); ++i) early_stamps[i] = epochs[i].stamp;
  const double static_window = staticBiasWindow(early_stamps, initial_positions, 30.0);
  Eigen::Vector3d static_gyro = Eigen::Vector3d::Zero();
  Eigen::Vector3d static_accel = Eigen::Vector3d::Zero();
  std::size_t static_count = 0;
  for (const ImuSample& sample : imu) {
    if (sample.stamp < epochs.front().stamp) continue;
    if (sample.stamp > epochs.front().stamp + static_window) break;
    static_gyro += Eigen::Vector3d(sample.gyro.x, sample.gyro.y, sample.gyro.z);
    static_accel += Eigen::Vector3d(sample.accel.x, sample.accel.y, sample.accel.z);
    ++static_count;
  }
  if (static_count > 0) {
    static_gyro /= static_cast<double>(static_count);
    static_accel /= static_cast<double>(static_count);
  }
  static_gyro *= conf.imu_gyro_scale;
  static_accel *= conf.imu_accel_scale;
  const Eigen::Vector3d gravity_body =
      initial_R_G_body.transpose() * Eigen::Vector3d(0.0, 0.0, conf.imu.gravity);
  const bool moving_start = startsMoving(early_stamps, initial_positions);
  Eigen::Vector3d static_ba = Eigen::Vector3d::Zero();
  if (!moving_start) {
    static_ba = static_accel - gravity_body;
  }
  if (moving_start) {
    static_gyro = Eigen::Vector3d::Zero();
    jo::logInfoF("gnss-il4: moving start; using zero IMU bias");
  }
  // Noise sigmas for the local scan-chain factors.
  vio_options.imu_rotation_noise_scale = conf.gnss_4s_imu_rotation_scale;
  vio_options.imu_velocity_noise_scale = conf.gnss_4s_imu_velocity_scale;
  vio_options.imu_position_noise_scale = conf.gnss_4s_imu_position_scale;
  vio_options.imu_scale_states = false;
  vio_options.imu_scale_fixed = false;
  vio_options.initial_gyro_scale = Eigen::Vector3d::Ones();
  vio_options.initial_accel_scale = Eigen::Vector3d::Ones();
  vio_options.imu_scale_fixed = false;
  vio_options.imu_scale_prior_sigma = 0.005;
  vio_options.initial_bg = static_gyro;
  vio_options.initial_ba = static_ba;

  // Fixed ENU transform of the mapper body trajectory.
  Eigen::Matrix4d T_Gb_mapper_first = Eigen::Matrix4d::Identity();
  Eigen::Matrix4d T_wb_mapper_first = Eigen::Matrix4d::Identity();
  bool have_mapper_velocity_frame = false;
  {
    std::size_t first_scan = 0;
    while (first_scan < lidar_poses.size() &&
           lidar_poses[first_scan].stamp < epochs.front().stamp) {
      ++first_scan;
    }
    if (first_scan < lidar_poses.size()) {
      T_wb_mapper_first = lidar_poses[first_scan].pose * T_bl.inverse();
      T_Gb_mapper_first.block<3, 3>(0, 0) = initial_R_G_body;
      T_Gb_mapper_first.block<3, 1>(0, 3) = giEnuAtEpoch(0);
      have_mapper_velocity_frame = true;
    }
  }
  Eigen::Matrix4d T_G_lidar = Eigen::Matrix4d::Identity();
  if (have_mapper_velocity_frame) {
    T_G_lidar = T_Gb_mapper_first * T_wb_mapper_first.inverse();
  }
  Eigen::Vector3d last_mapper_p = Eigen::Vector3d::Zero();
  double last_mapper_stamp = 0.0;
  bool have_last_mapper = false;
  vio_options.bias_prior_sigma = 0.1;
  vio_options.gnss = true;
  vio_options.gnss_weight = conf.gnss_weight;
  vio_options.gnss_code_huber_delta = conf.gnss_code_huber;
  vio_options.gnss_position_sigma = conf.gnss_position_sigma;
  vio_options.gnss_yaw_sigma = 0.0;
  vio_options.gnss_gauge_rot_sigma = conf.gnss_gauge_rot_deg * 3.14159265358979323846 / 180.0;
  vio_options.gnss_float_ambiguity = conf.gnss_float_ambiguity;  // float ambiguity; fixed arcs use ambiguity_fixed
  vio_options.gnss_phase_gate = 1.0;
  vio_options.gnss_ambiguity_prior_sigma = conf.gnss_ambiguity_prior;  // prior sigma for unfixed phase bias
  applyGnssGateOverrides(conf, &vio_options);
  vio_options.gnss_lever =
      Eigen::Vector3d(conf.gnss_lever[0], conf.gnss_lever[1], conf.gnss_lever[2]);
  vio_options.calib = ORB_SLAM3::IMU::Calib(
      Sophus::SE3f(Eigen::Matrix3f::Identity(), Eigen::Vector3f::Zero()),
      static_cast<float>(conf.imu.noise_gyro), static_cast<float>(conf.imu.noise_acc),
      static_cast<float>(conf.imu.gyro_walk), static_cast<float>(conf.imu.acc_walk));
  VioWindow window(vio_options);
  window.setWorldToEcef(T_ECEF_G);

  Eigen::Matrix3d R_G_body = initial_R_G_body;
  Eigen::Vector3d bg = Eigen::Vector3d::Zero();
  const double imu_shift = conf.imu.time_shift;
  Eigen::Vector3d last_position_g = interpolatePosition(epochs.front().stamp);
  double last_stamp = epochs.front().stamp + imu_shift;
  double last_epoch_stamp = epochs.front().stamp + imu_shift;
  bool have_last = false;
  Eigen::Matrix4d T_Gb_anchor = Eigen::Matrix4d::Identity();
  Eigen::Matrix4d T_wb_anchor = Eigen::Matrix4d::Identity();
  bool have_mapper_anchor = false;

  const auto samplesBetween = [&](double from, double to) {
    std::vector<VioImuSample> samples;
    if (!(to > from + 1e-9)) return samples;
    auto it = std::lower_bound(imu.begin(), imu.end(), from,
                               [](const ImuSample& sample, double stamp) {
                                 return sample.stamp < stamp;
                               });
    double previous = from;
    for (; it != imu.end() && it->stamp <= to + 1e-9; ++it) {
      if (it->stamp <= from + 1e-9) continue;
      VioImuSample sample;
      sample.stamp = it->stamp;
      sample.accel = conf.imu_accel_scale * Eigen::Vector3d(it->accel.x, it->accel.y, it->accel.z);
      sample.gyro = conf.imu_gyro_scale * Eigen::Vector3d(it->gyro.x, it->gyro.y, it->gyro.z);
      const double dt = std::max(0.0, it->stamp - previous);
      R_G_body = R_G_body * expSO3((sample.gyro - bg) * dt);
      previous = it->stamp;
      samples.push_back(sample);
    }
    return samples;
  };

  std::vector<double> pose_stamps;
  std::vector<Eigen::Matrix4d> pose_T;
  std::vector<std::pair<Eigen::Vector3d, Eigen::Vector3d>> map_pairs;
  Eigen::Matrix4d T_ECEF_map = Eigen::Matrix4d::Identity();
  // map->G alignment from the GNSS-only trajectory.
  std::vector<std::pair<Eigen::Vector3d, Eigen::Vector3d>> map_pairs_gnss;
  Eigen::Matrix4d T_ECEF_map_gnss = Eigen::Matrix4d::Identity();
  const Eigen::Matrix3d R_G_lidar_init = T_G_lidar.block<3, 3>(0, 0);
  const double yaw_lidar_init = std::atan2(R_G_lidar_init(1, 0), R_G_lidar_init(0, 0));
  bool have_map_fit = false;
  bool have_T_G_lidar = have_mapper_velocity_frame;
  std::size_t output_count = 0;
  std::size_t progress_scan_cursor = 0;
  std::unordered_map<double, Eigen::Matrix4d> solved_scan_poses;
  // Live map: recent mapper world points clipped to 60 m around the current fused pose.
  // Each scan is already registered into the mapper's voxel map.
  std::deque<std::pair<Eigen::Vector3f, float> > lidar_view_points;
  std::vector<float> lidar_view_xyz;
  std::vector<float> lidar_view_intensity;
  std::size_t lidar_view_generation = 0;
  const float kLidarViewRadius = 60.0f;
  const std::size_t kLidarViewMaxPoints = 40000;

  // Project scans with their final poses once they leave the sliding window.
  std::map<double, Eigen::Matrix4d> display_latest_poses;
  Eigen::Matrix4d display_previous_pose = Eigen::Matrix4d::Identity();
  double display_previous_raw = 0.0;
  bool display_have_previous = false;
  const auto projectDisplayScans = [&](double before_raw, bool flush) {
    auto scan_it = display_scans.begin();
    while (scan_it != display_scans.end()) {
      const double raw = scan_it->first;
      if (!flush && raw >= before_raw - 1e-9) break;
      auto pose_it = display_latest_poses.find(raw);
      if (pose_it == display_latest_poses.end()) {
        scan_it = display_scans.erase(scan_it);
        continue;
      }
      const DisplayScan& scan = scan_it->second;
      const Eigen::Matrix4d& T_wb = pose_it->second;
      const double span = raw - display_previous_raw;
      bool interpolate = display_have_previous && span > 1e-6 && span < 0.5;
      const Eigen::Matrix3d R_current = T_wb.block<3, 3>(0, 0);
      const Eigen::Vector3d t_current = T_wb.block<3, 1>(0, 3);
      if (interpolate) {
        const Eigen::Matrix3d R_previous = display_previous_pose.block<3, 3>(0, 0);
        const Eigen::Vector3d t_previous = display_previous_pose.block<3, 1>(0, 3);
        const Eigen::Vector3d delta = t_current - t_previous;
        Eigen::Quaterniond q_rel(R_previous.transpose() * R_current);
        q_rel.normalize();
        const double angle = 2.0 * std::acos(std::min(1.0, std::fabs(q_rel.w())));
        if (delta.norm() > 2.0 || angle > 0.35) interpolate = false;
      }
      constexpr int kDeskewBins = 32;
      std::array<Eigen::Matrix3d, kDeskewBins> R_bins;
      std::array<Eigen::Vector3d, kDeskewBins> t_bins;
      if (interpolate) {
        const Eigen::Matrix3d R_previous = display_previous_pose.block<3, 3>(0, 0);
        const Eigen::Vector3d t_previous = display_previous_pose.block<3, 1>(0, 3);
        Eigen::Quaterniond q_relative(R_previous.transpose() * R_current);
        q_relative.normalize();
        const Eigen::Vector3d delta_t = t_current - t_previous;
        for (int b = 0; b < kDeskewBins; ++b) {
          const double ratio = (b + 0.5) / kDeskewBins;
          const Eigen::Quaterniond q_at =
              Eigen::Quaterniond::Identity().slerp(ratio, q_relative);
          R_bins[b] = R_previous * q_at.toRotationMatrix();
          t_bins[b] = t_previous + ratio * delta_t;
        }
      }
      for (std::size_t q = 0; q < scan.body.size(); ++q) {
        Eigen::Matrix3d R_at = R_current;
        Eigen::Vector3d t_at = t_current;
        if (interpolate && q < scan.rel_time.size()) {
          const double ratio = std::min(
              1.0, std::max(0.0, (scan.rel_time[q] + span) / span));
          const int bin = std::min(
              kDeskewBins - 1, std::max(0, static_cast<int>(ratio * kDeskewBins)));
          R_at = R_bins[bin];
          t_at = t_bins[bin];
        }
        Eigen::Vector3d world = R_at * scan.body[q] + t_at;
        if (interpolate) {
          const Eigen::Vector3d rigid = R_current * scan.body[q] + t_current;
          if ((world - rigid).squaredNorm() > 16.0) world = rigid;
        }
        display_map.add(world, q < scan.intensity.size() ? scan.intensity[q] : 0.0f);
      }
      display_previous_pose = T_wb;
      display_previous_raw = raw;
      display_have_previous = true;
      scan_it = display_scans.erase(scan_it);
    }
  };

  // One state per 10 Hz LiDAR scan; GNSS epochs attach to the scan that closes their interval.
  // The 1 Hz DD measurement interpolates between two 10 Hz states.
  const auto addScan = [&](double raw_stamp, const LidarPoseFrame* scan,
                           const std::vector<std::pair<const GnssDdEpoch*, double>>& attached)
      -> bool {
    const double stamp = raw_stamp + imu_shift;
    const std::vector<VioImuSample> samples = samplesBetween(last_stamp, stamp);
    // Initialise each epoch from the GNSS-only position and gyro-propagated attitude.
    // Anchor the oldest pose at this absolute gauge; the LiDAR map supplies local shape.
    Eigen::Matrix4d T_Gb = Eigen::Matrix4d::Identity();
    T_Gb.block<3, 3>(0, 0) = R_G_body;
    T_Gb.block<3, 1>(0, 3) = interpolatePosition(raw_stamp);
    const Eigen::Vector3d p_G = T_Gb.block<3, 1>(0, 3);
    double speed = 0.0;
    if (have_last && stamp > last_stamp + 1e-9) {
      speed = (p_G - last_position_g).norm() / (stamp - last_stamp);
    }
    VioInput input;
    input.stamp = stamp;
    input.T_wc = T_Gb;
    input.stationary = have_last && speed < 0.10;
    if (conf.gnss_4s_free_oldest || conf.gnss_position_sigma > 0.0) {
      input.has_gnss_position = true;
      input.gnss_position_ecef = T_ECEF_G.block<3, 3>(0, 0) * p_G + T_ECEF_G.block<3, 1>(0, 3);
    }
    if (have_mapper_velocity_frame && conf.gnss_4s_velocity_prior_sigma > 0.0) {
      Eigen::Matrix4d T_wb_mapper = scan->pose * T_bl.inverse();
      {
        const Eigen::Matrix4d T_Gb_mapper =
            T_Gb_mapper_first * (T_wb_mapper_first.inverse() * T_wb_mapper);
        const Eigen::Vector3d p_mapper = T_Gb_mapper.block<3, 1>(0, 3);
        if (have_last_mapper && raw_stamp > last_mapper_stamp + 1e-9) {
          const Eigen::Vector3d v_mapper =
              (p_mapper - last_mapper_p) / (raw_stamp - last_mapper_stamp);
          Eigen::Matrix<double, 6, 6> covariance = Eigen::Matrix<double, 6, 6>::Zero();
          const double sv = 0.20;
          const double sb = 0.50;
          const double rho = 0.0;
          covariance.block<3, 3>(0, 0) = sv * sv * Eigen::Matrix3d::Identity();
          covariance.block<3, 3>(3, 3) = sb * sb * Eigen::Matrix3d::Identity();
          covariance.block<3, 3>(0, 3) = rho * sv * sb * Eigen::Matrix3d::Identity();
          covariance.block<3, 3>(3, 0) = covariance.block<3, 3>(0, 3);
          // The mapper's scan-to-scan velocity is the only absolute-velocity observation
          // once the parked zero-velocity priors leave the window.
          input.has_velocity_bias_prior = true;
          input.velocity_bias_prior.head<3>() = v_mapper;
          input.velocity_bias_prior.tail<3>() = static_ba;
          input.velocity_bias_information = covariance.inverse();
        }
        last_mapper_p = p_mapper;
        last_mapper_stamp = raw_stamp;
        have_last_mapper = true;
      }
    }
    // Absolute-velocity gauge from the GNSS-only trajectory by 1 Hz central difference.
    // The bias half is kept loose.
    if (initial_positions.size() == epochs.size() && epochs.size() >= 2 &&
        conf.gnss_4s_velocity_prior_sigma > 0.0) {
      std::size_t nearest = 0;
      while (nearest + 1 < epochs.size() && epochs[nearest + 1].stamp <= raw_stamp) {
        ++nearest;
      }
      const std::size_t lo = nearest > 0 ? nearest - 1 : 0;
      const std::size_t hi = std::min(nearest + 1, epochs.size() - 1);
      const double span_epoch = epochs[hi].stamp - epochs[lo].stamp;
      Eigen::Matrix<double, 6, 6> covariance = Eigen::Matrix<double, 6, 6>::Zero();
      const double sv = conf.gnss_4s_velocity_prior_sigma;
      const double sb = 0.50;
      covariance.block<3, 3>(0, 0) = sv * sv * Eigen::Matrix3d::Identity();
      covariance.block<3, 3>(3, 3) = sb * sb * Eigen::Matrix3d::Identity();
      if (span_epoch > 1e-6) {
        input.has_velocity_bias_prior = true;
        input.velocity_bias_prior.head<3>() =
            R_enu.transpose() * ((giPositionAtEpoch(hi) - giPositionAtEpoch(lo)) / span_epoch);
        input.velocity_bias_prior.tail<3>() = static_ba;
        input.velocity_bias_information = covariance.inverse();
      }
    }
    if (conf.gnss_lidar_4s_mapper_points) {
      appendPlanePoints(*scan, T_G_lidar, T_bl, &input.lidar_points);
    } else {
      input.lidar_scan_body = scan->points_body;
      input.lidar_scan_intensity = scan->intensity;
    }
    // Live/UI map source: the mapper's registered world points, kept in a bounded deque.
    // Clipped to 60 m at publish time.
    if (scan != nullptr) {
      for (std::size_t k = 0; k < scan->points_world.size(); ++k) {
        lidar_view_points.emplace_back(scan->points_world[k].cast<float>(),
                                       k < scan->intensity_world.size() ? scan->intensity_world[k]
                                                                        : 0.0f);
      }
      while (lidar_view_points.size() > 600000) lidar_view_points.pop_front();
    }
    for (const auto& entry : attached) {
      VioInterpGnss epoch;
      epoch.ratio = entry.second;
      if (conf.gnss_code) epoch.code = entry.first->code;
      if (conf.gnss_phase) epoch.phase = entry.first->phase;
      input.gnss_interp.push_back(std::move(epoch));
    }
    window.addFrame(input, samples, false);
    last_stamp = stamp;
    last_position_g = p_G;
    have_last = true;
    if (attached.empty()) {
      return true;
    }
    window.solve();
    const auto solved_poses = window.solvedFramePoses();
    for (const auto& entry : solved_poses) {
      const double raw_pose = entry.first - imu_shift;
      solved_scan_poses[raw_pose] = T_ECEF_G * entry.second;
      display_latest_poses[raw_pose] = entry.second;
    }
    if (!solved_poses.empty()) {
      projectDisplayScans(solved_poses.front().first - imu_shift, false);
    }
    // Align the mapper map to G from the GNSS-only trajectory, independent of LiDAR factors.
    // Position-only fit gives yaw and translation; roll/pitch stay fixed.
    if (scan != nullptr && conf.gnss_lidar_4s_mapper_points) {
      const Eigen::Vector3d mapper_body = (scan->pose * T_bl.inverse()).block<3, 1>(0, 3);
      for (const auto& entry : attached) {
        const std::size_t ei = static_cast<std::size_t>(entry.first - epochs.data());
        if (ei < initial_positions.size()) {
          map_pairs_gnss.emplace_back(mapper_body, giPositionAtEpoch(ei));
        }
      }
      if (map_pairs_gnss.size() >= 10) {
        Eigen::Vector3d mean = Eigen::Vector3d::Zero();
        for (const auto& pair : map_pairs_gnss) mean += pair.first;
        mean /= static_cast<double>(map_pairs_gnss.size());
        double extent = 0.0;
        for (const auto& pair : map_pairs_gnss) {
          extent = std::max(extent, (pair.first - mean).norm());
        }
        if (extent > 3.0 && fitRigidMap(map_pairs_gnss, &T_ECEF_map_gnss)) {
          const Eigen::Matrix4d fit_G = T_ECEF_G.inverse() * T_ECEF_map_gnss;
          const double yaw_fit = std::atan2(fit_G(1, 0), fit_G(0, 0));
          const Eigen::Matrix3d Rz_fit =
              Eigen::AngleAxisd(yaw_fit, Eigen::Vector3d::UnitZ()).toRotationMatrix();
          const Eigen::Matrix3d Rz_init =
              Eigen::AngleAxisd(yaw_lidar_init, Eigen::Vector3d::UnitZ()).toRotationMatrix();
          T_G_lidar.block<3, 3>(0, 0) = Rz_fit * Rz_init.transpose() * R_G_lidar_init;
          T_G_lidar.block<3, 1>(0, 3) = fit_G.block<3, 1>(0, 3);
          have_T_G_lidar = true;
        }
      }
    }
    const std::vector<VioState>& solved_states = window.solvedInterpolatedStates();
    for (std::size_t entry_index = 0; entry_index < attached.size(); ++entry_index) {
      const auto& entry = attached[entry_index];
      const GnssDdEpoch* epoch = entry.first;
      VioState state;
      if (entry_index < solved_states.size()) {
        state = solved_states[entry_index];
      } else if (!window.interpolatedState(entry.second, &state)) {
        state.valid = false;
      }
      if (!state.valid) {
        jo::logWarnF("gnss-il4: epoch %.3f produced no window state", epoch->stamp);
        return false;
      }
      const Eigen::Matrix4d T_ECEF_body = T_ECEF_G * state.T_wc;
      pose_stamps.push_back(epoch->stamp);
      pose_T.push_back(T_ECEF_body);
      R_G_body = state.T_wc.block<3, 3>(0, 0);
      bg = state.bg;
      last_epoch_stamp = stamp;
      T_Gb_anchor = state.T_wc;
      if (interpolateLidarBodyPose(lidar_poses, epoch->stamp, T_bl, &T_wb_anchor)) {
        have_mapper_anchor = true;
      }
      ++output_count;

      if (!lidar_poses.empty()) {
        auto nearest = std::lower_bound(lidar_poses.begin(), lidar_poses.end(), epoch->stamp,
                                        [](const LidarPoseFrame& frame, double value) {
                                          return frame.stamp < value;
                                        });
        double best = 0.12;
        int index = -1;
        if (nearest != lidar_poses.end() && std::fabs(nearest->stamp - epoch->stamp) < best) {
          best = std::fabs(nearest->stamp - epoch->stamp);
          index = static_cast<int>(nearest - lidar_poses.begin());
        }
        if (nearest != lidar_poses.begin()) {
          --nearest;
          if (std::fabs(nearest->stamp - epoch->stamp) < best) {
            index = static_cast<int>(nearest - lidar_poses.begin());
          }
        }
        if (index >= 0) {
          const LidarPoseFrame& frame = lidar_poses[static_cast<std::size_t>(index)];
          if (!have_T_G_lidar) {
            T_G_lidar = state.T_wc * (frame.pose * T_bl.inverse()).inverse();
            have_T_G_lidar = true;
          }
          map_pairs.emplace_back(frame.pose.block<3, 1>(0, 3), T_ECEF_body.block<3, 1>(0, 3));
          if (fitRigidMap(map_pairs, &T_ECEF_map)) {
            have_map_fit = true;
          }
        }
      }

      if (progress != nullptr) {
        // Live map: optimized-pose scan map, clipped to 60 m around the fused pose.
        // Rebuilt every third epoch.
        if (output_count % 3 == 0) {
          lidar_view_xyz.clear();
          lidar_view_intensity.clear();
          const std::vector<CloudPoint>& map_points = display_map.points();
          if (!map_points.empty()) {
            const Eigen::Vector3d centre_g =
                R_enu.transpose() *
                (T_ECEF_body.block<3, 1>(0, 3) - T_ECEF_G.block<3, 1>(0, 3));
            std::size_t inside = 0;
            for (const CloudPoint& cp : map_points) {
              if ((cp.p.cast<double>() - centre_g).norm() <= kLidarViewRadius) ++inside;
            }
            const std::size_t stride =
                std::max<std::size_t>(1, (inside + kLidarViewMaxPoints - 1) / kLidarViewMaxPoints);
            std::size_t seen = 0;
            for (const CloudPoint& cp : map_points) {
              const Eigen::Vector3d world = cp.p.cast<double>();
              if ((world - centre_g).norm() > kLidarViewRadius) continue;
              if ((seen++ % stride) != 0) continue;
              const Eigen::Vector3d ecef =
                  T_ECEF_G.block<3, 3>(0, 0) * world + T_ECEF_G.block<3, 1>(0, 3);
              lidar_view_xyz.push_back(static_cast<float>(ecef.x()));
              lidar_view_xyz.push_back(static_cast<float>(ecef.y()));
              lidar_view_xyz.push_back(static_cast<float>(ecef.z()));
              lidar_view_intensity.push_back(cp.intensity);
            }
            if (!lidar_view_xyz.empty()) ++lidar_view_generation;
          }
        }
        ProgressInfo info;
        info.frame = output_count;
        info.frames = epochs.size();
        info.stamp = epoch->stamp;
        info.tracked = true;
        info.x = T_ECEF_body(0, 3);
        info.y = T_ECEF_body(1, 3);
        info.z = T_ECEF_body(2, 3);
        if (!lidar_view_xyz.empty() && output_count % 3 == 0) {
          info.cloud_xyz = lidar_view_xyz.data();
          info.cloud_intensity = lidar_view_intensity.data();
          info.cloud_count = lidar_view_xyz.size() / 3;
          info.cloud_generation = lidar_view_generation;
        }
        progress(info, progress_user);
      }
      if (conf.debug_every > 0 &&
          (output_count < 5 || output_count % static_cast<std::size_t>(conf.debug_every) == 0)) {
        const Eigen::Vector3d p = T_ECEF_body.block<3, 1>(0, 3);
        jo::logInfoF("gnss-il4: epoch %.1f window %d, p (%.2f %.2f %.2f), v %.2f, bg %.4f, lidar_map %d",
                     epoch->stamp, window.frames(), p.x(), p.y(), p.z(), state.v_wb.norm(),
                     state.bg.norm(), state.lidar_map_edges);
      }
    }
    return true;
  };

  // Start from the last scan before the first epoch as its lower bracket.
  std::size_t scan_index = 0;
  while (scan_index + 1 < scan_files.size() &&
         scan_files[scan_index + 1].first < epochs.front().stamp - 1e-6) {
    ++scan_index;
  }
  if (scan_index >= scan_files.size()) {
    result.error = "gnss-il4: no LiDAR scan covers the first epoch";
    return result;
  }
  std::size_t epoch_index = 0;
  while (epoch_index < epochs.size() &&
         epochs[epoch_index].stamp < scan_files[scan_index].first - 1e-6) {
    ++epoch_index;  // only an epoch before the first scan has no bracketing interval
  }
  const Eigen::Matrix3d R_bl = T_bl.block<3, 3>(0, 0);
  const Eigen::Vector3d t_bl = T_bl.block<3, 1>(0, 3);
  double previous_scan_stamp = scan_files[scan_index].first;
  for (; scan_index < scan_files.size(); ++scan_index) {
    if (cancel != nullptr && cancel->load()) {
      result.cancelled = true;
      break;
    }
    const double raw_stamp = scan_files[scan_index].first;
    LidarScan loaded_scan;
    if (!loadGreatLidarScan(scan_files[scan_index].second, conf.lidar_min_range,
                            conf.lidar_max_range, &loaded_scan, &error)) {
      jo::logWarnF("gnss-il4: scan %zu: %s", scan_index, error.c_str());
      continue;
    }
    loaded_scan.stamp = raw_stamp;
    if (!use_cached_display) {
      DisplayScan display_scan;
      display_scan.body.reserve(loaded_scan.points.size());
      display_scan.intensity.reserve(loaded_scan.points.size());
      display_scan.rel_time.reserve(loaded_scan.points.size());
      for (const auto& point : loaded_scan.points) {
        const Eigen::Vector3d p(point.p.x(), point.p.y(), point.p.z());
        display_scan.body.push_back(
            T_bl.block<3, 3>(0, 0) * p + T_bl.block<3, 1>(0, 3));
        display_scan.intensity.push_back(point.intensity);
        display_scan.rel_time.push_back(point.rel_time);
      }
      display_scans[raw_stamp] = std::move(display_scan);
    }
    LidarPoseFrame scan;
    scan.stamp = raw_stamp;
    const std::size_t max_points = 1000;
    const std::size_t stride =
        std::max<std::size_t>(1, (loaded_scan.points.size() + max_points - 1) / max_points);
    scan.points_body.reserve(std::min(max_points, loaded_scan.points.size()));
    scan.intensity.reserve(std::min(max_points, loaded_scan.points.size()));
    for (std::size_t k = 0;
         k < loaded_scan.points.size() && scan.points_body.size() < max_points; k += stride) {
      const Eigen::Vector3d p(loaded_scan.points[k].p.x(), loaded_scan.points[k].p.y(),
                              loaded_scan.points[k].p.z());
      scan.points_body.push_back(R_bl * p + t_bl);
      scan.intensity.push_back(loaded_scan.points[k].intensity);
    }
    const double span = raw_stamp - previous_scan_stamp;
    std::vector<std::pair<const GnssDdEpoch*, double>> attached;
    while (epoch_index < epochs.size() && epochs[epoch_index].stamp <= raw_stamp + 1e-6) {
      // Frame stamps are shifted by imu_shift inside the window, so the epoch's position
      // inside the interval uses the shifted lower frame.
      const double ratio =
          span > 1e-9 ? (epochs[epoch_index].stamp - previous_scan_stamp - imu_shift) / span : 1.0;
      attached.emplace_back(&epochs[epoch_index], std::min(1.0, std::max(0.0, ratio)));
      ++epoch_index;
    }
    if (!addScan(raw_stamp, &scan, attached)) {
      break;
    }
    previous_scan_stamp = raw_stamp;
    if (epoch_index >= epochs.size()) {
      break;  // all requested epochs are placed
    }
  }

  if (pose_stamps.empty()) {
    result.error = "gnss-il4: no epoch produced a pose";
    return result;
  }
  projectDisplayScans(0.0, true);
  if (!display_map.empty()) {
    writeGnssLidarCloudFromMap(conf, repo_root, display_map, T_ECEF_G,
                               "gnss-inertial-lidar-4s");
  } else if (have_map_fit && !lidar_poses.empty()) {
    writeGnssLidarCloud(conf, repo_root, lidar_poses, T_ECEF_map, have_map_fit, T_ECEF_G,
                        T_G_lidar, pose_stamps.front(), pose_stamps.back(),
                        "gnss-inertial-lidar-4s");
  }
  if (!writeTrajectory(solution, pose_stamps, pose_T, &error)) {
    result.error = error;
    return result;
  }
  result.frames = pose_stamps.size();
  result.poses = pose_stamps.size();
  result.solution_path = solution;
  result.ok = result.poses > 0 || result.cancelled;
  result.wall_seconds =
      std::chrono::duration<double>(std::chrono::steady_clock::now() - started).count();
  jo::logInfoF("gnss-il4: %zu epoch(s), %zu pose(s), %.1f s", epochs.size(), pose_stamps.size(),
               result.wall_seconds);
  return result;
}

RunResult runGnssConf(const Conf& conf, const std::string& repo_root,
                      void (*progress)(const ProgressInfo&, void*), void* progress_user,
                      const std::atomic<bool>* cancel) {
  if (conf.mode == Mode::kGnssInertialEpipolar ||
      conf.mode == Mode::kGnssInertialLidarEpipolar) {
    return runGnssInertialEpipolarConf(conf, repo_root, conf.resolvedSolution(repo_root),
                                       progress, progress_user, cancel);
  }
  if (conf.mode == Mode::kGnssInertialLidar) {
    if (conf.gnss_lidar_4s_window) {
      return runGnssInertialLidar4sConf(conf, repo_root, conf.resolvedSolution(repo_root),
                                        progress, progress_user, cancel);
    }
    return runGnssInertialLidarConf(conf, repo_root, conf.resolvedSolution(repo_root),
                                    progress, progress_user, cancel);
  }
  RunResult result;
  const auto started = std::chrono::steady_clock::now();
  if (!conf.gnss_code && !conf.gnss_phase) {
    result.error = "gnss route: gnss_code and gnss_phase are both off";
    return result;
  }
  std::string error;
  std::vector<GnssDdEpoch> all_epochs;
  if (!prepareEpochs(conf, &all_epochs, &error)) {
    result.error = "gnss dd: " + error;
    return result;
  }
  std::vector<GnssDdEpoch> epochs;
  if (!selectEpochs(conf, all_epochs, &epochs, &error)) {
    result.error = "gnss selection: " + error;
    return result;
  }
  const std::string solution = conf.resolvedSolution(repo_root);
  std::vector<double> pose_stamps;
  std::vector<Eigen::Matrix4d> pose_T;

  if (conf.mode == Mode::kGnss) {
    std::vector<Eigen::Vector3d> positions;
    std::vector<Eigen::Matrix4d> poses;
    bool cancelled = false;
    if (!runGnssOnlyWindow(conf, epochs, progress, progress_user, cancel, &positions,
                           &poses, &cancelled, &error)) {
      result.error = "gnss window: " + error;
      return result;
    }
    if (positions.empty()) {
      result.error = "gnss route: no epoch produced a position";
      return result;
    }
    for (std::size_t i = 0; i < positions.size(); ++i) {
      pose_stamps.push_back(epochs[i].stamp);
      pose_T.push_back(poses[i]);
    }
    if (!writeTrajectory(solution, pose_stamps, pose_T, &error)) {
      result.error = error;
      return result;
    }
    result.frames = epochs.size();
    result.poses = pose_stamps.size();
    result.solution_path = solution;
    result.cancelled = cancelled;
    result.ok = result.poses > 0 || result.cancelled;
    result.wall_seconds =
        std::chrono::duration<double>(std::chrono::steady_clock::now() - started).count();
    jo::logInfoF("gnss: window route, %zu epoch(s), %zu pose(s), %.1f s", epochs.size(),
                 pose_stamps.size(), result.wall_seconds);
    return result;
  }

  // GNSS + IMU
  std::vector<ImuSample> imu;
  if (!collectImu(conf, &imu, &error) || imu.empty()) {
    result.error = "gnss-inertial: " + (error.empty() ? std::string("no IMU samples") : error);
    return result;
  }
  jo::logInfoF("gnss-inertial: %zu IMU sample(s), %.3f .. %.3f", imu.size(), imu.front().stamp,
               imu.back().stamp);

  // Initialise the IMU window with the pure-GNSS VioWindow result.
  // This provides starting positions in the same window and optimizer.
  std::vector<Eigen::Vector3d> initial_positions;
  std::vector<Eigen::Matrix4d> initial_poses;
  bool initialization_cancelled = false;
  if (!runGnssOnlyWindow(conf, epochs, nullptr, nullptr, cancel, &initial_positions,
                         &initial_poses, &initialization_cancelled, &error)) {
    result.error = "gnss-inertial initialisation: " + error;
    return result;
  }
  if (initial_positions.size() != epochs.size()) {
    result.error = "gnss-inertial initialisation: the GNSS window did not cover every epoch";
    return result;
  }
  if (initialization_cancelled) {
    result.cancelled = true;
    return result;
  }

  // ENU frame is anchored at the first GNSS-only ECEF position.
  // Initial attitude comes from gravity and a stable GNSS course; otherwise gravity-only.
  const Eigen::Vector3d origin_ecef = initial_positions.front();
  const jo::Geodetic origin_geodetic = jo::ecefToGeodetic(origin_ecef);
  const Eigen::Matrix3d R_enu = jo::enuToEcefRotation(origin_geodetic);
  Eigen::Matrix4d T_ECEF_G = Eigen::Matrix4d::Identity();
  T_ECEF_G.block<3, 3>(0, 0) = R_enu;
  T_ECEF_G.block<3, 1>(0, 3) = origin_ecef;

  Eigen::Matrix3d R_G_body;
  std::string initial_attitude_detail;
  if (!initialAttitudeForRoute(imu, epochs, initial_positions, origin_ecef, R_enu,
                               &R_G_body, &initial_attitude_detail)) {
    result.error = "gnss-inertial initial attitude: insufficient GNSS/IMU initialization data";
    return result;
  }
  jo::logInfoF("gnss-inertial: truth-free initial attitude: %s",
               initial_attitude_detail.c_str());

  // Stationary-start IMU bias estimate, used when the configuration fixes biases.
  Eigen::Vector3d accel_sum = Eigen::Vector3d::Zero();
  Eigen::Vector3d gyro_sum = Eigen::Vector3d::Zero();
  std::size_t static_count = 0;
  for (const ImuSample& sample : imu) {
    if (sample.stamp < epochs.front().stamp) continue;
    if (sample.stamp > epochs.front().stamp + 2.0) break;
    accel_sum += Eigen::Vector3d(sample.accel.x, sample.accel.y, sample.accel.z);
    gyro_sum += Eigen::Vector3d(sample.gyro.x, sample.gyro.y, sample.gyro.z);
    ++static_count;
  }
  Eigen::Vector3d accel_mean = Eigen::Vector3d::Zero();
  Eigen::Vector3d gyro_mean = Eigen::Vector3d::Zero();
  if (static_count > 0) {
    accel_mean = accel_sum / static_cast<double>(static_count);
    gyro_mean = gyro_sum / static_cast<double>(static_count);
  }

  VioOptions vio_options;
  const bool gi_marginalize = conf.gnss_gi_marginalize;
  vio_options.window = gi_marginalize
                           ? std::max(2, conf.gnss_gi_frames)
                           : std::max(2, std::min(conf.gnss_window, 32));
  vio_options.R_bc = Eigen::Matrix3d::Identity();
  vio_options.t_bc = Eigen::Vector3d::Zero();
  vio_options.bf = 1.0;
  vio_options.visual_only = false;
  vio_options.vo_anchor = false;
  vio_options.anchor_per_frame = false;
  vio_options.marginalize = gi_marginalize;
  vio_options.full_slide = false;
  if (gi_marginalize) {
    // GI keeps the 1 Hz state chain and marginalizes the oldest frame with a Schur prior.
    // Static bias estimates are held only when the run starts parked.
    vio_options.allow_large_marginalize_window = true;
    vio_options.high_rate_block_schur = false;
    vio_options.fix_oldest = true;
    vio_options.fix_oldest_stationary = true;
    vio_options.carry_slide_velocity_bias_prior = true;
    vio_options.slide_velocity_sigma = 0.05;
    vio_options.fix_biases = conf.gnss_fix_biases;
    vio_options.initial_bg = conf.gnss_fix_biases ? gyro_mean : Eigen::Vector3d::Zero();
    vio_options.initial_ba =
        conf.gnss_fix_biases
            ? Eigen::Vector3d(accel_mean - Eigen::Vector3d(0.0, 0.0, conf.imu.gravity))
            : Eigen::Vector3d::Zero();
  } else {
    vio_options.fix_biases = conf.gnss_fix_biases;
    vio_options.initial_bg = Eigen::Vector3d::Zero();
    vio_options.initial_ba = Eigen::Vector3d::Zero();
  }
  vio_options.bias_prior_sigma = 0.1;
  vio_options.gnss = true;
  vio_options.gnss_weight = conf.gnss_weight;
  vio_options.gnss_code_huber_delta = conf.gnss_code_huber;
  // DD code/phase observations only; no position or yaw factors.
  vio_options.gnss_position_sigma = 0.0;
  vio_options.gnss_yaw_sigma = 0.0;
  vio_options.gnss_float_ambiguity = conf.gnss_float_ambiguity;  // float ambiguity; fixed arcs use ambiguity_fixed
  vio_options.gnss_phase_gate = 1.0;
  vio_options.gnss_ambiguity_prior_sigma = conf.gnss_ambiguity_prior;  // prior sigma for unfixed phase bias
  applyGnssGateOverrides(conf, &vio_options);
  vio_options.gnss_lever =
      Eigen::Vector3d(conf.gnss_lever[0], conf.gnss_lever[1], conf.gnss_lever[2]);
  vio_options.calib = ORB_SLAM3::IMU::Calib(
      Sophus::SE3f(Eigen::Matrix3f::Identity(), Eigen::Vector3f::Zero()),
      static_cast<float>(conf.imu.noise_gyro), static_cast<float>(conf.imu.noise_acc),
      static_cast<float>(conf.imu.gyro_walk), static_cast<float>(conf.imu.acc_walk));
  VioWindow window(vio_options);
  window.setWorldToEcef(T_ECEF_G);

  bool have_previous = false;
  double previous_stamp = 0.0;
  // Local ENU origin is the first GNSS-only position.
  Eigen::Vector3d previous_position_g = Eigen::Vector3d::Zero();
  Eigen::Vector3d bg = vio_options.initial_bg;
  std::size_t output_count = 0;
  auto emitSolved = [&](const std::vector<double>& stamps,
                        const std::vector<VioState>& states,
                        const VioState& latest) {
    for (std::size_t k = 0; k < stamps.size(); ++k) {
      VioState state;
      if (k < states.size()) {
        state = states[k];
      } else if (k == 0) {
        state = latest;
      } else {
        continue;
      }
      if (!state.valid) {
        jo::logWarnF("gnss-inertial: epoch %.3f produced no window state", stamps[k]);
        continue;
      }
      const Eigen::Matrix4d T_ECEF_body = T_ECEF_G * state.T_wc;
      pose_stamps.push_back(stamps[k]);
      pose_T.push_back(T_ECEF_body);
      R_G_body = state.T_wc.block<3, 3>(0, 0);
      bg = state.bg;
      ++output_count;
      if (progress != nullptr) {
        ProgressInfo info;
        info.frame = output_count;
        info.frames = epochs.size();
        info.stamp = stamps[k];
        info.tracked = true;
        info.x = T_ECEF_body(0, 3);
        info.y = T_ECEF_body(1, 3);
        info.z = T_ECEF_body(2, 3);
        progress(info, progress_user);
      }
    }
  };

  for (std::size_t i = 0; i < epochs.size(); ++i) {
    if (cancel != nullptr && cancel->load()) {
      result.cancelled = true;
      break;
    }
    const double sensor_stamp = epochs[i].stamp + conf.imu.time_shift;
    std::vector<VioImuSample> samples;
    if (have_previous && sensor_stamp > previous_stamp) {
      auto it = std::lower_bound(imu.begin(), imu.end(), previous_stamp,
                                 [](const ImuSample& sample, double stamp) {
                                   return sample.stamp < stamp;
                                 });
      double last_sample_stamp = previous_stamp;
      for (; it != imu.end() && it->stamp <= sensor_stamp; ++it) {
        if (it->stamp <= previous_stamp + 1e-9) {
          continue;
        }
        VioImuSample sample;
        sample.stamp = it->stamp;
        sample.accel = Eigen::Vector3d(it->accel.x, it->accel.y, it->accel.z);
        sample.gyro = Eigen::Vector3d(it->gyro.x, it->gyro.y, it->gyro.z);
        samples.push_back(sample);
        const double dt = std::max(0.0, it->stamp - last_sample_stamp);
        R_G_body = R_G_body * expSO3((sample.gyro - bg) * dt);
        last_sample_stamp = it->stamp;
      }
    }

    const Eigen::Vector3d p_G =
        R_enu.transpose() *
        (initial_positions[i] - origin_ecef);
    double speed = 0.0;
    if (have_previous) {
      const double dt = std::max(1e-6, sensor_stamp - previous_stamp);
      speed = (p_G - previous_position_g).norm() / dt;
    }
    const bool stationary = have_previous && speed < 0.10;

    VioInput input;
    input.stamp = sensor_stamp;
    input.T_wc = Eigen::Matrix4d::Identity();
    input.T_wc.block<3, 3>(0, 0) = R_G_body;
    input.T_wc.block<3, 1>(0, 3) = p_G;
    input.stationary = stationary;
    if (conf.gnss_code) input.gnss_code = epochs[i].code;
    if (conf.gnss_phase) input.gnss_phase = epochs[i].phase;
    // Carry position only when the position factor is enabled; the GNSS+IMU window
    // holds the oldest pose as its gauge.
    if (conf.gnss_position_sigma > 0.0) {
      input.has_gnss_position = true;
      input.gnss_position_ecef = initial_positions[i];
    }

    window.addFrame(input, samples);
    const VioState& state = window.state();
    if (!state.valid) {
      jo::logWarnF("gnss-inertial: epoch %.3f produced no window state", epochs[i].stamp);
      continue;
    }
    const Eigen::Matrix4d T_ECEF_body = T_ECEF_G * state.T_wc;
    if (i == 0 || (conf.debug_every > 0 && i % static_cast<std::size_t>(conf.debug_every) == 0)) {
      const Eigen::Vector3d input_ecef = T_ECEF_G.block<3, 1>(0, 3) +
                                         T_ECEF_G.block<3, 3>(0, 0) * p_G;
      const Eigen::Vector3d window_p = T_ECEF_body.block<3, 1>(0, 3);
      jo::logInfoF("gnss-inertial: t %.1f input (%.2f %.2f %.2f) window (%.2f %.2f %.2f) "
                   "moved %.2f v %.2f bg (%.4f %.4f %.4f) ba (%.3f %.3f %.3f)",
                   epochs[i].stamp, input_ecef.x(), input_ecef.y(), input_ecef.z(), window_p.x(),
                   window_p.y(), window_p.z(), (window_p - input_ecef).norm(),
                   state.v_wb.norm(), state.bg.x(), state.bg.y(), state.bg.z(), state.ba.x(),
                   state.ba.y(), state.ba.z());
    }
    pose_stamps.push_back(epochs[i].stamp);
    pose_T.push_back(T_ECEF_body);
    if (progress != nullptr) {
      ProgressInfo info;
      info.frame = i + 1;
      info.frames = epochs.size();
      info.stamp = epochs[i].stamp;
      info.tracked = true;
      info.x = T_ECEF_body(0, 3);
      info.y = T_ECEF_body(1, 3);
      info.z = T_ECEF_body(2, 3);
      progress(info, progress_user);
    }
    R_G_body = state.T_wc.block<3, 3>(0, 0);
    bg = state.bg;
    previous_position_g = p_G;
    previous_stamp = sensor_stamp;
    have_previous = true;
  }

  if (pose_stamps.empty()) {
    result.error = "gnss-inertial: no epoch produced a pose";
    return result;
  }
  if (!writeTrajectory(solution, pose_stamps, pose_T, &error)) {
    result.error = error;
    return result;
  }
  result.frames = epochs.size();
  result.poses = pose_stamps.size();
  result.solution_path = solution;
  result.ok = result.poses > 0 || result.cancelled;
  result.wall_seconds =
      std::chrono::duration<double>(std::chrono::steady_clock::now() - started).count();
  jo::logInfoF("gnss-inertial: window route, %zu epoch(s), %zu pose(s), %.1f s", epochs.size(),
               pose_stamps.size(), result.wall_seconds);
  return result;
}

}  // namespace gio
