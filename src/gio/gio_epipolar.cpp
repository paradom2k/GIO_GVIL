#include "gio_epipolar.h"
#include "epipolar/epipolar_vo.h"
#include "vio/vio_async_window.h"
#include "vio/vio_window.h"

#include "gio_gnss.h"
#include "gio_sensors.h"
#include "gnss/gnss_prep.h"
#include "gio/gnss_alignment.h"

#include "common/log.h"

#include <Eigen/Geometry>
#include <opencv2/imgproc.hpp>

#ifdef _WIN32
#include <windows.h>
#endif

#include <algorithm>
#include <omp.h>
#include <atomic>
#include <cmath>
#include <condition_variable>
#include <cstdio>
#include <deque>
#include <fstream>
#include <iomanip>
#include <memory>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

namespace gio {
namespace {

Eigen::Matrix3d rotationFromRowMajor(const double r[9]) {
  Eigen::Matrix3d m;
  m << r[0], r[1], r[2], r[3], r[4], r[5], r[6], r[7], r[8];
  return m;
}

Eigen::Matrix3d expSO3d(const Eigen::Vector3d& w) {
  const double angle = w.norm();
  if (angle < 1e-12) {
    return Eigen::Matrix3d::Identity();
  }
  return Eigen::AngleAxisd(angle, w / angle).toRotationMatrix();
}

Eigen::Vector3d logSO3d(const Eigen::Matrix3d& R) {
  const Eigen::AngleAxisd aa(R);
  return aa.angle() * aa.axis();
}

/// Pair right camera frames to left ones by timestamp.
void pairFrames(const std::vector<FrameRef>& left, const std::vector<FrameRef>& right,
                std::vector<int>* right_for) {
  right_for->assign(left.size(), -1);
  if (right.empty()) {
    return;
  }
  if (right.size() == left.size()) {
    bool stamps_match = true;
    for (std::size_t i = 0; i < left.size(); ++i) {
      if (std::fabs(left[i].stamp - right[i].stamp) > 0.01) {
        stamps_match = false;
        break;
      }
    }
    if (stamps_match) {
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
        std::fabs(right[j + 1].stamp - left[i].stamp) < std::fabs(right[j].stamp - left[i].stamp)) {
      best = static_cast<int>(j + 1);
    }
    if (std::fabs(right[best].stamp - left[i].stamp) <= 0.02) {
      (*right_for)[i] = best;
    }
  }
}

/// Integrate the gyro over (t0, t1] for the body-frame rotation and mean rate.
struct ImuInterval {
  bool valid = false;
  Eigen::Matrix3d delta_R = Eigen::Matrix3d::Identity();
  Eigen::Vector3d mean_rate = Eigen::Vector3d::Zero();
};

bool integrateGyro(const std::vector<ImuSample>& imu, double t0, double t1, const Eigen::Vector3d& bias,
                   std::size_t* cursor, ImuInterval* out) {
  *out = ImuInterval();
  const double dt_total = t1 - t0;
  if (dt_total <= 1e-6 || imu.empty()) {
    return false;
  }
  while (*cursor < imu.size() && imu[*cursor].stamp <= t0) {
    ++(*cursor);
  }
  Eigen::Matrix3d delta = Eigen::Matrix3d::Identity();
  Eigen::Vector3d integral = Eigen::Vector3d::Zero();
  double previous = t0;
  bool any = false;
  std::size_t k = *cursor;
  while (k < imu.size() && imu[k].stamp <= t1) {
    const double dt = std::max(0.0, imu[k].stamp - previous);
    const Eigen::Vector3d w(imu[k].gyro.x, imu[k].gyro.y, imu[k].gyro.z);
    integral += w * dt;
    delta = delta * expSO3d((w - bias) * dt);
    previous = imu[k].stamp;
    any = true;
    ++k;
  }
  const double dt_tail = std::max(0.0, t1 - previous);
  if (dt_tail > 0.0) {
    const Eigen::Vector3d w = any ? Eigen::Vector3d(imu[k - 1].gyro.x, imu[k - 1].gyro.y,
                                                    imu[k - 1].gyro.z)
                                  : Eigen::Vector3d::Zero();
    integral += w * dt_tail;
    delta = delta * expSO3d((w - bias) * dt_tail);
  }
  *cursor = k;
  out->valid = any;
  out->delta_R = delta;
  out->mean_rate = integral / dt_total;
  return any;
}

}  // namespace

RunResult runEpipolarConf(const Conf& conf, const std::string& repo_root,
                       void (*progress)(const ProgressInfo&, void*), void* progress_user,
                       const std::atomic<bool>* cancel) {
  RunResult result;
  const auto started = std::chrono::steady_clock::now();
  std::string error;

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
  pairFrames(left, right, &right_for);
  std::size_t paired = 0;
  for (int index : right_for) {
    paired += (index >= 0) ? 1 : 0;
  }
  jo::logInfoF("gio: epipolar: %zu left frame(s), %zu right, %zu paired", left.size(), right.size(), paired);

  // Fixed-lag window mode flag.
  const bool tight = (conf.mode == Mode::kEpipolarVio);
  // Whether inertial factors are enabled for this run.
  const bool use_imu =
      (conf.mode == Mode::kEpipolarStereoInertial) ||
      (tight && conf.imu_source != ImuSource::kNone);
  const bool inertial = use_imu;
  std::vector<ImuSample> imu;
  if (inertial) {
    if (!collectImu(conf, &imu, &error)) {
      result.error = "imu: " + error;
      return result;
    }
    jo::logInfoF("gio: epipolar: %zu IMU sample(s), %.3f .. %.3f", imu.size(), imu.front().stamp,
                 imu.back().stamp);
  }

  if (conf.epipolar_threads > 0) {
    omp_set_num_threads(conf.epipolar_threads);
  }
  EpipolarVoOptions options;
  options.fx = conf.camera.fx;
  options.fy = conf.camera.fy;
  options.cx = conf.camera.cx;
  options.cy = conf.camera.cy;
  options.width = conf.camera.width;
  options.height = conf.camera.height;
  options.baseline = conf.baseline;
  if (options.baseline <= 0.0) {
    result.error = "epipolar: the configuration names no positive stereo baseline";
    return result;
  }
  options.max_features = static_cast<std::size_t>(std::max(200, conf.epipolar_features));
  options.keyframe_distance = conf.epipolar_keyframe_distance;
  options.keyframe_angle = conf.epipolar_keyframe_degrees * 3.14159265358979323846 / 180.0;
  if (conf.epipolar_window == "on") {
    options.window_mode = 1;
  } else if (conf.epipolar_window == "off") {
    options.window_mode = 2;
  }
  options.window_frames = conf.epipolar_window_frames;
  options.pnp_radius = conf.epipolar_pnp_radius;
  options.pnp_features = conf.epipolar_pnp_features;
  options.pnp_max_depth = conf.epipolar_pnp_max_depth;
  options.stationary_flow = conf.epipolar_stationary_flow;
  options.debug = conf.debug_every > 0;
  options.epipolar_mask = conf.epipolar_pointline_mask;
  EpipolarVo vo(options);

  // Camera-to-body rotation; converts body-frame gyro rotations to the camera frame.
  const Eigen::Matrix3d R_bc = rotationFromRowMajor(conf.camera.r_bc);
  const Eigen::Matrix3d R_cb = R_bc.transpose();
  Eigen::Vector3d gyro_bias = Eigen::Vector3d::Zero();
  std::size_t imu_cursor = 0;
  double previous_stamp = 0.0;
  bool have_previous_stamp = false;
  std::size_t extrapolated = 0;

  const std::size_t first_used =
      std::min(static_cast<std::size_t>(std::max(0, conf.start_frame)), left.empty() ? 0 : left.size() - 1);
  const double end_stamp = conf.duration > 0.0 ? left[first_used].stamp + conf.duration : 1.0e18;

  // Estimate gyro bias and gravity direction from the stationary opening interval.
  Eigen::Vector3d accel_mean = Eigen::Vector3d::Zero();
  bool stationary_opening = false;
  if (inertial && !imu.empty()) {
    // Tight mode uses the first second of IMU data as the stationary interval.
    const double until = (conf.mode == Mode::kEpipolarVio)
                             ? imu.front().stamp + 1.0
                             : left[first_used].stamp + conf.imu.time_shift + 1.0;
    Eigen::Vector3d gyro_sum = Eigen::Vector3d::Zero();
    Eigen::Vector3d gyro_sq = Eigen::Vector3d::Zero();
    Eigen::Vector3d accel_sum = Eigen::Vector3d::Zero();
    Eigen::Vector3d accel_sq = Eigen::Vector3d::Zero();
    std::size_t n = 0;
    for (const ImuSample& s : imu) {
      if (s.stamp > until) {
        break;
      }
      const Eigen::Vector3d w(s.gyro.x, s.gyro.y, s.gyro.z);
      const Eigen::Vector3d a(s.accel.x, s.accel.y, s.accel.z);
      gyro_sum += w;
      gyro_sq += w.cwiseProduct(w);
      accel_sum += a;
      accel_sq += a.cwiseProduct(a);
      ++n;
    }
    if (n > 20) {
      const double count = static_cast<double>(n);
      const Eigen::Vector3d mean = gyro_sum / count;
      const Eigen::Vector3d var = gyro_sq / count - mean.cwiseProduct(mean);
      accel_mean = accel_sum / count;
      const Eigen::Vector3d accel_var = accel_sq / count - accel_mean.cwiseProduct(accel_mean);
      stationary_opening = mean.norm() < 0.03 && var.maxCoeff() < 1e-4 && accel_var.maxCoeff() < 1.0;
      if (stationary_opening) {
        gyro_bias = mean;
        jo::logInfoF("gio: epipolar: gyro bias from the stationary opening (%.5f, %.5f, %.5f) rad/s",
                     gyro_bias.x(), gyro_bias.y(), gyro_bias.z());
      }
      jo::logInfoF("gio: epipolar: opening accelerometer (%.3f, %.3f, %.3f) m/s^2, |a| %.3f, var %.3f, %s",
                   accel_mean.x(), accel_mean.y(), accel_mean.z(), accel_mean.norm(),
                   accel_var.maxCoeff(), stationary_opening ? "stationary" : "moving");
    }
  }

  // GNSS double-difference epochs and alignment state.
  std::vector<GnssDdEpoch> gnss_epochs;
  bool have_gnss_alignment = false;
  // Absolute ECEF antenna track interpolated to VIO frame stamps.
  GnssEcefTrack gnss_track;
  GnssYawAlignment gnss_alignment;
  Eigen::Matrix4d T_bc = Eigen::Matrix4d::Identity();
  T_bc.block<3, 3>(0, 0) = R_bc;
  T_bc.block<3, 1>(0, 3) = Eigen::Vector3d(conf.camera.t_bc[0], conf.camera.t_bc[1],
                                           conf.camera.t_bc[2]);
  const double gnss_end_stamp = end_stamp > 1.0e17 ? left.back().stamp : end_stamp;
  if (conf.gnss_dd) {
    if (!tight) {
      result.error = "gnss_dd requires mode epipolar-vio (the window that owns the pose states)";
      return result;
    }
    if (conf.gnss_rover.empty() || conf.gnss_base.empty() || conf.gnss_nav.empty()) {
      result.error = "gnss_dd needs gnss_rover, gnss_base and gnss_nav";
      return result;
    }
    GnssPrepOptions gnss_options;
    gnss_options.rover_obs = conf.gnss_rover;
    gnss_options.base_obs = conf.gnss_base;
    gnss_options.nav = conf.gnss_nav;
    gnss_options.base_ecef = Eigen::Vector3d(conf.gnss_base_ecef[0], conf.gnss_base_ecef[1],
                                             conf.gnss_base_ecef[2]);
    gnss_options.lever_body = Eigen::Vector3d(conf.gnss_lever[0], conf.gnss_lever[1],
                                              conf.gnss_lever[2]);
    gnss_options.start = left[first_used].stamp;
    gnss_options.end = gnss_end_stamp;
    gnss_options.code_sigma = conf.gnss_code_sigma;
    gnss_options.phase_sigma = conf.gnss_phase_sigma;
    if (!prepareGnssDd(gnss_options, &gnss_epochs, &error)) {
      result.error = "gnss dd: " + error;
      return result;
    }
    jo::logInfoF("gio: GNSS DD: %zu epoch(s), first %.3f last %.3f", gnss_epochs.size(),
                 gnss_epochs.front().stamp, gnss_epochs.back().stamp);
    std::vector<Eigen::Vector3d> gnss_positions;
    if (!solveGnssOnlyPositions(conf, gnss_epochs, &gnss_positions, &error)) {
      result.error = "gnss ECEF initialisation: " + error;
      return result;
    }
    gnss_track.stamps.reserve(gnss_epochs.size());
    gnss_track.positions.reserve(gnss_epochs.size());
    for (std::size_t k = 0; k < gnss_epochs.size(); ++k) {
      gnss_track.stamps.push_back(gnss_epochs[k].stamp);
      gnss_track.positions.push_back(gnss_positions[k]);
    }
    jo::logInfoF("gio: GNSS ECEF track: %zu pose(s), first %.3f last %.3f",
                 gnss_track.stamps.size(), gnss_track.stamps.front(),
                 gnss_track.stamps.back());
  }

  // World frame rotated so gravity points along -z; output poses are rotated back.
  Eigen::Matrix3d R_gv = Eigen::Matrix3d::Identity();
  std::unique_ptr<VioWindow> vio;
  if (tight) {
    if (inertial && imu.empty()) {
      result.error = "epipolar-vio: no IMU samples";
      return result;
    }
    const bool high_rate_vio = conf.epipolar_vio_high_rate;
    VioOptions vio_options;
    vio_options.window = high_rate_vio
                             ? std::max(10, conf.epipolar_vio_high_rate_frames)
                             : std::max(2, conf.epipolar_vio_window);
    vio_options.solver_iterations = 5;
    vio_options.K << conf.camera.fx, 0.0, conf.camera.cx, 0.0, conf.camera.fy, conf.camera.cy, 0.0, 0.0,
        1.0;
    vio_options.R_bc = R_bc;
    vio_options.t_bc = Eigen::Vector3d(conf.camera.t_bc[0], conf.camera.t_bc[1], conf.camera.t_bc[2]);
    vio_options.bf = conf.camera.fx * conf.baseline;
    vio_options.gnss = conf.gnss_dd;
    vio_options.gnss_weight = conf.gnss_weight;
    vio_options.gnss_code_huber_delta = conf.gnss_code_huber;
    vio_options.gnss_position_sigma = conf.gnss_position_sigma;
    vio_options.gnss_yaw_sigma = conf.gnss_yaw_sigma_deg * 3.14159265358979323846 / 180.0;
    vio_options.gnss_lever = Eigen::Vector3d(conf.gnss_lever[0], conf.gnss_lever[1],
                                             conf.gnss_lever[2]);
    if (inertial) {
      if (conf.imu.noise_gyro <= 0.0 || conf.imu.noise_acc <= 0.0 || conf.imu.gyro_walk <= 0.0 ||
          conf.imu.acc_walk <= 0.0) {
        result.error =
            "epipolar-vio: the configuration needs positive imu_noise_gyro, imu_noise_acc, imu_gyro_walk "
            "and imu_acc_walk";
        return result;
      }
      const Eigen::Vector3d gravity_cam = -R_bc.transpose() * accel_mean;
      if (!gravity_cam.allFinite() || gravity_cam.norm() < 5.0) {
        result.error = "epipolar-vio: cannot align gravity (opening accelerometer mean is unusable)";
        return result;
      }
      R_gv = Eigen::Quaterniond::FromTwoVectors(gravity_cam.normalized(), Eigen::Vector3d(0.0, 0.0, -1.0))
                 .toRotationMatrix();
      const double tilt = std::acos(std::max(-1.0, std::min(1.0, gravity_cam.normalized().dot(
                                                                  Eigen::Vector3d(0.0, 0.0, -1.0))))) *
                          180.0 / 3.14159265358979323846;
      jo::logInfoF("gio: epipolar-vio: gravity in the first camera (%.3f, %.3f, %.3f) m/s^2, world tilt %.2f deg",
                   gravity_cam.x(), gravity_cam.y(), gravity_cam.z(), tilt);
      vio_options.calib = ORB_SLAM3::IMU::Calib(
          Sophus::SE3f(R_bc.cast<float>(), vio_options.t_bc.cast<float>()),
          static_cast<float>(conf.imu.noise_gyro), static_cast<float>(conf.imu.noise_acc),
          static_cast<float>(conf.imu.gyro_walk), static_cast<float>(conf.imu.acc_walk));
      vio_options.initial_bg = gyro_bias;
    } else {
      vio_options.visual_only = true;
      vio_options.initial_bg = Eigen::Vector3d::Zero();
      jo::logInfoF("gio: epipolar-vio: visual-only fixed-lag window (no IMU factors)");
    }
    vio_options.initial_ba = Eigen::Vector3d::Zero();
    vio_options.fix_biases = conf.epipolar_vio_fix_biases;
    jo::logInfoF("gio: epipolar-vio: IMU biases %s",
                 conf.epipolar_vio_fix_biases ? "fixed at the stationary estimate"
                                              : "free");
    vio_options.visual_sigma = conf.epipolar_vio_visual_sigma;
    vio_options.bias_prior_sigma = conf.epipolar_vio_bias_sigma;
    vio_options.vo_prior_trans_sigma = conf.epipolar_vio_vo_prior_trans;
    vio_options.vo_prior_rot_sigma =
        conf.epipolar_vio_vo_prior_rot_deg * 3.14159265358979323846 / 180.0;
    vio_options.marginalize =
        high_rate_vio ? true : conf.epipolar_vio_marginalize;
    vio_options.vo_anchor = high_rate_vio ? true : conf.epipolar_vio_vo_anchor;
    // Dense posterior covariance is not needed for the output.
    vio_options.compute_covariance = false;
    vio_options.full_slide =
        high_rate_vio ? false : (conf.epipolar_vio_slide == "full");
    if (high_rate_vio) {
      // Fixed-lag high-rate window settings.
      vio_options.allow_large_marginalize_window = true;
      vio_options.high_rate_block_schur = true;
      vio_options.fix_oldest = true;
      vio_options.fix_oldest_stationary = true;
      vio_options.carry_slide_velocity_bias_prior = true;
      vio_options.slide_velocity_sigma = 0.05;
      vio_options.anchor_per_frame = true;
      vio_options.compute_covariance = false;
      vio_options.solver_iterations = 5;
      vio_options.min_imu_dt = 1e-6;
    }
    vio_options.warmup_moving_start = conf.epipolar_vio_warmup_moving;
    vio_options.marginalize_warmup_distance = conf.epipolar_vio_warmup_distance;
    vio.reset(new VioWindow(vio_options));
  }

  std::vector<double> pose_stamp;
  std::vector<Eigen::Matrix4d> pose_T_wc;
  std::vector<Eigen::Matrix4d> vio_pose_T_wc;  ///< the tight window's output, in the VO's first frame
  double vio_previous_stamp = 0.0;
  bool have_vio_previous = false;
  std::vector<float> keypoints_scratch;
  std::vector<float> keypoints_right_scratch;
  std::size_t frames_processed = 0;

  // High-rate VI state machine: 10 Hz states, interpolated image observations, 1 Hz solves.
  const bool high_rate_vio = tight && conf.epipolar_vio_high_rate;
  struct HighRatePending {
    double stamp = 0.0;
    std::vector<Eigen::Vector4d> matches;
  };
  std::vector<HighRatePending> high_rate_pending;
  bool high_rate_have_state = false;
  double high_rate_last_raw = 0.0;
  double high_rate_next_raw = 0.0;
  std::size_t high_rate_state_count = 0;
  std::size_t high_rate_visual_matches = 0;
  bool high_rate_visual_keyframe = false;

  // Producer thread prefetches and decodes image pairs ahead of the tracker.
  struct PrefetchedPair {
    std::size_t index = 0;
    cv::Mat left;
    cv::Mat right;
    bool ok = false;
    std::string error;
  };
  std::mutex prefetch_mutex;
  std::condition_variable prefetch_ready;
  std::condition_variable prefetch_space;
  std::deque<PrefetchedPair> prefetch_queue;
  bool prefetch_done = false;
  std::atomic<bool> prefetch_stop(false);
  // Maximum number of prefetched frame pairs in the queue.
  constexpr std::size_t prefetch_depth = 128;
  const bool prefetch_enabled = conf.epipolar_prefetch;
  double prefetch_seconds = 0.0;  // producer read and decode time
  double io_wait_seconds = 0.0;   // consumer wait time
  std::thread prefetch_thread;
  if (prefetch_enabled) prefetch_thread = std::thread([&]() {
#ifdef _WIN32
    // Below-normal priority so prefetching does not starve the tracker.
    SetThreadPriority(GetCurrentThread(), THREAD_PRIORITY_BELOW_NORMAL);
#endif
    for (std::size_t j = first_used; j < left.size(); ++j) {
      if (prefetch_stop.load(std::memory_order_relaxed)) {
        break;
      }
      if (left[j].stamp > end_stamp) {
        break;
      }
      if (cancel != nullptr && cancel->load(std::memory_order_relaxed)) {
        break;
      }
      PrefetchedPair pair;
      pair.index = j;
      const auto decode_started = std::chrono::steady_clock::now();
      if (right_for[j] < 0) {
        pair.error = "frame " + std::to_string(j) + " has no right frame within 20 ms";
      } else {
        // Read both images on this thread; the bag frame cache is not thread-safe.
        std::string read_error;
        if (!readFrame(conf, left[j], &pair.left, &read_error)) {
          pair.error = "frame " + std::to_string(j) + ": " + read_error;
        } else if (!readFrame(conf, right[static_cast<std::size_t>(right_for[j])], &pair.right,
                              &read_error)) {
          pair.error = "frame " + std::to_string(j) + " right: " + read_error;
        } else {
          if (pair.left.channels() == 3) {
            cv::cvtColor(pair.left, pair.left, cv::COLOR_BGR2GRAY);
          }
          if (pair.right.channels() == 3) {
            cv::cvtColor(pair.right, pair.right, cv::COLOR_BGR2GRAY);
          }
          pair.ok = true;
        }
      }
      prefetch_seconds +=
          std::chrono::duration<double>(std::chrono::steady_clock::now() - decode_started).count();
      std::unique_lock<std::mutex> lock(prefetch_mutex);
      prefetch_space.wait(lock, [&]() {
        return prefetch_stop.load(std::memory_order_relaxed) || prefetch_queue.size() < prefetch_depth;
      });
      if (prefetch_stop.load(std::memory_order_relaxed)) {
        break;
      }
      prefetch_queue.push_back(std::move(pair));
      lock.unlock();
      prefetch_ready.notify_one();
    }
    {
      std::lock_guard<std::mutex> lock(prefetch_mutex);
      prefetch_done = true;
    }
    prefetch_ready.notify_one();
  });

  for (std::size_t i = first_used; i < left.size(); ++i) {
    if (left[i].stamp > end_stamp) {
      break;
    }
    if (cancel != nullptr && cancel->load(std::memory_order_relaxed)) {
      jo::logInfoF("gio: epipolar: stopping at frame %zu, cancellation was requested", i);
      result.cancelled = true;
      break;
    }
    const auto frame_started = std::chrono::steady_clock::now();
    double frame_io_seconds = 0.0;
    double vio_ms = 0.0;
    cv::Mat image_left, image_right;
    if (prefetch_enabled) {
      PrefetchedPair pair;
      const auto wait_started = std::chrono::steady_clock::now();
      {
        std::unique_lock<std::mutex> lock(prefetch_mutex);
        prefetch_ready.wait(lock, [&]() { return !prefetch_queue.empty() || prefetch_done; });
        if (prefetch_queue.empty()) {
          break;
        }
        pair = std::move(prefetch_queue.front());
        prefetch_queue.pop_front();
      }
      prefetch_space.notify_one();
      frame_io_seconds +=
          std::chrono::duration<double>(std::chrono::steady_clock::now() - wait_started).count();
      if (!pair.ok) {
        jo::logWarnF("gio: epipolar: %s", pair.error.c_str());
        continue;
      }
      image_left = std::move(pair.left);
      image_right = std::move(pair.right);
    } else {
      const auto read_started = std::chrono::steady_clock::now();
      if (right_for[i] < 0) {
        jo::logWarnF("gio: epipolar: frame %zu has no right frame within 20 ms", i);
        continue;
      }
      std::string read_error;
      if (!readFrame(conf, left[i], &image_left, &read_error)) {
        jo::logWarnF("gio: epipolar: frame %zu: %s", i, read_error.c_str());
        continue;
      }
      if (!readFrame(conf, right[static_cast<std::size_t>(right_for[i])], &image_right, &read_error)) {
        jo::logWarnF("gio: epipolar: frame %zu right: %s", i, read_error.c_str());
        continue;
      }
      if (image_left.channels() == 3) {
        cv::cvtColor(image_left, image_left, cv::COLOR_BGR2GRAY);
      }
      if (image_right.channels() == 3) {
        cv::cvtColor(image_right, image_right, cv::COLOR_BGR2GRAY);
      }
      frame_io_seconds +=
          std::chrono::duration<double>(std::chrono::steady_clock::now() - read_started).count();
    }
    io_wait_seconds += frame_io_seconds;

    Eigen::Matrix3d predicted_R = Eigen::Matrix3d::Identity();
    bool have_prediction = false;
    if (inertial && have_previous_stamp) {
      const double t0 = previous_stamp + conf.imu.time_shift;
      const double t1 = left[i].stamp + conf.imu.time_shift;
      ImuInterval interval;
      if (integrateGyro(imu, t0, t1, gyro_bias, &imu_cursor, &interval)) {
        predicted_R = R_cb * interval.delta_R * R_bc;
        have_prediction = true;
      }
    }

    const auto track_started = std::chrono::steady_clock::now();
    EpipolarVoFrame frame;
    // Tight mode keeps the gyro out of image rotation unless `vo` output is selected.
    const bool output_vo = tight && (conf.epipolar_vio_output == "vo");
    const double imu_weight =
        (tight && !output_vo) ? 0.0 : (inertial ? conf.epipolar_imu_weight : 0.0);
    const bool processed = vo.process(image_left, image_right, have_prediction ? &predicted_R : nullptr,
                                      imu_weight, &frame);
    result.seconds_track +=
        std::chrono::duration<double>(std::chrono::steady_clock::now() - track_started).count();
    ++result.frames;
    ++frames_processed;
    if (!processed) {
      jo::logWarnF("gio: epipolar: frame %zu: no pose", i);
      previous_stamp = left[i].stamp;
      have_previous_stamp = true;
      continue;
    }
    if (!frame.ok) {
      ++extrapolated;
    }

    // Slow gyro bias observer from gyro and image rotation rates in the body frame.
    if (inertial && have_prediction && frame.ok && previous_stamp > 0.0 && frame.inliers >= 30) {
      const double dt = left[i].stamp - previous_stamp;
      if (dt > 1e-4) {
        const Eigen::Vector3d w_cam = logSO3d(frame.delta_R_vo) / dt;
        const Eigen::Vector3d w_body = R_bc * w_cam;
        // Interval mean without bias subtraction.
        const double t0 = previous_stamp + conf.imu.time_shift;
        const double t1 = left[i].stamp + conf.imu.time_shift;
        std::size_t cursor = imu_cursor;
        ImuInterval raw;
        if (integrateGyro(imu, t0, t1, Eigen::Vector3d::Zero(), &cursor, &raw)) {
          const Eigen::Vector3d instant = raw.mean_rate - w_body;
          const double alpha = std::min(0.05, dt / 10.0);
          gyro_bias += alpha * (instant - gyro_bias);
          const double norm = gyro_bias.norm();
          if (norm > 0.05) {
            gyro_bias *= 0.05 / norm;
          }
        }
      }
    }

    bool high_rate_add = true;
    bool high_rate_publish = true;
    const Eigen::Matrix4d T_wc = frame.T_wc;
    Eigen::Matrix4d T_publish = T_wc;
    if (tight && T_wc.allFinite()) {
      Eigen::Matrix4d T_Gc = Eigen::Matrix4d::Identity();
      T_Gc.block<3, 3>(0, 0) = R_gv * T_wc.block<3, 3>(0, 0);
      T_Gc.block<3, 1>(0, 3) = R_gv * T_wc.block<3, 1>(0, 3);

      VioInput input;
      input.stamp = left[i].stamp + conf.imu.time_shift;
      input.T_wc = T_Gc;
      input.stationary = frame.stationary;
      bool current_gnss_epoch = false;
      if (conf.gnss_dd) {
        auto lower = std::lower_bound(
            gnss_epochs.begin(), gnss_epochs.end(), left[i].stamp,
            [](const GnssDdEpoch& e, double stamp) { return e.stamp < stamp; });
        const GnssDdEpoch* nearest = nullptr;
        if (lower != gnss_epochs.end() &&
            std::fabs(lower->stamp - left[i].stamp) <= 0.03) {
          nearest = &(*lower);
        }
        if (lower != gnss_epochs.begin()) {
          const GnssDdEpoch* previous = &(*(lower - 1));
          if (std::fabs(previous->stamp - left[i].stamp) <= 0.03 &&
              (nearest == nullptr ||
               std::fabs(previous->stamp - left[i].stamp) <
                   std::fabs(nearest->stamp - left[i].stamp))) {
            nearest = previous;
          }
        }
        if (nearest != nullptr) {
          current_gnss_epoch = true;
          if (have_gnss_alignment) {
            if (conf.gnss_code) input.gnss_code = nearest->code;
            if (conf.gnss_phase) input.gnss_phase = nearest->phase;
          }
        }
      }
      if (conf.gnss_dd && have_gnss_alignment) {
        Eigen::Vector3d ecef_antenna;
        if (gnss_track.interpolate(left[i].stamp, &ecef_antenna)) {
          input.has_gnss_position = true;
          input.gnss_position_ecef = ecef_antenna;
        }
      }
      // Check that the visual matches span the same interval as the VIO state.
      const bool aligned = have_vio_previous &&
                           std::fabs(previous_stamp + conf.imu.time_shift - vio_previous_stamp) < 1e-6;
      // Use visual matches only for healthy frames.
      const bool use_visual = high_rate_vio ? frame.ok : (aligned && frame.ok);
      if (use_visual) {
        const std::size_t count =
            std::min(frame.prev_left_points.size(), frame.left_points.size());
        // Subsample matches evenly.
        const std::size_t cap =
            static_cast<std::size_t>(std::max(20, conf.epipolar_vio_matches));
        const std::size_t stride = count > cap ? (count + cap - 1) / cap : 1;
        input.matches.reserve((count + stride - 1) / stride);
        for (std::size_t k = 0; k < count; k += stride) {
          const cv::Point2f& p = frame.prev_left_points[k];
          const cv::Point2f& q = frame.left_points[k];
          input.matches.emplace_back(p.x, p.y, q.x, q.y);
        }
      } else if (!high_rate_vio && have_vio_previous && !aligned) {
        jo::logWarnF("gio: epipolar-vio: frame %zu: the visual matches do not span the VIO interval; "
                     "dropping them for this frame", i);
      }

      std::vector<VioImuSample> samples;
      const double t0 = have_vio_previous ? vio_previous_stamp : input.stamp;
      const double t1 = input.stamp;
      if (t1 > t0) {
        auto it = std::lower_bound(imu.begin(), imu.end(), t0,
                                   [](const ImuSample& sample, double stamp) {
                                     return sample.stamp < stamp;
                                   });
        for (; it != imu.end() && it->stamp <= t1; ++it) {
          VioImuSample sample;
          sample.stamp = it->stamp;
          sample.accel = Eigen::Vector3d(it->accel.x, it->accel.y, it->accel.z);
          sample.gyro = Eigen::Vector3d(it->gyro.x, it->gyro.y, it->gyro.z);
          samples.push_back(sample);
        }
      }

      if (high_rate_vio) {
        const double raw = left[i].stamp;
        bool is_state = false;
        if (!high_rate_have_state) {
          is_state = true;
          high_rate_have_state = true;
          high_rate_last_raw = raw;
          high_rate_next_raw = raw + 0.1;
          high_rate_state_count = 1;
          input.matches.clear();
          high_rate_publish = false;
        } else if (raw + 1e-6 >= high_rate_next_raw) {
          is_state = true;
          if (use_visual && !input.matches.empty()) {
            HighRatePending pending;
            pending.stamp = raw;
            pending.matches = std::move(input.matches);
            high_rate_pending.push_back(std::move(pending));
          }
          const double span = raw - high_rate_last_raw;
          std::vector<VioVisualInterp> visuals;
          double previous_ratio = 1.0;
          for (std::size_t q = 0; q < high_rate_pending.size(); ++q) {
            const double stamp = high_rate_pending[q].stamp;
            const double curr =
                span > 1e-9
                    ? std::min(1.0, std::max(0.0,
                                             (stamp - high_rate_last_raw - conf.imu.time_shift) / span))
                    : 1.0;
            if (!high_rate_pending[q].matches.empty()) {
              VioVisualInterp observation;
              observation.matches = std::move(high_rate_pending[q].matches);
              observation.prev_ratio = q == 0 ? 1.0 : previous_ratio;
              observation.curr_ratio = curr;
              observation.prev_in_previous_interval = (q == 0);
              visuals.push_back(std::move(observation));
            }
            previous_ratio = curr;
          }
          high_rate_pending.clear();
          input.matches.clear();
          const int visual_keyframe = std::max(1, conf.epipolar_vio_visual_keyframe);
          high_rate_visual_keyframe =
              high_rate_state_count % static_cast<std::size_t>(visual_keyframe) == 0;
          high_rate_visual_matches = 0;
          for (const VioVisualInterp& obs : visuals) {
            high_rate_visual_matches += obs.matches.size();
          }
          if (high_rate_visual_keyframe) {
            input.visual_interp = std::move(visuals);
          }
          high_rate_last_raw = raw;
          high_rate_next_raw = raw + 0.1;
          ++high_rate_state_count;
          high_rate_publish = (high_rate_state_count % 10 == 0);
        } else {
          if (use_visual && !input.matches.empty()) {
            HighRatePending pending;
            pending.stamp = raw;
            pending.matches = std::move(input.matches);
            high_rate_pending.push_back(std::move(pending));
          }
          input.matches.clear();
          high_rate_add = false;
          high_rate_publish = false;
        }
        (void)is_state;
      }

      if (high_rate_add) {
        const auto vio_started = std::chrono::steady_clock::now();
        if (high_rate_vio) {
          vio->addFrame(input, samples, false);
          if (high_rate_publish) {
            vio->solve();
          }
        } else {
          vio->addFrame(input, samples);
        }
        const double vio_seconds =
            std::chrono::duration<double>(std::chrono::steady_clock::now() - vio_started).count();
        vio_ms = vio_seconds * 1000.0;
        result.seconds_track += vio_seconds;
        vio_previous_stamp = t1;
        have_vio_previous = true;
      }

      const VioState& s = vio->state();
      if (conf.gnss_dd && s.valid) {
        Eigen::Vector3d ecef_antenna;
        if (gnss_track.interpolate(left[i].stamp, &ecef_antenna)) {
          const Eigen::Matrix4d T_Gb = s.T_wc * T_bc.inverse();
          const Eigen::Vector3d lever(conf.gnss_lever[0], conf.gnss_lever[1],
                                      conf.gnss_lever[2]);
          const Eigen::Vector3d local_antenna =
              T_Gb.block<3, 1>(0, 3) + T_Gb.block<3, 3>(0, 0) * lever;
          gnss_alignment.add(left[i].stamp, local_antenna, ecef_antenna);
          // Refine local-to-ECEF yaw as the baseline grows.
          if ((!have_gnss_alignment || i % 100 == 0) && gnss_alignment.ready()) {
            GnssAlignmentResult alignment;
            std::string alignment_error;
            if (gnss_alignment.estimate(&alignment, &alignment_error) &&
                alignment.T_ECEF_G.allFinite()) {
              const bool first = !have_gnss_alignment;
              vio->setWorldToEcef(alignment.T_ECEF_G);
              have_gnss_alignment = true;
              if (first || i % 1000 == 0) {
                jo::logInfoF(
                    "gio: GNSS ECEF/yaw %s at frame %zu: %d sample(s), horizontal span %.1f m, "
                    "yaw %.2f deg, residual rms %.2f m",
                    first ? "initialised" : "refined", i, alignment.samples,
                    alignment.horizontal_span,
                    alignment.yaw * 180.0 / 3.14159265358979323846,
                    alignment.residual_rms);
              }
            }
          }
        }
      }
      if (s.valid && !output_vo) {
        T_publish.block<3, 3>(0, 0) = R_gv.transpose() * s.T_wc.block<3, 3>(0, 0);
        T_publish.block<3, 1>(0, 3) = R_gv.transpose() * s.T_wc.block<3, 1>(0, 3);
      }
      if (high_rate_vio && high_rate_publish && s.valid) {
        const Eigen::Matrix4d T_vo = T_Gc;
        const Eigen::Matrix4d T_vio = s.T_wc;
        const double dpos = (T_vio.block<3, 1>(0, 3) - T_vo.block<3, 1>(0, 3)).norm();
        const double dang =
            (Eigen::AngleAxisd(T_vo.block<3, 3>(0, 0).transpose() *
                                  T_vio.block<3, 3>(0, 0))
                 .angle());
        jo::logInfoF(
            "epipolar-vio high-rate: state %zu frames %d marg %d keyframe %d "
            "visual_obs %zu vio_vo_dp %.3f m vio_vo_da %.2f deg v %.2f "
            "bg (%.4f %.4f %.4f) ba (%.4f %.4f %.4f) feats %d inliers %d scale %.3f flow %.2f",
            high_rate_state_count, vio->frames(), vio->marginalizedFrames(),
            high_rate_visual_keyframe ? 1 : 0, high_rate_visual_matches, dpos,
            dang * 180.0 / 3.14159265358979323846, s.v_wb.norm(), s.bg.x(), s.bg.y(), s.bg.z(),
            s.ba.x(), s.ba.y(), s.ba.z(), frame.detected, frame.inliers, frame.scale,
            frame.mean_flow);
      }
      if (conf.debug_every > 0 && i % static_cast<std::size_t>(conf.debug_every) == 0) {
        const double pose_sd = std::sqrt(std::max(0.0, s.pose_cov(3, 3) + s.pose_cov(4, 4) + s.pose_cov(5, 5)));
        jo::logInfoF(
            "gio: epipolar-vio: frame %5zu t %.3f  v %6.2f m/s  bg (%.5f, %.5f, %.5f)  ba (%7.4f, %7.4f, %7.4f)"
            "  pose sd %.3e m  matches %zu",
            i, left[i].stamp, s.v_wb.norm(), s.bg.x(), s.bg.y(), s.bg.z(), s.ba.x(), s.ba.y(), s.ba.z(),
            pose_sd, input.matches.size());
      }
    }

    const Eigen::Vector3d centre = T_publish.block<3, 1>(0, 3);
    if (centre.allFinite() && (!high_rate_vio || high_rate_publish || output_vo)) {
      pose_stamp.push_back(left[i].stamp);
      pose_T_wc.push_back(T_publish);
      if (tight) {
        vio_pose_T_wc.push_back(T_publish);
      }
    }

    if (conf.debug_every > 0 && i % static_cast<std::size_t>(conf.debug_every) == 0) {
      const double frame_ms =
          std::chrono::duration<double>(std::chrono::steady_clock::now() - frame_started).count() * 1000.0;
      jo::logInfoF(
          "gio: epipolar: frame %5zu t %.3f  detected %4d  stereo %4d  matches %4d  inliers %4d  pnp %4d  scale %.3f (line %.3f depth %.3f)  flow %.2f px  rot %6.2f deg  "
          "pose (%.2f, %.2f, %.2f)  ms frame/read/vio %.1f/%.1f/%.1f  ms match/feat/pose/pnp %.1f/%.1f/%.1f/%.1f  bias (%.4f, %.4f, %.4f)%s",
          i, left[i].stamp, frame.detected, frame.stereo, frame.matches, frame.inliers, frame.pnp_inliers, frame.scale, frame.scale_line, frame.scale_depth,
          frame.mean_flow, frame.rotation_deg,
          centre.x(), centre.y(), centre.z(), frame_ms, frame_io_seconds * 1000.0, vio_ms,
          frame.ms_match, frame.ms_features, frame.ms_pose, frame.ms_pnp,
          gyro_bias.x(), gyro_bias.y(), gyro_bias.z(), frame.ok ? "" : "  [extrapolated]");
    }

    if (progress != nullptr) {
      ProgressInfo info;
      info.frame = i;
      info.frames = left.size();
      info.stamp = left[i].stamp;
      // Publish tracked status only when a pose is emitted.
      info.tracked = centre.allFinite() && std::fabs(centre.x()) < 1.0e6 &&
                     (!high_rate_vio || high_rate_publish || output_vo);
      info.x = centre.x();
      info.y = centre.y();
      info.z = centre.z();
      if (image_left.isContinuous() && image_left.type() == CV_8UC1) {
        info.gray = image_left.data;
        info.width = image_left.cols;
        info.height = image_left.rows;
        info.gray_mat = image_left;  // refcounted image buffer
        keypoints_scratch.clear();
        keypoints_scratch.reserve(frame.left_points.size() * 2);
        for (const cv::Point2f& p : frame.left_points) {
          keypoints_scratch.push_back(p.x);
          keypoints_scratch.push_back(p.y);
        }
        info.keypoints_xy = keypoints_scratch.empty() ? nullptr : keypoints_scratch.data();
        info.keypoint_count = frame.left_points.size();
      }
      if (image_right.isContinuous() && image_right.type() == CV_8UC1) {
        info.gray_right = image_right.data;
        info.width_right = image_right.cols;
        info.height_right = image_right.rows;
        info.gray_right_mat = image_right;
        keypoints_right_scratch.clear();
        keypoints_right_scratch.reserve(frame.right_points.size() * 2);
        for (const cv::Point2f& p : frame.right_points) {
          keypoints_right_scratch.push_back(p.x);
          keypoints_right_scratch.push_back(p.y);
        }
        info.keypoints_right_xy =
            keypoints_right_scratch.empty() ? nullptr : keypoints_right_scratch.data();
        info.keypoint_right_count = frame.right_points.size();
      }
      const auto callback_started = std::chrono::steady_clock::now();
      progress(info, progress_user);
      result.seconds_progress +=
          std::chrono::duration<double>(std::chrono::steady_clock::now() - callback_started).count();
    }

    previous_stamp = left[i].stamp;
    have_previous_stamp = true;
  }
  if (prefetch_enabled) {
    prefetch_stop.store(true);
    prefetch_space.notify_all();
    prefetch_ready.notify_all();
    prefetch_thread.join();
  }
  result.seconds_decode = prefetch_enabled ? prefetch_seconds : io_wait_seconds;
  result.seconds_io_wait = io_wait_seconds;
  result.prefetched = prefetch_enabled;

  const std::string solution = conf.resolvedSolution(repo_root);
  {
    std::ofstream out(solution);
    if (!out) {
      result.error = "cannot write " + solution;
      return result;
    }
    out << std::fixed << std::setprecision(6);
    out << "# timestamp x y z qx qy qz qw\n";
    // Prefer tight VIO poses, then window poses, then per-frame poses.
    const std::vector<Eigen::Matrix4d>& final_poses = vo.poses();
    const bool use_vio = tight && vio_pose_T_wc.size() == pose_stamp.size();
    const bool use_window = !use_vio && final_poses.size() == pose_stamp.size();
    for (std::size_t k = 0; k < pose_stamp.size(); ++k) {
      const Eigen::Matrix4d& T = use_vio ? vio_pose_T_wc[k] : (use_window ? final_poses[k] : pose_T_wc[k]);
      const Eigen::Vector3d t = T.block<3, 1>(0, 3);
      const Eigen::Quaterniond q(T.block<3, 3>(0, 0));
      out << pose_stamp[k] << " " << t.x() << " " << t.y() << " " << t.z() << " " << q.x() << " "
          << q.y() << " " << q.z() << " " << q.w() << "\n";
    }
    result.poses = pose_stamp.size();
  }
  result.solution_path = solution;
  result.wall_seconds =
      std::chrono::duration<double>(std::chrono::steady_clock::now() - started).count();
  result.ok = result.poses > 0 || result.cancelled;
  if (!result.ok) {
    result.error = "the run produced no pose";
  }
  jo::logInfoF("gio: epipolar: %zu frame(s) processed, %zu pose(s), %zu extrapolated, %.1f s wall%s",
               frames_processed, result.poses, extrapolated, result.wall_seconds,
               result.cancelled ? " (stopped)" : "");
  return result;
}

}  // namespace gio
