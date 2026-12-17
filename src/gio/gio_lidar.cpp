#include "gio_lidar.h"

#include "epipolar/epipolar_vo.h"
#include "gio_gnss.h"
#include "gio_sensors.h"
#include "gnss/gnss_prep.h"
#include "gio/gnss_alignment.h"
#include "lidar/cloud_io.h"
#include "lidar/lidar_odometry.h"
#include "lidar/lidar_scan.h"
#include "vio/vio_async_window.h"
#include "vio/vio_window.h"

#include <opencv2/imgproc.hpp>

#include "common/log.h"

#include <Eigen/Geometry>
#include <sophus/se3.hpp>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <deque>
#include <unordered_map>
#include <thread>
#include <fstream>
#include <iomanip>
#include <memory>
#include <vector>

namespace gio {

namespace {

constexpr double kDegToRad = 3.14159265358979323846 / 180.0;

/// Inertial prediction state: pose, velocity, gravity, gyro bias and IMU samples.
struct InertialState {
  Sophus::SE3f T_wb;                                  // world <- body (body = IMU)
  Eigen::Vector3f v_w = Eigen::Vector3f::Zero();
  Eigen::Vector3f g_w = Eigen::Vector3f::Zero();
  Eigen::Vector3f bg = Eigen::Vector3f::Zero();
  Sophus::SE3f T_bl;                                  // body <- lidar
  std::vector<ImuSample> imu;
  std::size_t cursor = 0;
  double last_stamp = 0.0;
  bool ready = false;
};

bool parseImuExtrinsic(const Conf& conf, Sophus::SE3f* T_bl, std::string* error) {
  Eigen::Matrix3f R = Eigen::Matrix3f::Identity();
  Eigen::Vector3f t = Eigen::Vector3f::Zero();
  if (conf.has_lidar_extrinsic) {
    for (int r = 0; r < 3; ++r) {
      for (int c = 0; c < 3; ++c) {
        R(r, c) = static_cast<float>(conf.r_bl[r * 3 + c]);
      }
      t(r) = static_cast<float>(conf.t_bl[r]);
    }
  }
  const Eigen::Quaternionf q(R);
  if (!R.allFinite() || std::fabs(q.norm() - 1.0f) > 0.1f) {
    if (error != nullptr) {
      *error = "r_bl is not a rotation matrix";
    }
    return false;
  }
  *T_bl = Sophus::SE3f(q.normalized(), t);
  return true;
}

Eigen::Matrix4d matrix4d(const Sophus::SE3f& T) { return T.matrix().cast<double>(); }

Sophus::SE3f se3f(const Eigen::Matrix4d& T) {
  const Eigen::Matrix3f R = T.block<3, 3>(0, 0).cast<float>();
  const Eigen::Vector3f t = T.block<3, 1>(0, 3).cast<float>();
  return Sophus::SE3f(Eigen::Quaternionf(R).normalized(), t);
}

/// Propagate the inertial state to time `to` using IMU samples.
void propagate(InertialState* state, double to) {
  if (!state->ready || to <= state->last_stamp) {
    state->last_stamp = std::max(state->last_stamp, to);
    return;
  }
  const std::vector<ImuSample>& imu = state->imu;
  while (state->cursor < imu.size() && imu[state->cursor].stamp < state->last_stamp) {
    ++state->cursor;
  }
  double t = state->last_stamp;
  while (state->cursor < imu.size() && imu[state->cursor].stamp <= to) {
    const ImuSample& s = imu[state->cursor];
    const double dt = std::max(0.0, s.stamp - t);
    if (dt > 1e-6) {
      const Eigen::Vector3f omega(s.gyro.x - state->bg.x(), s.gyro.y - state->bg.y(),
                                  s.gyro.z - state->bg.z());
      const Eigen::Vector3f accel(s.accel.x, s.accel.y, s.accel.z);
      const Eigen::Vector3f a_w = state->T_wb.rotationMatrix() * accel + state->g_w;
      const Eigen::Vector3f p_w = state->T_wb.translation() +
                                  state->v_w * static_cast<float>(dt) +
                                  0.5f * a_w * static_cast<float>(dt * dt);
      state->v_w += a_w * static_cast<float>(dt);
      const Sophus::SO3f R_wb = state->T_wb.so3() * Sophus::SO3f::exp(omega * static_cast<float>(dt));
      state->T_wb = Sophus::SE3f(R_wb, p_w);
      t = s.stamp;
    }
    ++state->cursor;
  }
  // Catch up to the requested time with the last measurement held constant.
  const double dt = to - t;
  if (dt > 1e-6 && !imu.empty()) {
    const ImuSample& s = imu[std::min(state->cursor, imu.size()) - 1];
    const Eigen::Vector3f accel(s.accel.x, s.accel.y, s.accel.z);
    const Eigen::Vector3f a_w = state->T_wb.rotationMatrix() * accel + state->g_w;
    const Eigen::Vector3f p_w = state->T_wb.translation() +
                                state->v_w * static_cast<float>(dt) +
                                0.5f * a_w * static_cast<float>(dt * dt);
    state->v_w += a_w * static_cast<float>(dt);
    state->T_wb = Sophus::SE3f(state->T_wb.so3(), p_w);
  }
  state->last_stamp = to;
}

}  // namespace

RunResult runLidarConf(const Conf& conf, const std::string& repo_root,
                       void (*progress)(const ProgressInfo&, void*), void* progress_user,
                       const std::atomic<bool>* cancel) {
  RunResult result;
  const auto started = std::chrono::steady_clock::now();
  const bool backbone = (conf.mode == Mode::kGnssInertialLidar ||
                         conf.mode == Mode::kGnssInertialLidarEpipolar);
  const bool lvi = (conf.mode == Mode::kLvi || conf.mode == Mode::kGnssInertialLidarEpipolar);
  const bool inertial = (conf.mode == Mode::kLidarInertial || lvi || backbone);

  std::string error;
  result.solution_path = conf.resolvedSolution(repo_root);
  result.settings_path = settingsPathFor(conf, repo_root);

  std::vector<std::pair<double, std::string>> scans;
  if (!listLidarScans(conf.lidar_dir, &scans, &error)) {
    result.error = error;
    return result;
  }
  jo::logInfoF("gio: %zu LiDAR scan(s) from %s", scans.size(), conf.lidar_dir.c_str());

  InertialState state;
  if (inertial) {
    if (!parseImuExtrinsic(conf, &state.T_bl, &error)) {
      result.error = error;
      return result;
    }
    std::vector<ImuSample> imu;
    if (!collectImu(conf, &imu, &error) || imu.empty()) {
      result.error = "inertial mode needs IMU samples: " + error;
      return result;
    }
    state.imu = std::move(imu);
    jo::logInfoF("gio: %zu inertial sample(s), %.3f .. %.3f", state.imu.size(),
                 state.imu.front().stamp, state.imu.back().stamp);
    // Estimate gravity direction and gyro bias from the opening standstill.
    const double rest_end = state.imu.front().stamp + 2.0;
    Eigen::Vector3f acc_sum = Eigen::Vector3f::Zero();
    Eigen::Vector3f gyro_sum = Eigen::Vector3f::Zero();
    int n = 0;
    for (const ImuSample& s : state.imu) {
      if (s.stamp > rest_end) {
        break;
      }
      acc_sum += Eigen::Vector3f(s.accel.x, s.accel.y, s.accel.z);
      gyro_sum += Eigen::Vector3f(s.gyro.x, s.gyro.y, s.gyro.z);
      ++n;
    }
    if (n > 0) {
      state.bg = gyro_sum / static_cast<float>(n);
      const Eigen::Vector3f acc_mean = acc_sum / static_cast<float>(n);
      // First scan defines the world frame; align the body pose with the LiDAR extrinsic.
      state.T_wb = state.T_bl;
      state.g_w = -(state.T_wb.rotationMatrix() * acc_mean);
      state.last_stamp = state.imu.front().stamp;
      state.ready = true;
      jo::logInfoF("gio: gravity in the world (%.2f, %.2f, %.2f), |g| %.2f, gyro bias |%.4f| rad/s",
                   state.g_w.x(), state.g_w.y(), state.g_w.z(), state.g_w.norm(), state.bg.norm());
    }
  }

  // ---- LVI visual front end ---------------------------------------------------------------
  // Epipolar point-line matches propagated through visual frames between scan poses.
  std::vector<FrameRef> visual_left;
  std::vector<FrameRef> visual_right;
  std::vector<int> visual_right_for;
  std::unique_ptr<EpipolarVo> visual_vo;
  Eigen::Matrix4d T_bc = Eigen::Matrix4d::Identity();
  Eigen::Matrix4d T_bl = Eigen::Matrix4d::Identity();
  std::size_t visual_cursor = 0;
  bool have_latest_visual = false;
  double latest_visual_stamp = 0.0;
  double last_window_visual_stamp = 0.0;
  // Point-line correspondences carried from the previous window scan's visual frame.
  std::vector<cv::Point2f> visual_last_points;
  std::vector<cv::Point2f> visual_origin_points;
  std::vector<unsigned char> visual_origin_valid;
  std::vector<Eigen::Vector4d> visual_pending_matches;
  // Latest image pair and matches for the UI stereo panels.
  cv::Mat ui_left_image;
  cv::Mat ui_right_image;
  std::vector<cv::Point2f> ui_left_points;
  std::vector<cv::Point2f> ui_right_points;
  std::vector<float> ui_left_scratch;
  std::vector<float> ui_right_scratch;
  int visual_factors = 0;
  int visual_scans = 0;
  int visual_failures = 0;
  int visual_images_processed = 0;
  if (lvi) {
    if (!inertial || !state.ready) {
      result.error = "lvi needs a usable opening IMU standstill";
      return result;
    }
    if (!collectFrames(conf, &visual_left, &error) || visual_left.empty()) {
      result.error = "lvi images: " + (error.empty() ? std::string("no frames") : error);
      return result;
    }
    if (!collectFramesRight(conf, &visual_right, &error) || visual_right.empty()) {
      result.error = "lvi right images: " + (error.empty() ? std::string("no frames") : error);
      return result;
    }
    visual_right_for.assign(visual_left.size(), -1);
    bool same_stamps = visual_right.size() == visual_left.size();
    if (same_stamps) {
      for (std::size_t k = 0; k < visual_left.size(); ++k) {
        if (std::fabs(visual_left[k].stamp - visual_right[k].stamp) > 0.01) {
          same_stamps = false;
          break;
        }
      }
    }
    if (same_stamps) {
      for (std::size_t k = 0; k < visual_left.size(); ++k) {
        visual_right_for[k] = static_cast<int>(k);
      }
    } else {
      for (std::size_t k = 0; k < visual_left.size(); ++k) {
        std::size_t best = 0;
        double best_gap = 1e9;
        for (std::size_t j = 0; j < visual_right.size(); ++j) {
          const double gap = std::fabs(visual_left[k].stamp - visual_right[j].stamp);
          if (gap < best_gap) {
            best_gap = gap;
            best = j;
          }
        }
        if (best_gap <= 0.02) {
          visual_right_for[k] = static_cast<int>(best);
        }
      }
    }
    EpipolarVoOptions visual_options;
    visual_options.fx = conf.camera.fx;
    visual_options.fy = conf.camera.fy;
    visual_options.cx = conf.camera.cx;
    visual_options.cy = conf.camera.cy;
    visual_options.width = conf.camera.width;
    visual_options.height = conf.camera.height;
    visual_options.baseline = conf.baseline;
    visual_options.max_features = static_cast<std::size_t>(std::max(100, conf.epipolar_features));
    visual_options.pnp_radius = conf.epipolar_pnp_radius;
    visual_options.pnp_features = conf.epipolar_pnp_features;
    visual_options.pnp_max_depth = conf.epipolar_pnp_max_depth;
    visual_options.epipolar_mask = conf.epipolar_pointline_mask;
    visual_options.keyframe_distance = conf.epipolar_keyframe_distance;
    visual_options.keyframe_angle = conf.epipolar_keyframe_degrees * kDegToRad;
    visual_options.window_frames = conf.epipolar_window_frames;
    if (conf.epipolar_window == "on") {
      visual_options.window_mode = 1;
    } else if (conf.epipolar_window == "off") {
      visual_options.window_mode = 2;
    }
    visual_vo.reset(new EpipolarVo(visual_options));
    for (int r = 0; r < 3; ++r) {
      for (int c = 0; c < 3; ++c) {
        T_bc(r, c) = conf.camera.r_bc[r * 3 + c];
      }
      T_bc(r, 3) = conf.camera.t_bc[r];
    }
    T_bl = state.T_bl.matrix().cast<double>();
    jo::logInfoF("gio: lvi: %zu left / %zu right image(s), epipolar point-line matches -> LiDAR window",
                 visual_left.size(), visual_right.size());
  }

  // ---- the scan window -------------------------------------------------------------------
  const std::size_t first =
      std::min(static_cast<std::size_t>(std::max(0, conf.start_frame)), scans.size() - 1);
  const double end_stamp =
      conf.duration > 0.0 ? scans[first].first + conf.duration : 1.0e18;

  // ---- GNSS factors for GVLI ---------------------------------------------------------------
  // GNSS DD epochs and ECEF track for the LiDAR window.
  const bool gnss = (lvi || backbone) && conf.gnss_dd;
  std::vector<GnssDdEpoch> gnss_epochs;
  bool have_gnss_alignment = false;
  GnssEcefTrack gnss_track;
  GnssYawAlignment gnss_alignment;
  if (gnss) {
    GnssPrepOptions gnss_options;
    gnss_options.rover_obs = conf.gnss_rover;
    gnss_options.base_obs = conf.gnss_base;
    gnss_options.nav = conf.gnss_nav;
    gnss_options.base_ecef =
        Eigen::Vector3d(conf.gnss_base_ecef[0], conf.gnss_base_ecef[1], conf.gnss_base_ecef[2]);
    gnss_options.lever_body =
        Eigen::Vector3d(conf.gnss_lever[0], conf.gnss_lever[1], conf.gnss_lever[2]);
    gnss_options.start = scans[first].first;
    gnss_options.end = std::min(end_stamp, scans.back().first + 1e-6);
    gnss_options.code_sigma = conf.gnss_code_sigma;
    gnss_options.phase_sigma = conf.gnss_phase_sigma;
    gnss_options.phase_slip_threshold = conf.gnss_phase_slip;
    gnss_options.code_outlier_threshold = conf.gnss_code_outlier;
    if (!prepareGnssDd(gnss_options, &gnss_epochs, &error)) {
      result.error = "lvi gnss: " + error;
      return result;
    }
    jo::logInfoF("gio: lvi gnss: %zu epoch(s), %.1f .. %.1f", gnss_epochs.size(),
                 gnss_epochs.front().stamp, gnss_epochs.back().stamp);
    std::vector<Eigen::Vector3d> gnss_positions;
    if (!solveGnssOnlyPositions(conf, gnss_epochs, &gnss_positions, &error)) {
      result.error = "lvi gnss ECEF initialisation: " + error;
      return result;
    }
    gnss_track.stamps.reserve(gnss_epochs.size());
    gnss_track.positions.reserve(gnss_epochs.size());
    for (std::size_t k = 0; k < gnss_epochs.size(); ++k) {
      gnss_track.stamps.push_back(gnss_epochs[k].stamp);
      gnss_track.positions.push_back(gnss_positions[k]);
    }
    jo::logInfoF("gio: lvi GNSS ECEF track: %zu pose(s), %.1f .. %.1f",
                 gnss_track.stamps.size(), gnss_track.stamps.front(),
                 gnss_track.stamps.back());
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
  std::unique_ptr<CloudAccumulator> cloud;
  if (!conf.cloud_dir.empty()) {
    cloud.reset(new CloudAccumulator(conf.cloud_voxel,
                                     static_cast<std::size_t>(conf.cloud_max_points)));
  }

  // ---- the fixed-lag window ---------------------------------------------------------------
  // Fixed-lag window over recent scans with LiDAR and optional inertial factors.
  const bool use_lidar_window = conf.lidar_window >= 2;
  const bool publish_window = use_lidar_window && conf.lidar_window_output == "window";
  if (use_lidar_window && conf.lidar_window_output != "window" &&
      conf.lidar_window_output != "icp") {
    result.error = "lidar_window_output must be `window` or `icp`";
    return result;
  }
  std::unique_ptr<AsyncVioWindow> window;
  Eigen::Matrix3d R_gv = Eigen::Matrix3d::Identity();
  double world_tilt_deg = 0.0;
  bool persistent_lidar_run = false;
  if (use_lidar_window) {
    VioOptions vio_options;
    vio_options.window = backbone ? std::max(2, conf.gnss_window) : conf.lidar_window;
    vio_options.lidar = true;
    vio_options.lvi_visual = lvi;
    const bool persistent_lidar =
        conf.lidar_window_persistent &&
        (lvi || conf.mode == Mode::kLidarInertial);
    persistent_lidar_run = persistent_lidar;
    vio_options.joint_lidar_map = lvi && !persistent_lidar;
    vio_options.joint_lidar_persistent = persistent_lidar;
    vio_options.joint_lidar_sigma = conf.lidar_window_point_sigma;
    vio_options.joint_lidar_max_points = persistent_lidar ? 60 : 300;
    if (persistent_lidar) {
      // Persistent LiDAR map policy.
      vio_options.lidar_point_sigma = conf.lidar_window_point_sigma;
      vio_options.lidar_point_huber_delta = 3.0;
      vio_options.joint_lidar_voxel = 0.5;
      vio_options.joint_lidar_map_cap = 800000;
      vio_options.joint_lidar_keyframe_distance = 0.5;
      vio_options.joint_lidar_keyframe_degrees = 3.0;
      vio_options.joint_lidar_map_radius = 250.0;
    }
    if (lvi) {
      // Convert camera poses to LiDAR poses for the visual edge.
      vio_options.T_sc = T_bc.inverse() * T_bl;
    }
    vio_options.visual_only = !inertial;
    vio_options.marginalize = conf.lidar_window_marginalize;
    if (vio_options.marginalize) {
      // Keep marginalized scan information in a block-Schur prior.
      vio_options.allow_large_marginalize_window = true;
      vio_options.high_rate_block_schur = true;
      vio_options.fix_oldest = true;
      vio_options.fix_oldest_stationary = true;
      vio_options.carry_slide_velocity_bias_prior = true;
      vio_options.slide_velocity_sigma = 0.05;
    }
    vio_options.vo_anchor = backbone ? false : conf.lidar_window_anchor;
    vio_options.anchor_per_frame = backbone ? false : conf.lidar_window_anchor_all;
    vio_options.fix_biases = conf.lidar_window_fix_biases;
    vio_options.vo_prior_trans_sigma = conf.lidar_window_prior_trans;
    vio_options.vo_prior_rot_sigma = conf.lidar_window_prior_rot_deg * kDegToRad;
    vio_options.lidar_relative_trans_sigma = conf.lidar_window_relative_trans;
    vio_options.lidar_relative_rot_sigma = conf.lidar_window_relative_rot_deg * kDegToRad;
    vio_options.lidar_point_sigma = conf.lidar_window_point_sigma;
    vio_options.visual_relative_trans_sigma = conf.lvi_visual_trans_sigma;
    vio_options.visual_relative_rot_sigma = conf.lvi_visual_rot_deg * kDegToRad;
    vio_options.visual_relative_huber_delta = conf.lvi_visual_huber;
    vio_options.gnss = gnss;
    vio_options.gnss_weight = conf.gnss_weight;
    vio_options.gnss_code_huber_delta = conf.gnss_code_huber;
    vio_options.gnss_position_sigma = backbone ? 0.0 : conf.gnss_position_sigma;
    vio_options.gnss_yaw_sigma =
        backbone ? 0.0 : conf.gnss_yaw_sigma_deg * 3.14159265358979323846 / 180.0;
    vio_options.gnss_lever =
        Eigen::Vector3d(conf.gnss_lever[0], conf.gnss_lever[1], conf.gnss_lever[2]);
    vio_options.gnss_phase_gate = 1.0;
    vio_options.gnss_float_ambiguity = false;
    vio_options.initial_ba = Eigen::Vector3d::Zero();
    vio_options.bias_prior_sigma = 0.1;
    if (inertial) {
      if (!state.ready) {
        result.error = "lidar-inertial window needs a usable opening IMU standstill";
        return result;
      }
      if (conf.imu.noise_gyro <= 0.0 || conf.imu.noise_acc <= 0.0 ||
          conf.imu.gyro_walk <= 0.0 || conf.imu.acc_walk <= 0.0) {
        result.error =
            "lidar-inertial window needs positive imu_noise_gyro, imu_noise_acc, imu_gyro_walk and "
            "imu_acc_walk";
        return result;
      }
      const Eigen::Vector3d g_w = state.g_w.cast<double>();
      if (!g_w.allFinite() || g_w.norm() < 5.0) {
        result.error = "lidar-inertial window: the opening gravity vector is unusable";
        return result;
      }
      // The window's world is gravity-aligned; the scan-to-map world is the first LiDAR frame.
      R_gv = Eigen::Quaterniond::FromTwoVectors(g_w.normalized(),
                                                Eigen::Vector3d(0.0, 0.0, -1.0))
                 .toRotationMatrix();
      world_tilt_deg =
          std::acos(std::max(-1.0, std::min(1.0, g_w.normalized().dot(
                                                      Eigen::Vector3d(0.0, 0.0, -1.0))))) /
          kDegToRad;
      vio_options.R_bc = state.T_bl.rotationMatrix().cast<double>();
      vio_options.t_bc = state.T_bl.translation().cast<double>();
      vio_options.calib = ORB_SLAM3::IMU::Calib(
          Sophus::SE3f(state.T_bl.rotationMatrix(), state.T_bl.translation()),
          static_cast<float>(conf.imu.noise_gyro), static_cast<float>(conf.imu.noise_acc),
          static_cast<float>(conf.imu.gyro_walk), static_cast<float>(conf.imu.acc_walk));
      vio_options.initial_bg = state.bg.cast<double>();
    } else {
      // LiDAR-only: body == LiDAR, no inertial factors.
      vio_options.R_bc = Eigen::Matrix3d::Identity();
      vio_options.t_bc = Eigen::Vector3d::Zero();
      vio_options.initial_bg = Eigen::Vector3d::Zero();
    }
    window.reset(new AsyncVioWindow(vio_options));
    jo::logInfoF(
        "gio: lidar window %d scan(s), output %s, %s, point-to-plane sigma %.3f m (%d pts/scan), "
        "anchor sigma %.3f m / %.2f deg",
        vio_options.window, publish_window ? "window" : "icp", inertial ? "with IMU" : "LiDAR only",
        vio_options.lidar_point_sigma, options.max_window_points, vio_options.vo_prior_trans_sigma,
        vio_options.vo_prior_rot_sigma / kDegToRad);
    if (inertial) {
      jo::logInfoF("gio: lidar window world tilt %.2f deg, initial bg (%.6f, %.6f, %.6f) rad/s",
                   world_tilt_deg, vio_options.initial_bg.x(), vio_options.initial_bg.y(),
                   vio_options.initial_bg.z());
    }
  }

  std::vector<double> pose_stamp;
  std::vector<Sophus::SE3f> pose_wl;
  Sophus::SE3f last_pose;         // world <- lidar, previous registered scan
  Sophus::SE3f prev_pose;
  bool have_last = false;
  bool have_prev = false;
  int failed = 0;
  int registered = 0;
  // Last scan that entered the window.
  Sophus::SE3f window_prev_pose;
  double window_prev_stamp = 0.0;
  bool have_window_prev = false;
  int window_updates = 0;
  int window_fallbacks = 0;
  int window_consecutive_fallbacks = 0;
  VioState window_state;
  bool have_window_state = false;
  // IMU time shift: t_imu = t_scan + shift.
  const double window_time_shift = inertial ? conf.imu.time_shift : 0.0;

  // Local cloud points for the trajectory view.
  std::deque<std::pair<Eigen::Vector3f, float> > view_points;
  std::vector<float> view_xyz;
  std::vector<float> view_intensity;
  const float kViewRadius = 60.0f;
  const std::size_t kViewMaxPoints = 40000;
  std::size_t view_stride = 1;
  std::size_t since_view = 0;
  std::size_t view_generation = 0;
  std::size_t ui_solve_count = 0;
  // Publish trajectory poses independent of the async window solve.
  double last_trajectory_stamp = -1.0e18;
  double last_window_solution_stamp = -1.0e18;

  std::ofstream out;
  std::size_t last_scan = first;
  std::unordered_map<double, Sophus::SE3f> mapper_pose_by_scan;
  Sophus::SE3f pose_publish = Sophus::SE3f();
    auto emitWindow = [&](const AsyncSolveResult& solved) {
      if (solved.stamps.empty()) return;
      const double stamp = solved.stamps[0];
      VioState ws;
      if (!solved.states.empty()) {
        ws = solved.states.front();
      } else {
        ws = solved.state;
      }
      auto mapper_it = mapper_pose_by_scan.find(stamp);
      if (mapper_it == mapper_pose_by_scan.end()) return;
      const Sophus::SE3f mapper = mapper_it->second;
      pose_publish = mapper;
      bool window_sane = false;
      window_state = ws;
      have_window_state = ws.valid && ws.T_wc.allFinite();
      if (have_window_state) {
        Sophus::SE3f T_window;
        if (inertial) {
          Eigen::Matrix4d T_Gl = ws.T_wc;
          T_Gl.block<3, 3>(0, 0) = R_gv.transpose() * T_Gl.block<3, 3>(0, 0);
          T_Gl.block<3, 1>(0, 3) = R_gv.transpose() * T_Gl.block<3, 1>(0, 3);
          T_window = se3f(T_Gl);
        } else {
          T_window = se3f(ws.T_wc);
        }
        const double jump = (T_window.translation() - mapper.translation()).norm();
        const double angle = (mapper.so3().inverse() * T_window.so3()).log().norm();
        // Reject window poses that deviate too far from the mapper pose.
        window_sane = T_window.translation().allFinite() &&
                      T_window.so3().matrix().allFinite() && jump < 5.0 &&
                      angle < 30.0 * kDegToRad;
        if (window_sane) {
          window_consecutive_fallbacks = 0;
          if (publish_window) {
            pose_publish = T_window;
          }
        } else {
          ++window_fallbacks;
          ++window_consecutive_fallbacks;
          if (window_consecutive_fallbacks == 1 || window_consecutive_fallbacks % 50 == 0) {
            jo::logWarnF(
                "gio: lidar window: scan %.3f pose rejected (jump %.2f m, %.2f deg); publishing ICP",
                stamp, jump, angle / kDegToRad);
          }
        }
        if (gnss) {
          Eigen::Vector3d ecef_antenna;
          if (gnss_track.interpolate(stamp, &ecef_antenna)) {
            // Body/antenna position in the gravity-aligned world for GNSS.
            const Eigen::Matrix4d T_Gb = ws.T_wc * T_bl.inverse();
            const Eigen::Vector3d lever(conf.gnss_lever[0], conf.gnss_lever[1],
                                        conf.gnss_lever[2]);
            const Eigen::Vector3d local_antenna =
                T_Gb.block<3, 1>(0, 3) + T_Gb.block<3, 3>(0, 0) * lever;
            gnss_alignment.add(stamp, local_antenna, ecef_antenna);
            // Refine local-to-ECEF yaw as the baseline grows.
            if ((!have_gnss_alignment || 0 % 50 == 0) && gnss_alignment.ready()) {
              GnssAlignmentResult alignment;
              std::string alignment_error;
              if (gnss_alignment.estimate(&alignment, &alignment_error) &&
                  alignment.T_ECEF_G.allFinite()) {
                const bool first = !have_gnss_alignment;
                window->setWorldToEcef(alignment.T_ECEF_G);
                have_gnss_alignment = true;
                if (first || 0 % 500 == 0) {
                  jo::logInfoF(
                      "gio: lvi GNSS ECEF/yaw %s at scan %zu: %d sample(s), horizontal span "
                      "%.1f m, yaw %.2f deg, residual rms %.2f m",
                      first ? "initialised" : "refined", 0, alignment.samples,
                      alignment.horizontal_span,
                      alignment.yaw * 180.0 / 3.14159265358979323846,
                      alignment.residual_rms);
                }
              }
            }
          }
        }
      }
      // Trajectory publication happens in the scan loop.
      last_window_solution_stamp = stamp;
    };

  const auto emitTrajectory = [&](double stamp, const Sophus::SE3f& output_pose) {
    pose_stamp.push_back(stamp);
    pose_wl.push_back(output_pose);
    last_trajectory_stamp = stamp;
    if (progress != nullptr) {
      // Publish one trajectory point per output stamp.
      ProgressInfo info;
      info.frame = ++ui_solve_count;
      info.frames = scans.size();
      info.stamp = stamp;
      info.tracked = true;
      const Eigen::Vector3f t = output_pose.translation();
      info.x = t.x();
      info.y = t.y();
      info.z = t.z();
      progress(info, progress_user);
    }
  };

  for (std::size_t i = first; i < scans.size(); ++i) {
    {
      AsyncSolveResult solved;
      while (window->popResult(&solved)) emitWindow(solved);
    }

    if (cancel != nullptr && cancel->load(std::memory_order_relaxed)) {
      result.cancelled = true;
      break;
    }
    if (scans[i].first > end_stamp) {
      break;
    }
    LidarScan scan;
    if (!loadGreatLidarScan(scans[i].second, options.min_range, options.max_range, &scan, &error)) {
      jo::logWarnF("gio: scan %zu: %s", i, error.c_str());
      continue;
    }
    scan.stamp = scans[i].first;

    // ---- LVI point-line interval -----------------------------------------------------------
    // Propagate point-line matches through visual frames within the scan interval.
    visual_pending_matches.clear();
    bool have_visual_for_scan = false;
    if (lvi) {
      while (visual_cursor < visual_left.size() &&
             visual_left[visual_cursor].stamp <= scan.stamp + 1e-6) {
        const int right_index = visual_right_for[visual_cursor];
        if (right_index >= 0) {
          cv::Mat left_image;
          cv::Mat right_image;
          if (readFrame(conf, visual_left[visual_cursor], &left_image, &error) &&
              readFrame(conf, visual_right[static_cast<std::size_t>(right_index)], &right_image,
                        &error)) {
            cv::Mat left_gray;
            cv::Mat right_gray;
            if (left_image.channels() == 3) {
              cv::cvtColor(left_image, left_gray, cv::COLOR_BGR2GRAY);
            } else {
              left_gray = left_image;
            }
            if (right_image.channels() == 3) {
              cv::cvtColor(right_image, right_gray, cv::COLOR_BGR2GRAY);
            } else {
              right_gray = right_image;
            }
            EpipolarVoFrame visual_frame;
            ++visual_images_processed;
            if (visual_vo->process(left_gray, right_gray, nullptr, 0.0, &visual_frame) &&
                visual_frame.T_wc.allFinite() && !visual_frame.left_points.empty()) {
              latest_visual_stamp = visual_left[visual_cursor].stamp;
              have_latest_visual = true;
              ui_left_image = left_gray;
              ui_right_image = right_gray;
              ui_left_points = visual_frame.left_points;
              ui_right_points = visual_frame.right_points;
              std::vector<cv::Point2f> origins(visual_frame.left_points.size());
              std::vector<unsigned char> valid(visual_frame.left_points.size(), 0);
              const std::size_t paired =
                  std::min(visual_frame.prev_left_points.size(), visual_frame.left_points.size());
              for (std::size_t k = 0; k < paired; ++k) {
                const cv::Point2f& prev = visual_frame.prev_left_points[k];
                float best = 4.0f;  // squared, 2 px
                std::size_t best_j = visual_last_points.size();
                for (std::size_t j = 0; j < visual_last_points.size(); ++j) {
                  const float dx = visual_last_points[j].x - prev.x;
                  const float dy = visual_last_points[j].y - prev.y;
                  const float d2 = dx * dx + dy * dy;
                  if (d2 < best) {
                    best = d2;
                    best_j = j;
                  }
                }
                if (best_j < visual_last_points.size()) {
                  origins[k] = visual_origin_points[best_j];
                  valid[k] = visual_origin_valid[best_j];
                } else {
                  origins[k] = visual_frame.left_points[k];
                }
              }
              visual_last_points = visual_frame.left_points;
              visual_origin_points.swap(origins);
              visual_origin_valid.swap(valid);
            }
          }
        }
        ++visual_cursor;
      }
      if (have_latest_visual && latest_visual_stamp > last_window_visual_stamp + 1e-6 &&
          std::fabs(latest_visual_stamp - scan.stamp) <= 0.12) {
        have_visual_for_scan = true;
        {
          for (std::size_t k = 0;
               k < visual_last_points.size() && k < visual_origin_valid.size(); ++k) {
            if (visual_origin_valid[k]) {
              visual_pending_matches.emplace_back(
                  visual_origin_points[k].x, visual_origin_points[k].y,
                  visual_last_points[k].x, visual_last_points[k].y);
            }
          }
        }
        const std::size_t cap =
            static_cast<std::size_t>(std::max(20, conf.epipolar_vio_matches));
        if (visual_pending_matches.size() > cap) {
          const std::size_t stride =
              (visual_pending_matches.size() + cap - 1) / cap;
          std::vector<Eigen::Vector4d> capped;
          capped.reserve((visual_pending_matches.size() + stride - 1) / stride);
          for (std::size_t k = 0; k < visual_pending_matches.size(); k += stride) {
            capped.push_back(visual_pending_matches[k]);
          }
          visual_pending_matches.swap(capped);
        }
        if (visual_pending_matches.empty()) {
          ++visual_failures;
        }
      }
    }

    const GnssDdEpoch* gnss_epoch = nullptr;
    if (gnss) {
      auto lower = std::lower_bound(
          gnss_epochs.begin(), gnss_epochs.end(), scan.stamp,
          [](const GnssDdEpoch& epoch, double stamp) { return epoch.stamp < stamp; });
      if (lower != gnss_epochs.end() && std::fabs(lower->stamp - scan.stamp) <= 0.06) {
        gnss_epoch = &(*lower);
      }
      if (lower != gnss_epochs.begin()) {
        const GnssDdEpoch* previous = &(*(lower - 1));
        if (std::fabs(previous->stamp - scan.stamp) <= 0.06 &&
            (gnss_epoch == nullptr ||
             std::fabs(previous->stamp - scan.stamp) < std::fabs(gnss_epoch->stamp - scan.stamp))) {
          gnss_epoch = previous;
        }
      }
    }

    // ---- initial guess -----------------------------------------------------------------
    Sophus::SE3f guess = Sophus::SE3f();
    bool guess_is_imu = false;
    Eigen::Vector3f corrected_p = Eigen::Vector3f::Zero();
    double corrected_t = 0.0;
    if (inertial && state.ready) {
      // Preserve the corrected pose before propagating for the next guess.
      corrected_p = state.T_wb.translation();
      corrected_t = state.last_stamp;
      propagate(&state, scan.stamp);
      guess = state.T_wb * state.T_bl.inverse();
      guess_is_imu = true;
    } else if (have_last && have_prev) {
      guess = last_pose * (prev_pose.inverse() * last_pose);
    } else if (have_last) {
      guess = last_pose;
    }

    const auto t0 = std::chrono::steady_clock::now();
    Sophus::SE3f pose;
    LidarInsertStats stats;
    const bool ok = mapper.addScan(scan, guess, guess_is_imu, &pose, &stats);
    result.seconds_track +=
        std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count();
    ++result.frames;
    if (!ok) {
      ++failed;
      pose = guess;
    } else {
      ++registered;
    }
    result.keyframes = stats.voxels;

    // ---- the fixed-lag window -------------------------------------------------------------
    // Scan-to-map pose feeds the fixed-lag window.
    pose_publish = pose;
    bool window_sane = false;
    bool window_added_this_scan = false;
    std::size_t window_plane_count = 0;
    if (use_lidar_window && ok && (!backbone || gnss_epoch != nullptr)) {
      const double window_stamp = scan.stamp + window_time_shift;
      VioInput input;
      input.stamp = window_stamp;
      // VioWindow pose is the LiDAR sensor pose; R_bc/t_bc map to the body.
      Eigen::Matrix4d T_G = matrix4d(pose);
      if (inertial) {
        T_G.block<3, 3>(0, 0) = R_gv * T_G.block<3, 3>(0, 0);
        T_G.block<3, 1>(0, 3) = R_gv * T_G.block<3, 1>(0, 3);
      }
      input.T_wc = T_G;
      if (gnss && have_gnss_alignment && gnss_epoch != nullptr) {
        input.gnss_code = gnss_epoch->code;
        input.gnss_phase = gnss_epoch->phase;
      }
      if (backbone) {
        // Backbone uses the scan-to-map relative pose; GNSS DD is the absolute constraint.
        if (have_window_prev) {
          input.has_lidar_relative = true;
          input.lidar_relative = matrix4d(window_prev_pose.inverse() * pose);
          input.lidar_relative_trans_sigma = conf.lidar_window_relative_trans;
          input.lidar_relative_rot_sigma = conf.lidar_window_relative_rot_deg * kDegToRad;
        }
      } else if (lvi || persistent_lidar_run) {
        // Feed the scan point cloud in the body frame.
        const Eigen::Matrix4d T_bl_m = matrix4d(state.T_bl);
        const Eigen::Matrix3d R_lb = T_bl_m.block<3, 3>(0, 0).transpose();
        const Eigen::Vector3d t_lb = -R_lb * T_bl_m.block<3, 1>(0, 3);
        const std::size_t max_points = 300;
        const std::size_t stride =
            std::max<std::size_t>(1, (scan.points.size() + max_points - 1) / max_points);
        input.lidar_scan_body.reserve(std::min(max_points, scan.points.size()));
        input.lidar_scan_intensity.reserve(std::min(max_points, scan.points.size()));
        for (std::size_t k = 0; k < scan.points.size() && input.lidar_scan_body.size() < max_points;
             k += stride) {
          const Eigen::Vector3d p(scan.points[k].p.x(), scan.points[k].p.y(), scan.points[k].p.z());
          input.lidar_scan_body.push_back(R_lb * p + t_lb);
          input.lidar_scan_intensity.push_back(scan.points[k].intensity);
        }
      } else {
        // Point-to-plane factors from the mapper's correspondences.
        const std::vector<LidarPlanePoint>& plane_points = mapper.lastPlanePoints();
        input.lidar_points.reserve(plane_points.size());
        for (const LidarPlanePoint& p : plane_points) {
          VioLidarPlanePoint point;
          point.point = p.point.cast<double>();
          point.target = (R_gv * p.target.cast<double>());
          point.normal = p.normal.cast<double>();
          input.lidar_points.push_back(point);
        }
      }
      window_plane_count = input.lidar_points.size();
      if (lvi && have_window_prev && !visual_pending_matches.empty() &&
          i % static_cast<std::size_t>(std::max(1, conf.lvi_visual_keyframe)) == 0) {
        input.matches = visual_pending_matches;
        visual_factors += static_cast<int>(input.matches.size());
        ++visual_scans;
        if (i % 50 == 0) {
          jo::logInfoF("gio: lvi: scan %zu point-line matches %zu", i, input.matches.size());
        }
      }
      if (have_window_prev) {
        const double dt = window_stamp - window_prev_stamp;
        if (inertial && dt > 1e-6) {
          const double speed = (pose.translation() - window_prev_pose.translation()).norm() / dt;
          const double rate =
              (window_prev_pose.so3().inverse() * pose.so3()).log().norm() / dt;
          input.stationary = speed < 0.12 && rate < 0.03;
        }
      }
      if (!backbone && gnss && have_gnss_alignment) {
        Eigen::Vector3d ecef_antenna;
        if (gnss_track.interpolate(scan.stamp, &ecef_antenna)) {
          input.has_gnss_position = true;
          input.gnss_position_ecef = ecef_antenna;
        }
      }
      std::vector<VioImuSample> samples;
      if (inertial && have_window_prev && window_stamp > window_prev_stamp) {
        auto it = std::lower_bound(state.imu.begin(), state.imu.end(), window_prev_stamp,
                                   [](const ImuSample& sample, double stamp) {
                                     return sample.stamp < stamp;
                                   });
        for (; it != state.imu.end() && it->stamp <= window_stamp; ++it) {
          VioImuSample sample;
          sample.stamp = it->stamp;
          sample.accel = Eigen::Vector3d(it->accel.x, it->accel.y, it->accel.z);
          sample.gyro = Eigen::Vector3d(it->gyro.x, it->gyro.y, it->gyro.z);
          samples.push_back(sample);
        }
      }
      mapper_pose_by_scan[scan.stamp] = pose;
      window->addFrame(input, samples, false);
      const int solve_interval = std::max(1, conf.lidar_window_solve_interval);
      if (i % static_cast<std::size_t>(solve_interval) == 0) {
        window->solve({scan.stamp});
      }
      window_added_this_scan = true;
      ++window_updates;
      if (lvi && !visual_last_points.empty()) {
        // Start the next interval from this scan's visual frame.
        visual_origin_points = visual_last_points;
        visual_origin_valid.assign(visual_last_points.size(), 1);
        last_window_visual_stamp = latest_visual_stamp;
      }
      window_prev_pose = pose;
      window_prev_stamp = window_stamp;
      have_window_prev = true;
    }

    // Accumulate the mapper's registered local map points for cloud output and view.
    const std::vector<Eigen::Vector3f>& world_points = mapper.lastWorldPoints();
    const std::vector<float>& world_intensity = mapper.lastWorldIntensities();
    if (cloud) {
      for (std::size_t k = 0; k < world_points.size(); ++k) {
        cloud->add(world_points[k], k < world_intensity.size() ? world_intensity[k] : 0.0f);
      }
    }

    // Feed the inertial prediction state from the scan-to-map pose.
    if (inertial && state.ready) {
      const Sophus::SE3f T_wb = pose * state.T_bl;
      const double dt = scan.stamp - corrected_t;
      if (dt > 1e-6) {
        const Eigen::Vector3f v = (T_wb.translation() - corrected_p) / static_cast<float>(dt);
        if (v.allFinite()) {
          state.v_w = 0.5f * state.v_w + 0.5f * v;
        }
      }
      state.T_wb = T_wb;
      state.last_stamp = scan.stamp;
    }

    // 1 Hz trajectory/UI layer; use the newest window pose when fresh.
    {
      const bool window_fresh =
          publish_window && have_window_state &&
          scan.stamp - last_window_solution_stamp <= 1.5;
      const Sophus::SE3f output_pose = window_fresh ? pose_publish : pose;
      // Emit trajectory at roughly 1 Hz.
      if (scan.stamp - last_trajectory_stamp >= 0.9 - 1e-6) {
        emitTrajectory(scan.stamp, output_pose);
      }
    }

    prev_pose = last_pose;
    have_prev = have_last;
    last_pose = pose;
    have_last = true;
    last_scan = i;

    if (progress != nullptr) {
      {
        // Feed the local map view with the mapper's world points.
        for (std::size_t k = 0; k < world_points.size(); ++k) {
          view_points.emplace_back(world_points[k],
                                   k < world_intensity.size() ? world_intensity[k] : 0.0f);
        }
        while (view_points.size() > 600000) {
          view_points.pop_front();
        }
        if (since_view++ % 3 == 0) {
          const Eigen::Vector3f c = pose.translation();
          const std::size_t stride = std::max<std::size_t>(1, view_points.size() / kViewMaxPoints);
          view_xyz.clear();
          view_intensity.clear();
          std::size_t seen = 0;
          for (const auto& p : view_points) {
            if ((p.first - c).norm() > kViewRadius) {
              continue;
            }
            if ((seen++ % stride) != 0) {
              continue;
            }
            view_xyz.push_back(p.first.x());
            view_xyz.push_back(p.first.y());
            view_xyz.push_back(p.first.z());
            view_intensity.push_back(p.second);
          }
          ++view_generation;
        }
      }
      ProgressInfo info;
      info.frame = i;
      info.frames = scans.size();
      info.stamp = scan.stamp;
      const Eigen::Vector3f t = pose_publish.translation();
      info.tracked = false;
      info.x = t.x();
      info.y = t.y();
      info.z = t.z();
      info.cloud_xyz = view_xyz.empty() ? nullptr : view_xyz.data();
      info.cloud_intensity = view_intensity.empty() ? nullptr : view_intensity.data();
      info.cloud_count = view_intensity.size();
      info.cloud_generation = view_generation;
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
    }
    if (conf.debug_every > 0 && i % static_cast<std::size_t>(conf.debug_every) == 0) {
      const Eigen::Vector3f t = pose_publish.translation();
      jo::logInfoF(
          "gio: scan %5zu t %.3f  pose (%.2f, %.2f, %.2f)  points %d hit %d center %d near %d "
          "planes %d matched %d  d[<.5 %d <1 %d <2 %d big %d]  fitness %.3f  voxels %zu",
          i, scan.stamp, t.x(), t.y(), t.z(), stats.scan_points, stats.voxel_hit, stats.center_ok, stats.near, stats.planes,
          stats.matched, stats.d_05, stats.d_10, stats.d_20, stats.d_big, stats.fitness, stats.voxels);
      if (use_lidar_window) {
        if (have_window_state) {
          const double velocity = window_state.v_wb.norm();
          jo::logInfoF(
              "gio: lidar-window scan %5zu  frames %d  planes %zu  v %.2f m/s  bg (%.5f, %.5f, "
              "%.5f)  ba (%7.4f, %7.4f, %7.4f)  jump %.3f m",
              i, window->frames(), window_plane_count, velocity, window_state.bg.x(),
              window_state.bg.y(), window_state.bg.z(), window_state.ba.x(), window_state.ba.y(),
              window_state.ba.z(), (pose_publish.translation() - pose.translation()).norm());
        } else {
          jo::logInfoF("gio: lidar-window scan %5zu  no window state", i);
        }
      }
    }
  }

  while (!window->idle()) {
    std::this_thread::sleep_for(std::chrono::milliseconds(5));
    AsyncSolveResult solved;
    while (window->popResult(&solved)) emitWindow(solved);
  }
  {
    AsyncSolveResult solved;
    while (window->popResult(&solved)) emitWindow(solved);
  }

  if (cloud && !cloud->empty()) {
    std::string cloud_error;
    const std::string directory =
        cloudRunDirectory(repo_root, conf.cloud_dir, configStem(conf.path), &cloud_error);
    if (directory.empty()) {
      jo::logWarnF("cloud: %s", cloud_error.c_str());
    } else {
      CloudOutputInfo info;
      info.frame = "lidar_world";
      info.config = conf.path;
      info.mode = lvi ? "lvi" : (inertial ? "lidar-inertial" : "lidar");
      if (!writeCloudMap(directory, *cloud, info, &cloud_error)) {
        jo::logWarnF("cloud: %s", cloud_error.c_str());
      } else {
        jo::logInfoF("cloud: %zu point(s) -> %s/map.pcd", cloud->size(), directory.c_str());
      }
    }
  }

  // Add a final pose if the run ended between 1 Hz samples.
  if (have_last && scans[last_scan].first > last_trajectory_stamp + 1e-6) {
    const bool window_fresh =
        publish_window && have_window_state &&
        scans[last_scan].first - last_window_solution_stamp <= 1.5;
    emitTrajectory(scans[last_scan].first, window_fresh ? pose_publish : last_pose);
  }

  // ---- the trajectory --------------------------------------------------------------------
  {
    std::ofstream file(result.solution_path);
    if (!file) {
      result.error = "cannot write " + result.solution_path;
      return result;
    }
    file << std::fixed << std::setprecision(6);
    file << "# timestamp x y z qx qy qz qw\n";
    for (std::size_t k = 0; k < pose_stamp.size(); ++k) {
      const Eigen::Vector3f t = pose_wl[k].translation();
      const Eigen::Quaternionf q = pose_wl[k].unit_quaternion();
      file << pose_stamp[k] << " " << t.x() << " " << t.y() << " " << t.z() << " " << q.x() << " "
           << q.y() << " " << q.z() << " " << q.w() << "\n";
    }
    result.poses = pose_stamp.size();
  }
  result.wall_seconds =
      std::chrono::duration<double>(std::chrono::steady_clock::now() - started).count();
  result.ok = true;
  if (use_lidar_window) {
    jo::logInfoF("gio: lidar window: %d update(s), %d output fallback(s), %d marginalized, output %s",
                 window_updates, window_fallbacks, window->marginalizedFrames(),
                 publish_window ? "window" : "icp");
    if (lvi) {
      jo::logInfoF("gio: lvi: %d visual image(s), %d scan(s) with point-line matches, "
                   "%d point-line residual(s), %d failure(s)",
                   visual_images_processed, visual_scans, visual_factors, visual_failures);
    }
  }
  jo::logInfoF("gio: %zu scan(s), %d registered, %d failed, %zu pose(s), %.1f s wall", result.frames,
               registered, failed, result.poses, result.wall_seconds);
  (void)last_scan;
  return result;
}

}  // namespace gio
