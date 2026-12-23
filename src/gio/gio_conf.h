#pragma once

// Configuration for a run: inputs, settings and output paths.
// Format: `key = value` per line, `#` comments allowed.

#include <string>
#include <vector>

namespace gio {

/// Sensor mode for a run.
enum class Mode {
  kMono,           ///< one camera, no inertial
  kMonoInertial,   ///< one camera plus IMU
  kStereo,         ///< two cameras, no inertial
  kStereoInertial, ///< two cameras plus IMU
  kLidar,          ///< one LiDAR, point-to-plane scan-to-map
  kLidarInertial,  ///< one LiDAR plus IMU
  kEpipolarStereo,    ///< stereo point-to-line visual odometry
  kEpipolarStereoInertial,  ///< stereo point-to-line odometry with gyro rotation
  kEpipolarVio,       ///< epipolar visual front end with tight inertial window
  kGnss,              ///< pure GNSS DD fixes, no camera or IMU
  kGnssInertial,      ///< GNSS + IMU DD window, no camera
    /// GNSS + IMU backbone with epipolar front end.
  kGnssInertialEpipolar,
    /// LiDAR + IMU + DD with LiDAR relative-pose factors.
  kGnssInertialLidar,
    /// LiDAR + epipolar visual + IMU + DD.
  kGnssInertialLidarEpipolar,
  kLvi,               ///< LiDAR + epipolar visual + IMU fixed-lag window
};

/// The two-camera modes.
inline bool isStereoMode(Mode m) {
  return m == Mode::kStereo || m == Mode::kStereoInertial || m == Mode::kEpipolarStereo ||
         m == Mode::kEpipolarStereoInertial || m == Mode::kEpipolarVio ||
         m == Mode::kGnssInertialEpipolar || m == Mode::kGnssInertialLidarEpipolar;
}
inline bool isInertialMode(Mode m) {
  return m == Mode::kMonoInertial || m == Mode::kStereoInertial ||
         m == Mode::kEpipolarStereoInertial || m == Mode::kEpipolarVio ||
         m == Mode::kGnssInertial || m == Mode::kGnssInertialEpipolar ||
         m == Mode::kGnssInertialLidar || m == Mode::kGnssInertialLidarEpipolar ||
         m == Mode::kLvi;
}
inline bool isEpipolarMode(Mode m) {
  return m == Mode::kEpipolarStereo || m == Mode::kEpipolarStereoInertial ||
         m == Mode::kEpipolarVio;
}
inline bool isLidarMode(Mode m) { return m == Mode::kLidar || m == Mode::kLidarInertial; }
/// GNSS modes: no images, vocabulary or camera geometry.
inline bool isGnssMode(Mode m) {
  return m == Mode::kGnss || m == Mode::kGnssInertial || m == Mode::kGnssInertialEpipolar ||
         m == Mode::kGnssInertialLidar || m == Mode::kGnssInertialLidarEpipolar;
}
/// LVI mode.
inline bool isLviMode(Mode m) { return m == Mode::kLvi; }

/// Image source type.
enum class ImageSource {
  kImages,  ///< image directory or manifest
  kBag,     ///< a ROS1 bag topic
};

/// Inertial source type, independent of the image source.
enum class ImuSource {
  kNone,    ///< no inertial data; valid only with mono or stereo
  kBag,     ///< a ROS1 bag topic
  kFile,    ///< text file: `t,gx,gy,gz,ax,ay,az` per line
};

/// One camera: intrinsics, distortion and body-frame pose.
struct CameraConf {
    /// Camera model: `pinhole` or `kannala_brandt`.
  std::string model = "pinhole";
  double fx = 0.0;
  double fy = 0.0;
  double cx = 0.0;
  double cy = 0.0;
    /// Distortion coefficients: pinhole k1 k2 p1 p2 [k3]; Kannala-Brandt k1..k4.
  std::vector<double> distortion;
  int width = 0;
  int height = 0;
    /// Frame rate for non-inertial modes; 0 follows timestamps.
  double fps = 0.0;
    /// Camera pose in the body frame: translation (m) and 3x3 rotation.
  bool has_extrinsic = false;
  double t_bc[3] = {0.0, 0.0, 0.0};
  double r_bc[9] = {1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0};
    /// Optional rectification row for the stereo pair.
  bool has_rectification = false;
  double r_rect[9] = {1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0};
};

/// Inertial noise model and input units.
struct ImuConf {
    /// Units of the inertial input samples.
  /// Per-sample units are converted using `imu_frequency`.
  enum class AngularUnit { kRadPerSec, kDegPerSec, kRadPerSample, kDegPerSample };
  enum class AccelUnit { kMetresPerSec2, kG, kMetresPerSecPerSample, kGPerSample };
  AngularUnit angular_unit = AngularUnit::kRadPerSec;
  AccelUnit accel_unit = AccelUnit::kMetresPerSec2;
    /// True when either unit is per-sample.
  bool unitsArePerSample() const {
    return angular_unit == AngularUnit::kRadPerSample || angular_unit == AngularUnit::kDegPerSample ||
           accel_unit == AccelUnit::kMetresPerSecPerSample || accel_unit == AccelUnit::kGPerSample;
  }

    /// Seconds: `t_imu = t_cam + shift`.
  double time_shift = 0.0;
  double frequency = 0.0;
  double noise_gyro = 0.0;    ///< rad/s/sqrt(Hz)
  double noise_acc = 0.0;     ///< m/s^2/sqrt(Hz)
  double gyro_walk = 0.0;     ///< rad/s^2/sqrt(Hz)
  double acc_walk = 0.0;      ///< m/s^3/sqrt(Hz)
    /// Skip the initial acceleration-change check (`fastInit`).
  bool fast_init = false;
    /// Allow monocular-inertial relocalisation before IMU initialisation.
  bool relocalize_before_imu_init = false;

    /// Reset the map on failed local tracking before IMU initialisation.
  bool reset_map_if_imu_not_init = false;
    /// Minimum initial disparity in pixels (0 disables the gate).
  double min_initial_parallax = 8.0;

    /// Disparity statistic for `min_initial_parallax` (mean or median).
  enum class ParallaxStatistic { kMean, kMedian };
  ParallaxStatistic parallax_statistic = ParallaxStatistic::kMean;

    /// Matched-inlier minimum before IMU initialisation.
  int min_inliers_pre_init = 50;

    /// Whether a stationary stretch resets the active map.
  bool reset_if_not_enough_motion = true;

    /// Keep inserting keyframes while tracking is recently lost.
  bool insert_kfs_when_lost = false;

    /// Minimum keyframes before inertial initialisation solves (0 = default).
  int init_min_keyframes = 0;

    /// Use inertial factors in map optimisation.
  bool use_inertial_factors = true;

    /// Use inertial pose refinement once the map is IMU-initialised.
  bool inertial_pose_tracking = true;

    /// Estimate map scale in stereo-inertial initialisation.
  bool estimate_scale = false;

    /// Periodically refine scale and gyro bias on monocular maps.
  bool scale_refinement = false;
    /// Gravity magnitude, m/s^2; 0 uses the default.
  double gravity = 0.0;
};

/// Body attitude in the world frame, degrees, Z-Y-X order.
struct MountConf {
  bool has_rpy = false;
  double rpy_deg[3] = {0.0, 0.0, 0.0};
};

/// Complete configuration.
struct Conf {
    /// Decode frames on a separate thread (default off).
  bool prefetch_frames = false;

    /// Minimum frames between keyframes (0 = default).
  int keyframe_min_frames = 0;

    // ---- LiDAR ----
  /// Directory holding `timestamps.txt` and `data/`.
  std::string lidar_dir;
  float lidar_min_range = 1.0f;
  float lidar_max_range = 120.0f;
  float lidar_scan_voxel = 0.3f;
  float lidar_map_voxel = 0.5f;
  int lidar_max_iterations = 8;
  float lidar_huber = 0.2f;
    /// Dense LiDAR map output directory; empty disables it.
  std::string cloud_dir = "cloud";
    /// Optional prebuilt mapper map (PCD + JSON) for display and output.
  std::string display_map;
  float cloud_voxel = 1.0f;
  int cloud_max_points = 2000000;
    /// LiDAR pose in the body frame; unset means identity.
  bool has_lidar_extrinsic = false;
  double r_bl[9] = {1, 0, 0, 0, 1, 0, 0, 0, 1};
  double t_bl[3] = {0, 0, 0};

    /// Fixed-lag window size for LiDAR modes (0 or 1 = scan-to-map, >= 2 = window).
  int lidar_window = 0;
    /// LiDAR window output pose: `window` or `icp`.
  std::string lidar_window_output = "icp";
    /// Slide the LiDAR window with a Schur prior.
  bool lidar_window_marginalize = false;
    /// Solve the LiDAR window every Nth scan.
  int lidar_window_solve_interval = 1;
    /// LVI: use the persistent Traj-LO map instead of rebuilding it.
  bool lidar_window_persistent = false;
    /// Anchor the oldest pose to scan-to-map; all frames when set.
  bool lidar_window_anchor = true;
  bool lidar_window_anchor_all = true;
    /// Hold IMU biases constant instead of estimating them.
  bool lidar_window_fix_biases = false;
  int lvi_visual_keyframe = 3;
    /// Per-frame scan-to-map anchor sigmas (m, deg).
  double lidar_window_prior_trans = 0.05;
  double lidar_window_prior_rot_deg = 0.5;
    /// Relative scan-to-map pose factor sigmas (m, deg).
  double lidar_window_relative_trans = 0.05;
  double lidar_window_relative_rot_deg = 0.5;
    /// Point-to-plane factor: correspondence cap and residual sigma (m).
  int lidar_window_points = 120;
  double lidar_window_point_sigma = 0.10;
    /// LVI: sigmas of the VO LiDAR-relative pose factor.
  double lvi_visual_trans_sigma = 0.05;
  double lvi_visual_rot_deg = 0.5;
  double lvi_visual_huber = 3.0;

    /// Accumulated motion (s) before first and second inertial alignment.
  double first_alignment_seconds = 5.0;
  double second_alignment_seconds = 15.0;

  std::string name;
  std::string description;
  std::string path;   ///< source file path

  Mode mode = Mode::kMonoInertial;

    // ---- input ----
  ImageSource image_source = ImageSource::kImages;
    /// Image source: directory or manifest.
  std::string images;
  std::string images_dir;        ///< image directory
    /// Manifest of `<stamp_seconds> <image path>` lines.
  std::string images_manifest;
    /// Right camera source; defaults to `cam1` beside `cam0`.
  std::string images_right_dir;
  std::string images_right;
  std::string images_manifest_right;
    // kBag:
  std::string bag;
  std::string bag_image_topic;     ///< left camera (or only camera)
  std::string bag_image_topic_right;
  int bag_start = 0;
  int bag_frames = 0;              ///< 0 = all frames

    // ---- the inertial input ----
  ImuSource imu_source = ImuSource::kNone;
  std::string imu_bag;
  std::string imu_topic;
  std::string imu_file;

    // ---- camera ----
  std::string vocabulary;
  std::string settings_out;        ///< ORB-SLAM3 settings output path; empty = temp
  CameraConf camera;               ///< left / only camera
  CameraConf camera_right;         ///< right camera for stereo modes
    /// Stereo baseline (m); alias for the `T_c1_c2` x-translation.
  bool has_baseline = false;
  double baseline = 0.0;

  ImuConf imu;
  MountConf mounting;

    // ---- the run ----
  int features = 1500;             ///< ORB features per frame
  float scale_factor = 1.2f;
  int levels = 8;
  int ini_th_fast = 20;
  int min_th_fast = 7;
    /// Seconds to run; 0 runs the whole sequence.
  double duration = 0.0;
    /// First frame index to use.
  /// Epipolar feature cap and worker-thread count (0 = all cores).
  int epipolar_features = 1600;
  bool epipolar_pointline_mask = false;
  int epipolar_threads = 0;
    /// When the window adjustment runs: `auto`, `on` or `off`.
  std::string epipolar_window = "auto";
    /// Window length in frames (>= 3).
  int epipolar_window_frames = 3;
    /// Tight VIO slide mode: `partial` or `full`.
  std::string epipolar_vio_slide = "partial";
    /// Trajectory output: `vio` (window pose) or `vo` (VO pose).
  std::string epipolar_vio_output = "vio";
    /// Gyro rotation blend weight into VO rotation (0..1).
  double epipolar_imu_weight = 0.5;
    /// Decode image pairs on a producer thread (default off).
  bool epipolar_prefetch = false;
    /// Tight VIO window length in frames for `epipolar-vio`.
  int epipolar_vio_window = 6;
    /// Enable high-rate VI window (10 Hz states, solved at 1 Hz).
  bool epipolar_vio_high_rate = false;
  int epipolar_vio_high_rate_frames = 45;
    /// Cap on point-line matches per interval in the tight window.
  int epipolar_vio_matches = 100;
  int epipolar_vio_visual_keyframe = 3;
    /// VIO state weights: VO pose anchor, visual sigma and bias prior.
  double epipolar_vio_vo_prior_trans = 0.05;     ///< metres
  double epipolar_vio_vo_prior_rot_deg = 0.5;    ///< degrees
  double epipolar_vio_visual_sigma = 1.0;
  double epipolar_vio_visual_huber = 0.0;
  double epipolar_vio_bias_sigma = 0.1;
    /// Hold IMU biases constant in the epipolar VIO window.
  bool epipolar_vio_fix_biases = false;
    /// Slide the window with a Schur prior; off drops the oldest frame.
  bool epipolar_vio_marginalize = false;
    /// Warm-up distance (m) before applying the Schur prior.
  bool epipolar_vio_warmup_moving = false;
  double epipolar_vio_warmup_distance = 2.0;
    /// Anchor plain window: oldest pose plus VO pose priors.
  bool epipolar_vio_vo_anchor = false;
    /// Mean flow (px) below which a frame is treated as parked.
  double epipolar_stationary_flow = 0.10;
    /// Keyframe-PnP NCC radius (px) and feature cap (0 = all).
  int epipolar_pnp_radius = 10;
  int epipolar_pnp_features = 600;
    /// Maximum stereo depth (m) for keyframe points in the PnP.
  double epipolar_pnp_max_depth = 80.0;
    /// Motion or rotation threshold for refreshing the PnP reference (0 = every frame).
  double epipolar_keyframe_distance = 0.5;
  double epipolar_keyframe_degrees = 4.0;

    /// Enable double-difference GNSS factors in the window.
  bool gnss_dd = false;
    /// Select DD measurements: code, phase or both.
  bool gnss_code = true;
  bool gnss_phase = true;
  std::string gnss_rover;
  std::string gnss_base;
  std::string gnss_nav;
  std::string gnss_truth;
  double gnss_base_ecef[3] = {-2267750.1464, 5009154.5069, 3221294.3799};
  double gnss_lever[3] = {0.0, 0.0, 0.0};
    /// GNSS constellations for DD preparation and ambiguity solving.
  std::string gnss_systems = "GEC";
    /// DD pseudorange and carrier zenith sigmas (m).
  double gnss_code_sigma = 0.6;
  double gnss_phase_sigma = 0.05;
    /// Carrier zenith sigma for the GNSS ambiguity filter.
  double gnss_ambiguity_phase_sigma = 0.03;
    /// Geometry-free carrier-phase slip threshold (m).
  double gnss_gf_slip = 0.05;
    /// Huber threshold for DD pseudorange residuals (metres).
  double gnss_code_huber = 3.0;
    /// Information multiplier for GNSS code and phase factors.
  double gnss_weight = 1.0;
    /// RTK antenna-position factor sigma (m); 0 disables it.
  double gnss_position_sigma = 0.0;
  /// Rotation sigma (degrees) of the free-oldest GNSS gauge prior.
  double gnss_gauge_rot_deg = 2.0;
    /// Yaw-only prior sigma (degrees); 0 disables it.
  double gnss_yaw_sigma_deg = 0.0;
    /// Carrier-phase arc reset threshold (m).
  double gnss_phase_slip = 0.5;
    /// Code-DD outlier gate at the reference antenna (m); 0 disables it.
  double gnss_code_outlier = 0.0;
    /// Carry float ambiguities between window slides.
  bool gnss_float_ambiguity = false;
    /// Apply RINEX base antenna DELTA H/E/N to the base ARP.
  bool gnss_base_antenna_delta = false;
  double gnss_ambiguity_prior = 1.0;
    /// Window GNSS innovation gates (m); zero uses route defaults.
  double gnss_phase_gate = 0.0;
  double gnss_phase_post_gate = 0.0;
  double gnss_code_max_innovation = 0.0;
    /// GNSS epoch start/end selection; 0 uses defaults.
  double gnss_start_time = 0.0;
  double gnss_end_time = 0.0;
    /// Frames retained by the GNSS+IMU fixed-lag window.
  int gnss_window = 8;
    /// Window length (epochs) of the GNSS-only initialisation pass.
  int gnss_init_window = 8;
    /// GI marginalization window with Schur prior for dropped epochs.
  bool gnss_gi_marginalize = false;
    /// Number of 1 Hz states in the GI marginalization window.
  int gnss_gi_frames = 8;
    /// Hold biases in the GI-style initializer for 4 s routes.
  bool gnss_gi_init_fix_biases = false;
    /// Run the GI-equivalent smoothed GNSS+IMU initializer before 4 s routes.
  bool gnss_gi_init = true;
    /// Run the GI smoother in a worker thread and stream positions per epoch.
  bool gnss_gi_streaming = true;
    /// GI initializer options matching the GI route.
  double gnss_gi_init_imu_time_shift = 0.0;
  double gnss_gi_init_code_huber = -1.0;
  double gnss_gi_init_weight = -1.0;
  double gnss_gi_init_phase_sigma = -1.0;
    /// GIL: local 10 Hz LiDAR BA per second with a relative-pose factor.
  bool lidar_local_ba = false;
    /// GIL: 4 s high-rate LiDAR window with DD, IMU and point-plane factors.
  bool gnss_lidar_4s_window = false;
    /// Number of high-rate frames in the 4 s window (45 default).
  int gnss_lidar_4s_frames = 45;
    /// Use mapper scan-to-map point-plane rows instead of rebuilding the map.
  bool gnss_lidar_4s_mapper_points = false;
    /// Rebuild the local point-plane map from optimized window/keyframe poses each solve (scheme A).
  bool gnss_lidar_4s_rebuild_map = true;
    /// Per-image cap on 20 Hz epipolar matches in the 4 s GVLI window.
  int gnss_lidar_4s_visual_matches = 100;
    /// Add visual point-line factors every Nth 10 Hz scan state.
  int gnss_lidar_4s_visual_keyframe = 1;
    /// Add every Nth 10 Hz scan as a VioWindow state.
  int gnss_lidar_4s_scan_keyframe = 1;
    /// Use Gauss-Newton instead of Levenberg-Marquardt for the 4 s window.
  bool gnss_lidar_4s_gauss_newton = false;
    /// Solver iterations per GVIL epoch.
  int gnss_lidar_4s_solver_iterations = 5;
    /// GVI high-rate visual window: 10 Hz states with 20 Hz matches and DD.
  bool gnss_visual_4s_window = false;
    /// Add visual point-line factors every Nth 10 Hz image state.
  int gnss_visual_4s_visual_keyframe = 3;
  bool gnss_visual_4s_gauss_newton = true;
  int gnss_visual_4s_solver_iterations = 5;
    /// Number of 10 Hz image states in the visual high-rate window.
  int gnss_visual_4s_frames = 45;
    /// Per-image cap on 20 Hz point-line matches.
  int gnss_visual_4s_matches = 100;
    /// Velocity prior sigma (m/s) from the GNSS-only trajectory; 0 disables.
  double gnss_4s_velocity_prior_sigma = 0.10;
    /// IMU preintegration noise-scale factors (rotation, velocity, position).
  double gnss_4s_imu_rotation_scale = 199.0;
  double gnss_4s_imu_velocity_scale = 500.0;
  double gnss_4s_imu_position_scale = 765.0;
    /// Leave the oldest pose free with a weak gauge prior.
  bool gnss_4s_free_oldest = false;
    /// Diagnostic: compare 0.1 s IMU preintegration with mapper motion, then exit.
  bool imu_probe = false;
    /// Constant IMU scale for the high-rate 4 s window (1 = raw).
  double imu_gyro_scale = 1.0;
  double imu_accel_scale = 1.0;
    /// Include IMU preintegration in the local LiDAR BA.
  bool lidar_local_imu = false;
    /// GIE/GVLI: local 20 Hz point-line BA per second with a relative factor.
  bool visual_local_ba = false;
    /// Hold IMU biases at zero.
  bool gnss_fix_biases = false;

  int start_frame = 0;
    /// Frames between per-frame diagnostic log lines.
  int debug_every = 200;
    /// Viewer flag (unused).
  bool viewer = false;
  bool save_map = false;

    // ---- output ----
  /// Trajectory output path.
  std::string solution;
    /// Diagnostics log output path.
  std::string log_path;

  std::vector<std::string> warnings;      ///< keys with parse errors or unknown keys
  std::vector<std::string> unknown_keys;

    /// Resolve the solution path from the configuration stem.
  std::string resolvedSolution(const std::string& repo_root) const;
};

/// Read a configuration; returns false and fills `error` on failure.
bool loadConf(const std::string& path, Conf* out, std::string* error);

/// Human-readable description lines for the configuration.
std::vector<std::string> describeConf(const Conf& conf);

/// Mode name for logs and file names.
const char* modeName(Mode mode);

/// Repository root derived from the executable path.
std::string repoRootFrom(const std::string& executable_path);

}  // namespace gio
