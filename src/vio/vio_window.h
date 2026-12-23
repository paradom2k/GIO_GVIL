// Tightly-coupled VIO window with ORB-SLAM3 IMU preintegration, inertial edges and point-line edges.
// States are per-frame body pose, velocity and biases; gravity is fixed to world -z.
#pragma once

#include <array>
#include <deque>
#include <map>
#include <memory>
#include <vector>

#include <Eigen/Core>
#include <Eigen/Geometry>

#include "G2oTypes.h"
#include "ImuTypes.h"
#include "MarginalizationPrior.h"
#include "vio/vio_gnss_edge.h"

namespace gio {

struct VioImuSample {
  double stamp = 0.0;
  Eigen::Vector3d accel = Eigen::Vector3d::Zero();
  Eigen::Vector3d gyro = Eigen::Vector3d::Zero();
};

/// One point-to-plane residual: source point and normal in the sensor frame, target in the window
/// world.
struct VioLidarPlanePoint {
  EIGEN_MAKE_ALIGNED_OPERATOR_NEW
  Eigen::Vector3d point = Eigen::Vector3d::Zero();
  Eigen::Vector3d target = Eigen::Vector3d::Zero();
  Eigen::Vector3d normal = Eigen::Vector3d::UnitZ();
};

struct VioOptions {
  int window = 8;
  Eigen::Matrix3d K = Eigen::Matrix3d::Identity();
  /// Camera-to-body transform.
  Eigen::Matrix3d R_bc = Eigen::Matrix3d::Identity();
  Eigen::Vector3d t_bc = Eigen::Vector3d::Zero();
  double bf = 0.0;
  ORB_SLAM3::IMU::Calib calib;
  Eigen::Vector3d initial_bg = Eigen::Vector3d::Zero();
  Eigen::Vector3d initial_ba = Eigen::Vector3d::Zero();
  /// Use `initial_velocity` for the first frame's world velocity instead of differentiating the first
  /// two poses.
  bool use_initial_velocity = false;
  Eigen::Vector3d initial_velocity = Eigen::Vector3d::Zero();
  double visual_sigma = 1.0;
  /// Huber threshold in pixels; <= 0 uses 1.345 * visual_sigma.
  double visual_huber_delta = 0.0;
  double bias_prior_sigma = 0.1;
  /// Partial marginalization: retained factors are re-evaluated, the oldest pose is fixed at its VO
  /// pose, and the dropped frame's velocity/biases are carried as a 15-state Schur prior.
  bool marginalize = false;
  /// Anchor the oldest pose at the supplied absolute pose and add every frame's absolute prior,
  /// without building a Schur prior.
  bool vo_anchor = false;
  /// Full slide: after the first transition, replace all retained factors with the dense Schur prior
  /// and solve only the newest interval.  Requires the VO anchor.
  bool full_slide = false;
  /// Warm-up for the Schur prior: run the plain full-window solve until the window has moved
  /// `marginalize_warmup_distance` metres.  `warmup_moving_start` also covers a moving start.
  bool warmup_moving_start = false;
  double marginalize_warmup_distance = 2.0;
  /// Per-frame VO absolute-pose prior used by the marginalization path.
  double vo_prior_trans_sigma = 0.05;
  double vo_prior_rot_sigma = 0.00872664626;
  /// Whether `vo_anchor`/`marginalize` also adds the per-frame pose prior; false leaves only the
  /// oldest pose fixed.
  bool anchor_per_frame = true;
  /// Hold the gyro/accel biases at their initial values.
  bool fix_biases = false;
  /// Carry the dropped frame's velocity and biases as a short-horizon prior on the new oldest frame.
  bool carry_slide_velocity_bias_prior = false;
  double slide_velocity_sigma = 1.0;   // m/s
  double slide_bg_sigma = 0.01;        // rad/s
  double slide_ba_sigma = 0.1;         // m/s^2
  double slide_bias_prior_sigma = 0.1; // unused
  /// Visual-only fixed-lag window: no IMU or inertial edges; per-frame VO poses are the absolute
  /// anchor and velocity/bias states are held by priors.
  bool visual_only = false;
  /// LiDAR mode: use the scan-to-map relative pose factor instead of point-line residuals.
  /// `R_bc`/`t_bc` are then the body<-LiDAR extrinsic T_bl.
  bool lidar = false;
  /// LVI: add point-line residuals in LiDAR mode.  `T_sc` (camera <- LiDAR) converts the LiDAR-pose
  /// states to camera poses.
  bool lvi_visual = false;
  Eigen::Matrix4d T_sc = Eigen::Matrix4d::Identity();
  /// Default sigmas (radians, metres) of the LiDAR relative-pose factor.
  double lidar_relative_rot_sigma = 0.00872664626;  // 0.5 deg
  double lidar_relative_trans_sigma = 0.05;         // m
  /// Interpret `VioInput::lidar_relative` in the body frame.
  bool lidar_relative_body = false;
  /// Interpret `VioInput::lidar_points` in the body frame.
  bool lidar_plane_body = false;
  /// Rebuild the point-to-plane map from the current window poses each solve and add its residuals
  /// for every retained frame.
  bool joint_lidar_map = false;
  /// Persistent keyframe map: a scan is inserted once when it leaves the window, and retained scans
  /// are matched against that map.
  bool joint_lidar_persistent = false;
  /// Rebuildable local map: recent keyframe scans are re-projected with their optimized poses on
  /// every solve and point-to-plane correspondences are re-associated.
  bool joint_lidar_rebuild = false;
  int joint_lidar_rebuild_keyframes = 30;
  double joint_lidar_keyframe_distance = 0.5;   ///< m between inserted map keyframes
  double joint_lidar_keyframe_degrees = 3.0;    ///< deg between inserted map keyframes
  int joint_lidar_map_cap = 300000;             ///< prune when 80% of this count is reached
  double joint_lidar_map_radius = 250.0;        ///< keep map voxels within this distance of the keyframe
  double joint_lidar_voxel = 0.5;
  int joint_lidar_max_points = 300;
  double joint_lidar_sigma = 0.10;
  double joint_lidar_huber_delta = 3.0;
  /// LM iterations of the main solve.
  int solver_iterations = 8;
  /// Use Gauss-Newton for the batch solve instead of Levenberg-Marquardt.
  bool solver_gauss_newton = false;
  /// Add a soft prior on the newest biases at every high-rate solve; the sigma grows with the number
  /// of marginalized frames.
  bool high_rate_bias_prior = false;
  double bias_prior_decay = 0.0;
  /// Assemble the dense 15n x 15n Hessian and compute the reported state covariance.
  bool compute_covariance = true;
  /// Cap on the marginalization prior's information eigenvalues (0 = off).
  double prior_max_information = 0.0;
  /// Diagnostic trace of per-factor residual counts and the free-Hessian spectrum.
  bool debug_residuals = false;
  /// Scale applied to every inertial factor's 9x9 information.
  double imu_information_scale = 1.0;
  /// Huber delta for the inertial residual in whitened units; <=0 disables it.
  double imu_huber_delta = 4.112;
  /// Per-block noise multipliers for the inertial factor; >1 inflates the covariance.
  double imu_rotation_noise_scale = 1.0;
  double imu_velocity_noise_scale = 1.0;
  double imu_position_noise_scale = 1.0;
  /// Online per-axis gyro/accel scale states shared by all inertial factors.
  bool imu_scale_states = false;
  Eigen::Vector3d initial_gyro_scale = Eigen::Vector3d::Ones();
  Eigen::Vector3d initial_accel_scale = Eigen::Vector3d::Ones();
  double imu_scale_prior_sigma = 0.1;
  bool imu_scale_fixed = false;
  /// Allow the high-rate full-slide marginalization to retain more than 8 frames.
  bool allow_large_marginalize_window = false;
  /// Block Schur for the high-rate window: marginalize the dropped 1 s group plus one boundary frame
  /// into a 15-state prior on that boundary.
  bool high_rate_block_schur = false;
  /// Minimum preintegration dt for inertial and bias random-walk edges; shorter intervals are skipped.
  double min_imu_dt = 0.0;
  /// Huber threshold of the LiDAR relative factor in whitened residual units.
  double lidar_huber_delta = 3.0;
  /// Enable double-difference GNSS factors on the body pose.  `T_ECEF_G` maps the local world to ECEF
  /// and `gnss_lever` is the body-frame antenna offset.
  bool gnss = false;
  Eigen::Matrix4d T_ECEF_G = Eigen::Matrix4d::Identity();
  Eigen::Vector3d gnss_lever = Eigen::Vector3d::Zero();
  /// Multiplier on the information of every GNSS code/phase edge.
  double gnss_weight = 1.0;
  /// Huber threshold of the DD code factor in metres of the unwhitened residual.
  double gnss_code_huber_delta = 3.0;
  /// Sigma of the absolute ECEF antenna-position factor in metres; a non-positive value disables it.
  double gnss_position_sigma = 0.0;
  /// Yaw-only prior sigma in the local gravity-aligned world (radians); 0 disables it.
  double gnss_yaw_sigma = 0.0;
  /// Fix the oldest pose as the window gauge outside GNSS mode; in GNSS mode the oldest pose is left
  /// free.
  bool fix_oldest = true;
  /// Fix the oldest pose only while that frame is stationary; the fix is released once it moves.
  bool fix_oldest_stationary = false;
  /// Weak gauge prior on the oldest pose in GNSS mode, referenced to that frame's VO/LiDAR pose;
  /// removes the translation null space.
  double gnss_gauge_trans_sigma = 10.0;
  double gnss_gauge_rot_sigma = 0.035;  // 2 degrees
  /// Pre-fit phase innovation gate in metres before phase factors are added.
  double gnss_phase_gate = 5.0;
  /// Max innovation for DD pseudorange factors in metres; larger code residuals are rejected.
  double gnss_code_max_innovation = 30.0;
  /// Post-fit phase gate in metres; 0 means max(0.15 m, 6 sigma).
  double gnss_phase_post_gate = 0.0;
  /// Expose per-satellite/frequency ambiguity states as float vertices anchored to the batch
  /// ambiguity instead of holding it fixed.
  bool gnss_float_ambiguity = false;
  /// Prior sigma of a float ambiguity vertex in metres.
  double gnss_ambiguity_prior_sigma = 1.0;
  /// Point-to-plane residual sigma in metres; a frame with `VioInput::lidar_points` uses these unary
  /// factors instead of the relative-pose factor.
  double lidar_point_sigma = 0.10;
  double lidar_point_huber_delta = 3.0;
  /// LVI: visual odometry relative pose between consecutive LiDAR scans, added alongside LiDAR factors;
  /// rotation radians, translation metres.
  double visual_relative_rot_sigma = 0.00872664626;  // 0.5 deg
  double visual_relative_trans_sigma = 0.05;         // m
  double visual_relative_huber_delta = 3.0;
};

/// One 20 Hz image match set in the 10 Hz state interval closing at the carrying scan.
/// `prev_in_previous_interval` selects the 3-vertex edge instead of the 2-vertex edge.
struct VioVisualInterp {
  std::vector<Eigen::Vector4d> matches;
  double prev_ratio = 0.0;
  double curr_ratio = 1.0;
  bool prev_in_previous_interval = false;
};

struct VioInput {
  double stamp = 0.0;
  /// Camera-to-world pose in the VIO (gravity-aligned) world.
  Eigen::Matrix4d T_wc = Eigen::Matrix4d::Identity();
  /// Matches to the previous frame: prev_u, prev_v, cur_u, cur_v.
  std::vector<Eigen::Vector4d> matches;
  /// 20 Hz image observations interpolated within this frame's interval.
  std::vector<VioVisualInterp> visual_interp;
  /// Front-end stationary flag; adds a zero-velocity prior on this frame.
  bool stationary = false;
  bool disable_regular_imu = false;
  bool auxiliary_state_prior = false;
  bool is_epoch_state = false;
  double epoch_start_stamp = 0.0;
  std::vector<VioImuSample> epoch_imu_samples;
  /// Optional joint velocity + accelerometer-bias prior.
  bool has_velocity_bias_prior = false;
  Eigen::Matrix<double, 6, 1> velocity_bias_prior = Eigen::Matrix<double, 6, 1>::Zero();
  Eigen::Matrix<double, 6, 6> velocity_bias_information = Eigen::Matrix<double, 6, 6>::Zero();
  /// LiDAR mode: scan-to-map relative sensor pose, T_lidar_prev^-1 * T_lidar_cur.
  bool has_lidar_relative = false;
  Eigen::Matrix4d lidar_relative = Eigen::Matrix4d::Identity();
  /// Per-interval sigmas; non-positive means "use VioOptions::lidar_relative_*_sigma".
  double lidar_relative_trans_sigma = 0.0;
  double lidar_relative_rot_sigma = 0.0;
  /// Scan-to-map point-to-plane residuals for this frame.
  std::vector<VioLidarPlanePoint> lidar_points;
  /// Scan points in the body frame for `joint_lidar_map`.
  std::vector<Eigen::Vector3d> lidar_scan_body;
  /// One intensity per `lidar_scan_body` point.
  std::vector<float> lidar_scan_intensity;
  /// LVI: visual-odometry sensor-relative pose over this interval, T_lidar_prev^-1 * T_lidar_cur.
  bool has_visual_relative = false;
  Eigen::Matrix4d visual_relative = Eigen::Matrix4d::Identity();
  double visual_relative_trans_sigma = 0.0;
  double visual_relative_rot_sigma = 0.0;
  /// Double-difference GNSS measurements for this frame.
  std::vector<VioGnssCode> gnss_code;
  std::vector<VioGnssPhase> gnss_phase;
  /// GNSS epochs inside (previous frame, this frame], attached to the two bracketing poses.
  std::vector<VioInterpGnss> gnss_interp;
  /// Absolute ECEF antenna position for this frame.
  bool has_gnss_position = false;
  Eigen::Vector3d gnss_position_ecef = Eigen::Vector3d::Zero();
};

struct VioState {
  bool valid = false;
  Eigen::Matrix4d T_wc = Eigen::Matrix4d::Identity();
  Eigen::Vector3d v_wb = Eigen::Vector3d::Zero();
  Eigen::Vector3d bg = Eigen::Vector3d::Zero();
  Eigen::Vector3d ba = Eigen::Vector3d::Zero();
  Eigen::Matrix<double, 6, 6> pose_cov = Eigen::Matrix<double, 6, 6>::Zero();
  Eigen::Matrix3d vel_cov = Eigen::Matrix3d::Zero();
  Eigen::Matrix3d bg_cov = Eigen::Matrix3d::Zero();
  Eigen::Matrix3d ba_cov = Eigen::Matrix3d::Zero();
  /// Full 15-state marginal covariance (pose, velocity, bg, ba).
  Eigen::Matrix<double, 15, 15> state_cov = Eigen::Matrix<double, 15, 15>::Zero();
  /// Factor counts of the last solve.
  int lidar_relative_edges = 0;
  int lidar_map_edges = 0;
};

class VioWindow {
 public:
  explicit VioWindow(const VioOptions& options);

  /// Add one camera frame; `imu` are the samples between the previous frame's stamp and this one.
  /// `run_solver=false` buffers the frame for a later solve().
  void addFrame(const VioInput& input, const std::vector<VioImuSample>& imu,
                bool run_solver = true);
  /// Solve the current buffered window and refresh state().
  void solve() { optimise(); }

  const VioState& state() const { return state_; }
  /// Interpolated solved states for the newest frame's `VioInput::gnss_interp` entries, in the same
  /// order, using the same vertices and ratio as the DD edges.
  const std::vector<VioState>& solvedInterpolatedStates() const { return solved_interp_states_; }
  /// Solved body pose of every retained frame, keyed by stamp, in the window's world frame.
  const std::vector<std::pair<double, Eigen::Matrix4d>>& solvedFramePoses() const {
    return solved_frame_poses_;
  }
  /// Body state at a fraction `ratio` of the last interval (0 = previous frame, 1 = newest).
  bool interpolatedState(double ratio, VioState* out) const;
  /// Set the local-world-to-ECEF transform used by the GNSS factors.
  void setWorldToEcef(const Eigen::Matrix4d& T_ECEF_G) { options_.T_ECEF_G = T_ECEF_G; }
  int frames() const { return static_cast<int>(frames_.size()); }
  bool hasPrior() const { return has_prior_; }
  /// Frames that have left the window through the Schur prior.
  int marginalizedFrames() const { return marginalized_frames_; }
  /// Joint trajectory map from the last solve: retained frames' scan points in the window world,
  /// with LiDAR intensity.
  void jointMapSnapshot(std::vector<float>* xyz, std::vector<float>* intensity) const {
    if (xyz != nullptr) *xyz = joint_map_xyz_;
    if (intensity != nullptr) *intensity = joint_map_intensity_;
  }
  /// Points of the persistent voxel map (world xyz + intensity in w); empty when disabled.
  void persistentMapSnapshot(std::vector<Eigen::Vector4d>* points) const {
    if (points == nullptr) return;
    points->clear();
    points->reserve(persistent_lidar_points_);
    for (const auto& bucket : persistent_lidar_map_) {
      for (const Eigen::Vector4d& point : bucket.second) points->push_back(point);
    }
  }
  /// Dimension of the current prior (0 when the window has not slid yet).
  int priorDimension() const { return has_prior_ ? prior_.dimension() : 0; }
  /// Smallest eigenvalue of the last prior.
  double priorMinEigenvalue() const { return prior_min_eigenvalue_; }

 private:
  struct Frame {
    int serial = 0;  ///< stable frame identifier
    double stamp = 0.0;
    ORB_SLAM3::ImuCamPose pose;      ///< current estimate
    /// The branch's supplied absolute pose, used by the generic absolute prior.
    ORB_SLAM3::ImuCamPose vo_pose;
    /// First estimate of every state when the frame entered the window, used for first-estimate
    /// Jacobians in full-slide marginalization.
    ORB_SLAM3::ImuCamPose first_pose;
    Eigen::Vector3d first_v = Eigen::Vector3d::Zero();
    Eigen::Vector3d first_bg = Eigen::Vector3d::Zero();
    Eigen::Vector3d first_ba = Eigen::Vector3d::Zero();
    Eigen::Vector3d v = Eigen::Vector3d::Zero();
    Eigen::Vector3d bg = Eigen::Vector3d::Zero();
    Eigen::Vector3d ba = Eigen::Vector3d::Zero();
    std::shared_ptr<ORB_SLAM3::IMU::Preintegrated> pre;  // from the previous frame
    std::vector<Eigen::Vector4d> matches;     // to the previous frame
    std::vector<VioVisualInterp> visual_interp;
    bool stationary = false;                  // front-end stationary flag (zero-velocity prior)
    bool disable_regular_imu = false;
    bool auxiliary_state_prior = false;
    bool is_epoch_state = false;
    double epoch_start_stamp = 0.0;
    std::shared_ptr<ORB_SLAM3::IMU::Preintegrated> epoch_pre;
    int epoch_prev_serial = -1;
    bool has_velocity_bias_prior = false;
    Eigen::Matrix<double, 6, 1> velocity_bias_prior = Eigen::Matrix<double, 6, 1>::Zero();
    Eigen::Matrix<double, 6, 6> velocity_bias_information = Eigen::Matrix<double, 6, 6>::Zero();
    bool has_lidar_relative = false;
    Eigen::Matrix4d lidar_relative = Eigen::Matrix4d::Identity();
    double lidar_relative_trans_sigma = 0.0;
    double lidar_relative_rot_sigma = 0.0;
    std::vector<VioLidarPlanePoint> lidar_points;
    std::vector<Eigen::Vector3d> lidar_scan_body;
    std::vector<float> lidar_scan_intensity;
    bool has_visual_relative = false;
    Eigen::Matrix4d visual_relative = Eigen::Matrix4d::Identity();
    double visual_relative_trans_sigma = 0.0;
    double visual_relative_rot_sigma = 0.0;
    std::vector<VioGnssCode> gnss_code;
    std::vector<VioGnssPhase> gnss_phase;
    std::vector<VioInterpGnss> gnss_interp;
    bool has_gnss_position = false;
    Eigen::Vector3d gnss_position_ecef = Eigen::Vector3d::Zero();
  };

  ORB_SLAM3::ImuCamPose makePose(const Eigen::Matrix4d& T_wc) const;
  void optimise();

  VioOptions options_;
  std::deque<Frame> frames_;
  VioState state_;
  /// Float DD phase ambiguities by carrier-arc key, persisted across slides.
  std::map<std::string, double> gnss_ambiguities_;
  std::map<std::string, std::string> gnss_ambiguity_arcs_;
  std::map<std::string, double> gnss_fixed_ambiguities_;
  std::map<std::string, double> gnss_ambiguity_wavelength_;
  std::map<std::string, int> gnss_ambiguity_epochs_;
  std::vector<float> joint_map_xyz_;
  std::vector<float> joint_map_intensity_;
  std::vector<VioState> solved_interp_states_;
  std::vector<std::pair<double, Eigen::Matrix4d>> solved_frame_poses_;
  struct LidarKeyframe {
    Eigen::Matrix4d T_wb = Eigen::Matrix4d::Identity();
    std::vector<Eigen::Vector3d> points_body;
    std::vector<float> intensity;
  };
  /// Recent keyframe scans kept for the rebuildable local map.
  std::deque<LidarKeyframe> rebuild_lidar_keyframes_;
  bool has_rebuild_lidar_keyframe_ = false;
  Eigen::Matrix4d last_rebuild_lidar_keyframe_ = Eigen::Matrix4d::Identity();
  /// Persistent LiDAR keyframe map: world xyz + intensity in w per voxel.
  std::map<std::array<int, 3>, std::vector<Eigen::Vector4d>> persistent_lidar_map_;
  bool has_persistent_keyframe_ = false;
  Eigen::Matrix4d last_persistent_keyframe_ = Eigen::Matrix4d::Identity();
  std::size_t persistent_lidar_points_ = 0;
  bool has_prior_ = false;
  ORB_SLAM3::MarginalizationPrior prior_;
  bool slide_prior_valid_ = false;
  Eigen::Vector3d slide_v_ = Eigen::Vector3d::Zero();
  Eigen::Vector3d slide_bg_ = Eigen::Vector3d::Zero();
  Eigen::Vector3d slide_ba_ = Eigen::Vector3d::Zero();
  int next_serial_ = 0;
  int last_epoch_serial_ = -1;
  Eigen::Vector3d gyro_scale_ = Eigen::Vector3d::Ones();
  Eigen::Vector3d accel_scale_ = Eigen::Vector3d::Ones();
  bool has_high_rate_prior_ = false;
  int high_rate_prior_serial_ = -1;
  Eigen::Matrix<double, 15, 15> high_rate_prior_info_ = Eigen::Matrix<double, 15, 15>::Zero();
  Eigen::Matrix3d high_rate_prior_R_ = Eigen::Matrix3d::Identity();
  Eigen::Vector3d high_rate_prior_t_ = Eigen::Vector3d::Zero();
  Eigen::Vector3d high_rate_prior_v_ = Eigen::Vector3d::Zero();
  Eigen::Vector3d high_rate_prior_bg_ = Eigen::Vector3d::Zero();
  Eigen::Vector3d high_rate_prior_ba_ = Eigen::Vector3d::Zero();
  int marginalized_frames_ = 0;
  /// Non-stationary frames since the last parked frame; the first `window` moving frames use the plain
  /// full-window solve before the Schur slide resumes.
  int moving_frames_ = 0;
  /// VO displacement accumulated since the last parked frame.
  double motion_distance_ = 0.0;
  /// Whether the current motion run follows a parked frame.
  bool follows_stationary_ = false;
  double prior_min_eigenvalue_ = 0.0;
};

}  // namespace gio
