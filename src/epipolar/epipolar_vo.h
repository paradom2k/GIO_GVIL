// Point-to-epipolar-line stereo visual odometry: relative pose from point-to-line distances,
// with metric scale from the stereo baseline.

#pragma once

#include "epipolar/window_ba.h"
#include "ORBextractor.h"

#include <Eigen/Core>
#include <array>
#include <memory>
#include <opencv2/core.hpp>
#include <opencv2/features2d.hpp>

#include <deque>
#include <unordered_map>
#include <vector>

namespace gio {

struct EpipolarVoOptions {
  double fx = 0.0, fy = 0.0, cx = 0.0, cy = 0.0;
  /// Metric baseline, metres; the right camera is at +baseline on the left camera's x axis.
  double baseline = 0.0;
  int width = 0, height = 0;
  /// Feature grid spacing (pixels) and per-cell corner count; max_features caps the total.
  int grid = 50;
  int per_cell = 3;
  std::size_t max_features = 1200;
  /// Half-size of the NCC patch (4 -> 9x9) and of the temporal search window.
  int half_patch = 4;
  int search_radius = 22;
  /// Half-width of the guided stereo search in pixels.
  int guided_disparity = 45;
  /// Minimum NCC score and peak margin for temporal or stereo matches.
  double ncc = 0.72;
  double ncc_margin = 0.05;
  /// Tukey threshold for epipolar residuals, pixels.
  double tukey_px = 2.0;
  std::size_t min_matches = 20;
  /// Mean flow (px) below which the frame is treated as parked.
  double stationary_flow = 0.10;
  /// If enabled, keep only matches whose point-to-epipolar-line residual is below epipolar_mask_px.
  bool epipolar_mask = false;
  double epipolar_mask_px = 2.0;
  /// Keyframe-PnP NCC search radius (pixels) and maximum number of keyframe features used.
  int pnp_radius = 10;
  int pnp_features = 600;
  /// Maximum stereo depth (metres) of a keyframe point admitted to the PnP.
  double pnp_max_depth = 80.0;
  bool debug = false;
  /// Window adjustment mode: 0 = auto, 1 = always on, 2 = off.
  int window_mode = 0;
  /// Window length N (>= 3); run every N-th frame and update only the current pose.
  int window_frames = 3;
  double keyframe_distance = 0.5;   ///< metres of motion before the PnP reference is refreshed
  double keyframe_angle = 0.07;     ///< radians of rotation before it is refreshed
};

/// One tracked stereo feature: persistent track id and left-image position.
struct EpipolarTrack {
  int id = -1;
  cv::Point2f left;
};

struct EpipolarVoFrame {
  bool ok = false;          ///< whether the frame's relative pose came from matching
  bool initialised = false; ///< false on the first frame
  int features = 0;         ///< number of features used by the matcher
  int detected = 0;         ///< ORB keypoints extracted in the left image
  int stereo = 0;           ///< features with a valid stereo match
  int matches = 0;          ///< 2D-2D matches found
  int inliers = 0;          ///< matches kept by the pose RANSAC
  int scale_pairs = 0;      ///< cross-stereo pairs used by the scale fit
  double scale = 0.0;       ///< metres of translation for this frame
  double scale_line = 0.0;  ///< point-to-epipolar-line scale estimate
  double scale_depth = 0.0; ///< stereo-depth scale estimate
  int pnp_inliers = 0;      ///< local-map PnP inliers for this frame
  double rotation_deg = 0.0;
  double mean_flow = 0.0;   ///< mean |cur - prev| of matched points, pixels
  /// Whether the frame is classified as parked.
  bool stationary = false;
  double ms_match = 0.0, ms_features = 0.0, ms_pose = 0.0, ms_pnp = 0.0;
  /// Relative pose, current left camera <- previous left camera.
  /// delta_R_vo is the image-only rotation before gyro blending.
  Eigen::Matrix3d delta_R = Eigen::Matrix3d::Identity();
  Eigen::Matrix3d delta_R_vo = Eigen::Matrix3d::Identity();
  Eigen::Vector3d delta_t = Eigen::Vector3d::Zero();
  Eigen::Matrix4d T_wc = Eigen::Matrix4d::Identity();
  /// Current matches' aligned left/right image points.
  std::vector<cv::Point2f> left_points;
  std::vector<cv::Point2f> right_points;
  /// Previous-frame left image points matching left_points, in the same order.
  std::vector<cv::Point2f> prev_left_points;
};

class EpipolarVo {
 public:
  explicit EpipolarVo(const EpipolarVoOptions& options);

  /// Process one stereo pair; predicted_R is the optional gyro rotation (current <- previous,
  /// left camera) blended into the final rotation with imu_weight (0 disables the blend).
  bool process(const cv::Mat& left_gray, const cv::Mat& right_gray, const Eigen::Matrix3d* predicted_R,
               double imu_weight, EpipolarVoFrame* out);

  const std::vector<Eigen::Matrix4d>& poses() const { return poses_; }

  /// Features of the last processed frame with their track ids.
  std::vector<EpipolarTrack> tracks() const;

 private:
  struct Feature {
    cv::Point2f left;
    cv::Point2f right;
    float disparity = -1.0f;
    Eigen::Vector3d X = Eigen::Vector3d::Zero();  ///< camera-frame 3-D point
    int track = -1;                               ///< track identity across frames
    std::array<unsigned char, 32> desc{};         ///< ORB descriptor for track matching
  };
  struct Match {
    cv::Point2f prev_left, prev_right, cur_left, cur_right;
  };

  std::vector<cv::Point2f> detectFeatures(const cv::Mat& left) const;
  bool stereoMatch(const cv::Mat& left, const cv::Mat& right, const cv::Point2f& p, int d_min, int d_max,
                   cv::Point2f* right_point, float* disparity, float* score) const;
  /// NCC along the epipolar line in the previous image.
  bool epipolarMatch(const cv::Mat& previous, const cv::Point2f& current, const cv::Mat& patch,
                     const Eigen::Matrix4d& T_prev_cur, const cv::Point2f& predicted, int interval,
                     cv::Point2f* found, double* score) const;
  /// Ground plane in the current camera, estimated from the stereo points: n.X = d.
  void estimateGroundPlane(const std::vector<Feature>& features);
  /// Local affine mapping the current patch to the previous view on the ground plane.
  bool groundAffine(const cv::Point2f& current, const Eigen::Matrix3d& homography, cv::Mat* affine) const;
  std::vector<Feature> buildFeatures(const cv::Mat& left, const cv::Mat& right);
  /// Metric relative pose from matched stereo points (3-D-3-D, robust Umeyama).
  bool poseFromStereo(const std::vector<Match>& matches, Eigen::Matrix3d* R, Eigen::Vector3d* t,
                      std::vector<unsigned char>* inliers) const;
  /// Absolute pose against the current keyframe via NCC matching and PnP.
  bool keyframeLocalise(const cv::Mat& left, const Eigen::Matrix4d& T_wc_predicted,
                        Eigen::Matrix4d* T_wc, int* inliers) const;
  void makeKeyframe(const std::vector<Feature>& current, const cv::Mat& left,
                    const Eigen::Matrix4d& T_wc);
  void refinePose(const std::vector<cv::Point2f>& prev, const std::vector<cv::Point2f>& cur,
                  const std::vector<unsigned char>& mask, Eigen::Matrix3d* R, Eigen::Vector3d* t) const;
  double estimateScale(const std::vector<Match>& matches, const Eigen::Matrix3d& R,
                       const Eigen::Vector3d& t_hat, double s0) const;
  /// Metric scale from stereo depths of the inlier matches: the median of
  /// (X_cur - R X_prev) . t_hat.
  double estimateScaleDepth(const std::vector<Match>& matches, const Eigen::Matrix3d& R,
                            const Eigen::Vector3d& t_hat) const;

  EpipolarVoOptions options_;
  std::unique_ptr<ORB_SLAM3::ORBextractor> orb_;
  std::unique_ptr<ORB_SLAM3::ORBextractor> orb_right_;  ///< separate instance, images are described in parallel
  std::size_t last_detected_ = 0;  ///< raw left ORB keypoints
  cv::Matx33d K_;
  cv::Matx33d K_inv_;
  Eigen::Matrix3d K_eig_;
  Eigen::Matrix3d K_inv_eig_;

  std::vector<Feature> prev_features_;
  cv::Mat prev_left_;
  cv::Mat prev_right_;
  bool have_prev_ = false;
  double prev_stamp_ = 0.0;
  Eigen::Matrix4d prev_rel_ = Eigen::Matrix4d::Identity();
  bool have_rel_ = false;
  /// True when the next pair must be re-acquired with the KLT-pyramid bootstrap.
  bool need_bootstrap_ = false;
  Eigen::Matrix4d prev_T_wc_ = Eigen::Matrix4d::Identity();
  double last_scale_ = 0.0;
  std::vector<Eigen::Matrix4d> poses_;
  Eigen::Vector3d ground_normal_ = Eigen::Vector3d(0.0, -1.0, 0.0);
  double ground_d_ = 0.0;
  bool ground_ok_ = false;
  std::unique_ptr<WindowBa> window_ba_;
  std::deque<WindowFrame> window_;
  int next_track_ = 1;
  int frames_since_ba_ = 0;
  std::vector<Feature> keyframe_features_;
  cv::Mat keyframe_left_;
  Eigen::Matrix4d T_wc_keyframe_ = Eigen::Matrix4d::Identity();
  Eigen::Matrix4d prev_pnp_rel_ = Eigen::Matrix4d::Identity();
  bool have_pnp_rel_ = false;
  /// Gauge offset aligning the published trajectory to the metric relative pose at the first PnP.
  Eigen::Matrix4d output_shift_ = Eigen::Matrix4d::Identity();
  bool have_output_shift_ = false;
  int frames_since_keyframe_ = 0;
};

}  // namespace gio
