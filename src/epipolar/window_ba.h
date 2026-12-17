// Epipolar-line bundle adjustment over a window of N poses (N >= 3), refining only the current pose.

#pragma once

#include <Eigen/Core>
#include <array>
#include <opencv2/core.hpp>

#include <vector>

namespace gio {

struct WindowObservation {
  int track = -1;
  cv::Point2f point;
  /// Camera-frame 3-D point.
  Eigen::Vector3d X = Eigen::Vector3d::Zero();
};

struct WindowFrame {
  double stamp = 0.0;
  Eigen::Matrix4d T_wc = Eigen::Matrix4d::Identity();
  /// Metric step from the previous frame, used as the scale reference.
  double step = 0.0;
  /// Left image, retained for multi-frame matching.
  cv::Mat left;
  std::vector<WindowObservation> observations;
};

class WindowBa {
 public:
  WindowBa(double fx, double fy, double cx, double cy);

  /// Refines a window of N >= 3 frames; frames[0] is the gauge and only the last frame is updated.
  /// Returns false when the window is too short or has no usable edges.
  bool optimise(std::vector<WindowFrame>* frames) const;

  double tukey_px = 2.0;
  int max_iterations = 8;
  std::size_t max_edges = 1200;

 private:
  double fx_, fy_, cx_, cy_;
  Eigen::Matrix3d K_;
  Eigen::Matrix3d K_inv_;
};

}  // namespace gio
