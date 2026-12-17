#ifndef GIO_POSE_GRAPH_4DOF_H
#define GIO_POSE_GRAPH_4DOF_H

#include <Eigen/Core>

#include <cmath>
#include <vector>

namespace gio {

/// Planar pose for the 4-DOF keyframe graph: world translation and yaw about world +y; roll and pitch
/// are not estimated.
struct Pose4DoF {
  Eigen::Vector3d t = Eigen::Vector3d::Zero();
  double yaw = 0.0;

  /// Rotation about world +y.
  Eigen::Matrix3d R() const {
    const double c = std::cos(yaw);
    const double s = std::sin(yaw);
    Eigen::Matrix3d r;
    r << c, 0.0, s, 0.0, 1.0, 0.0, -s, 0.0, c;
    return r;
  }
};

/// Yaw of a rotation about world +y: angle of the camera forward axis in the x-z plane.
double yawFromRotation(const Eigen::Matrix3d& R);
/// Wrap an angle to (-pi, pi].
double wrapAngle(double angle);

/// Measurement between consecutive keyframes, expressed in keyframe i's frame.
struct RelativeConstraint4DoF {
  int i = 0;
  int j = 0;
  Eigen::Vector3d dt = Eigen::Vector3d::Zero();
  double dyaw = 0.0;
  double trans_sigma = 0.05;  ///< metres
  double yaw_sigma = 0.01;    ///< radians
};

/// Absolute constraint on one keyframe, from an independent global source.
struct AbsoluteConstraint4DoF {
  int i = 0;
  Pose4DoF pose;
  double trans_sigma = 0.5;  ///< metres
  double yaw_sigma = 0.05;   ///< radians
};

/// Gauss-Newton 4-DOF pose graph over keyframes.  The first fixed vertex fixes the gauge; loop and
/// absolute edges are distributed over the keyframes.
class PoseGraph4DoF {
 public:
  int addVertex(const Pose4DoF& pose);
  void addRelative(const RelativeConstraint4DoF& constraint);
  void addAbsolute(const AbsoluteConstraint4DoF& constraint);
  void fix(int index);

  /// Run Gauss-Newton iterations; returns false if the linear system cannot be solved.
  bool optimise(int iterations = 10);

  const std::vector<Pose4DoF>& poses() const { return poses_; }
  /// Weighted squared residual of all constraints.
  double chi2() const;
  /// Per-constraint weighted squared residuals.
  std::vector<double> relativeChi2() const;
  std::vector<double> absoluteChi2() const;

 private:
  std::vector<Pose4DoF> poses_;
  std::vector<unsigned char> fixed_;
  std::vector<RelativeConstraint4DoF> relative_;
  std::vector<AbsoluteConstraint4DoF> absolute_;
};

}  // namespace gio

#endif  // GIO_POSE_GRAPH_4DOF_H
