// Synthetic check of the LiDAR window path with exact poses and relative measurements and no visual
// matches; exercises the scan-to-map relative-pose factor and gyro observability.

#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <vector>

#include <Eigen/Geometry>

#include "ImuTypes.h"
#include "vio/vio_window.h"

int main() {
  const double kPi = 3.14159265358979323846;
  const double g = 9.81;
  const double radius = 2.0;
  const double omega = 0.5;   // 1 m/s
  const double yaw_rate = 0.20;  // rad/s
  const double t0 = 0.5;
  const double dt = 0.1;
  const int frames = 40;

  auto position = [&](double t) {
    return Eigen::Vector3d(radius * std::cos(omega * t), radius * std::sin(omega * t), 0.0);
  };
  auto velocity = [&](double t) {
    return Eigen::Vector3d(-radius * omega * std::sin(omega * t),
                           radius * omega * std::cos(omega * t), 0.0);
  };
  auto acceleration = [&](double t) {
    return Eigen::Vector3d(-radius * omega * omega * std::cos(omega * t),
                           -radius * omega * omega * std::sin(omega * t), 0.0);
  };
  auto yaw = [&](double t) { return yaw_rate * t; };

  // Static world of two orthogonal planes observed from every frame.
  std::vector<Eigen::Vector3d> world_points;
  std::vector<Eigen::Vector3d> world_normals;
  for (int i = 0; i < 20; ++i) {
    const double x = -4.0 + 0.4 * i;
    const double y = -3.0 + 0.3 * i;
    world_points.push_back(Eigen::Vector3d(x, y, 6.0));
    world_normals.push_back(Eigen::Vector3d(0.0, 0.0, 1.0));
    world_points.push_back(Eigen::Vector3d(8.0, y, -2.0 + 0.2 * i));
    world_normals.push_back(Eigen::Vector3d(1.0, 0.0, 0.0));
  }

  const bool use_relative = std::getenv("VIO_LIDAR_RELATIVE") != nullptr;
  const bool no_imu = std::getenv("VIO_LIDAR_NOIMU") != nullptr;
  // Body<-LiDAR extrinsic; input poses are LiDAR poses, IMU at body origin.
  const Eigen::Matrix3d R_bl_raw =
      (Eigen::Matrix3d() << 0.0126011149, -0.9999140680, -0.0039825445, 0.9997703560,
       0.0143505325, -0.0159926431, 0.0160480274, -0.0037558499, 0.9998642389)
          .finished();
  // Normalise the extrinsic rotation via quaternion for the SO3 constructor.
  const Eigen::Matrix3d R_bl = Eigen::Quaterniond(R_bl_raw).normalized().toRotationMatrix();
  const Eigen::Vector3d t_bl(-0.007792, -0.075810, 0.468301);
  const Sophus::SE3d T_bl(R_bl, t_bl);
  gio::VioOptions options;
  options.window = 6;
  options.lidar = true;
  options.visual_only = no_imu;
  options.vo_anchor = true;
  options.R_bc = R_bl;
  options.t_bc = t_bl;
  options.calib = ORB_SLAM3::IMU::Calib(
      Sophus::SE3f(R_bl.cast<float>(), t_bl.cast<float>()), 0.002f, 0.02f, 1e-5f, 1e-4f);
  options.initial_bg = Eigen::Vector3d::Zero();
  options.initial_ba = Eigen::Vector3d::Zero();
  options.lidar_relative_rot_sigma = 0.5 * kPi / 180.0;
  options.lidar_relative_trans_sigma = 0.05;
  options.lidar_point_sigma = 0.10;

  gio::VioWindow window(options);
  Eigen::Matrix4d previous_T = Eigen::Matrix4d::Identity();
  double previous_stamp = 0.0;

  for (int frame = 0; frame < frames; ++frame) {
    const double stamp = t0 + frame * dt;
    const Eigen::Matrix3d Rz =
        Eigen::AngleAxisd(yaw(stamp), Eigen::Vector3d::UnitZ()).toRotationMatrix();
    Eigen::Matrix4d T_body = Eigen::Matrix4d::Identity();
    T_body.block<3, 3>(0, 0) = Rz;
    T_body.block<3, 1>(0, 3) = position(stamp);
    // VioWindow uses T_wb = T_wl * T_bl^-1, so the matching LiDAR pose is T_wl = T_wb * T_bl.
    const Eigen::Matrix4d T = T_body * T_bl.matrix();

    gio::VioInput input;
    input.stamp = stamp;
    input.T_wc = T;
    input.stationary = false;
    if (frame > 0) {
      if (use_relative) {
        input.has_lidar_relative = true;
        input.lidar_relative = previous_T.inverse() * T;
      } else {
        const Eigen::Matrix3d R_wl = T.block<3, 3>(0, 0);
        const Eigen::Vector3d t_wl = T.block<3, 1>(0, 3);
        input.lidar_points.reserve(world_points.size());
        for (std::size_t k = 0; k < world_points.size(); ++k) {
          gio::VioLidarPlanePoint point;
          point.point = R_wl.transpose() * (world_points[k] - t_wl);
          point.target = world_points[k];
          point.normal = R_wl.transpose() * world_normals[k];
          input.lidar_points.push_back(point);
        }
      }
    }

    std::vector<gio::VioImuSample> imu;
    if (!no_imu && frame > 0) {
      for (int j = 1; j <= 10; ++j) {
        const double ts = previous_stamp + j * dt / 10.0;
        const Eigen::Matrix3d R =
            Eigen::AngleAxisd(yaw(ts), Eigen::Vector3d::UnitZ()).toRotationMatrix();
        gio::VioImuSample sample;
        sample.stamp = ts;
        // Specific force in the body frame: R^T (a_world + g_up).
        sample.accel = R.transpose() * (acceleration(ts) + Eigen::Vector3d(0.0, 0.0, g));
        sample.gyro = Eigen::Vector3d(0.0, 0.0, yaw_rate);
        imu.push_back(sample);
      }
    }
    window.addFrame(input, imu);
    previous_T = T;
    previous_stamp = stamp;

    if (frame % 10 == 0 || frame == frames - 1) {
      const gio::VioState& state = window.state();
      const Eigen::Vector3d tp = state.T_wc.block<3, 1>(0, 3);
      const Eigen::Matrix3d Rt = state.T_wc.block<3, 3>(0, 0);
      const Eigen::Vector3d position_error = tp - T.block<3, 1>(0, 3);
      const double rotation_error =
          Eigen::AngleAxisd(Rt.transpose() * T.block<3, 3>(0, 0)).angle() * 180.0 / kPi;
      std::printf("frame %2d  pos err %.4f m  rot err %.4f deg  v %.4f m/s  bg (%.5f, %.5f, "
                  "%.5f)  ba (%.5f, %.5f, %.5f)\n",
                  frame, position_error.norm(), rotation_error, state.v_wb.norm(), state.bg.x(),
                  state.bg.y(), state.bg.z(), state.ba.x(), state.ba.y(), state.ba.z());
    }
  }
  return 0;
}
