// Synthetic high-rate window with exact trajectory, IMU, LiDAR point-to-plane map and 1 Hz absolute
// position factors; the window is solved once per second.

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
  const double omega = 0.5;
  const double yaw_rate = 0.20;
  const double t0 = 0.5;
  const double dt = 0.1;
  const int frames = 41;
  const auto envValue = [](const char* name, double fallback) {
    const char* text = std::getenv(name);
    return text == nullptr ? fallback : std::atof(text);
  };
  const double gyro_scale = envValue("VIO_HR_GYRO_SCALE", 1.0);
  const double acc_scale = envValue("VIO_HR_ACC_SCALE", 1.0);
  const double gyro_bias = envValue("VIO_HR_GYRO_BIAS", 0.0);
  const double acc_bias = envValue("VIO_HR_ACC_BIAS", 0.0);
  const double point_noise = envValue("VIO_HR_POINT_NOISE", 0.0);
  const double position_noise = envValue("VIO_HR_POSITION_NOISE", 0.0);
  const double code_noise = envValue("VIO_HR_CODE_NOISE", 0.0);
  const double code_outlier = envValue("VIO_HR_CODE_OUTLIER", 0.0);
  const bool joint_map = std::getenv("VIO_HR_JOINT_MAP") != nullptr;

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

  std::vector<Eigen::Vector3d> world_points;
  std::vector<Eigen::Vector3d> world_normals;
  for (int i = 0; i < 20; ++i) {
    const double x = -4.0 + 0.4 * i;
    const double y = -3.0 + 0.3 * i;
    world_points.emplace_back(x, y, 6.0);
    world_normals.emplace_back(0.0, 0.0, 1.0);
    world_points.emplace_back(8.0, y, -2.0 + 0.2 * i);
    world_normals.emplace_back(1.0, 0.0, 0.0);
  }

  gio::VioOptions options;
  options.window = 45;
  options.lidar = true;
  options.joint_lidar_map = joint_map;
  options.joint_lidar_max_points = 200;
  options.joint_lidar_voxel = 0.5;
  options.joint_lidar_sigma = 0.10;
  options.lidar_plane_body = !joint_map;
  options.lidar_point_sigma = 0.10;
  options.visual_only = false;
  options.vo_anchor = false;
  options.anchor_per_frame = false;
  options.marginalize = false;
  options.full_slide = false;
  options.fix_oldest = true;
  options.fix_biases = false;
  options.initial_bg = Eigen::Vector3d::Zero();
  options.initial_ba = Eigen::Vector3d::Zero();
  options.bias_prior_sigma = 0.1;
  options.use_initial_velocity = true;
  options.initial_velocity = velocity(t0);
  options.gnss = true;
  options.gnss_position_sigma = 0.0;
  options.gnss_weight = 20.0;
  options.gnss_code_huber_delta = 3.0;
  options.T_ECEF_G = Eigen::Matrix4d::Identity();
  options.calib = ORB_SLAM3::IMU::Calib(
      Sophus::SE3f(Eigen::Matrix3f::Identity(), Eigen::Vector3f::Zero()), 0.002f, 0.02f, 1e-5f, 1e-4f);

  const std::vector<Eigen::Vector3d> satellites = {
      Eigen::Vector3d(2.0e7, 1.0e7, 1.5e7), Eigen::Vector3d(-1.5e7, 2.0e7, 1.2e7),
      Eigen::Vector3d(1.0e7, -2.0e7, 1.8e7), Eigen::Vector3d(2.2e7, -1.2e7, -1.0e7),
      Eigen::Vector3d(-2.0e7, -1.5e7, -1.5e7), Eigen::Vector3d(0.5e7, 2.2e7, -1.0e7),
      Eigen::Vector3d(1.8e7, 0.8e7, -1.8e7), Eigen::Vector3d(-0.8e7, 1.0e7, 2.0e7)};
  const Eigen::Vector3d base_position(1.0e6, -2.0e6, 3.0e6);
  const Eigen::Vector3d reference_satellite = satellites.front();
  std::vector<double> base_ranges(satellites.size());
  for (std::size_t k = 0; k < satellites.size(); ++k) {
    base_ranges[k] = (satellites[k] - base_position).norm();
  }
  const double base_reference_range = (reference_satellite - base_position).norm();

  gio::VioWindow window(options);
  double previous_stamp = t0;
  for (int frame = 0; frame < frames; ++frame) {
    const double stamp = t0 + frame * dt;
    const Eigen::Matrix3d R =
        Eigen::AngleAxisd(yaw(stamp), Eigen::Vector3d::UnitZ()).toRotationMatrix();
    Eigen::Matrix4d T = Eigen::Matrix4d::Identity();
    T.block<3, 3>(0, 0) = R;
    T.block<3, 1>(0, 3) = position(stamp);

    gio::VioInput input;
    input.stamp = stamp;
    input.T_wc = T;
    input.lidar_points.reserve(world_points.size());
    input.lidar_scan_body.reserve(world_points.size());
    for (std::size_t k = 0; k < world_points.size(); ++k) {
      Eigen::Vector3d body = R.transpose() * (world_points[k] - position(stamp));
      if (point_noise > 0.0) {
        body += point_noise * Eigen::Vector3d(std::sin(0.7 * frame + 1.3 * k),
                                              std::cos(0.9 * frame + 0.4 * k),
                                              std::sin(1.1 * frame + 0.8 * k));
      }
      if (joint_map) {
        input.lidar_scan_body.push_back(body);
      } else {
        gio::VioLidarPlanePoint point;
        point.point = body;
        point.target = world_points[k];
        point.normal = R.transpose() * world_normals[k];
        input.lidar_points.push_back(point);
      }
    }
    if (joint_map) {
      input.lidar_scan_intensity.assign(input.lidar_scan_body.size(), 1.0f);
    }
    // Absolute position every 10th frame, except frame 0, which stays the fixed gauge.
    if (frame > 0 && frame % 10 == 0) {
      if (position_noise != 0.0) {
        input.has_gnss_position = true;
        input.gnss_position_ecef =
            position(stamp) + position_noise * Eigen::Vector3d(std::sin(0.3 * frame),
                                                                std::cos(0.5 * frame),
                                                                std::sin(0.7 * frame));
      }
      for (std::size_t k = 0; k < satellites.size(); ++k) {
        const Eigen::Vector3d antenna = position(stamp);
        const double model =
            (satellites[k] - antenna).norm() - (reference_satellite - antenna).norm() -
            (base_ranges[k] - base_reference_range);
        double noise = code_noise * std::sin(0.9 * frame + 1.7 * k);
        if (code_outlier > 0.0 && k == 1 && frame == 20) {
          noise += code_outlier;
        }
        gio::VioGnssCode code;
        code.satellite_position = satellites[k];
        code.reference_position = reference_satellite;
        code.base_range = base_ranges[k];
        code.base_reference_range = base_reference_range;
        code.value = model + noise;
        code.sigma = 0.6;
        input.gnss_code.push_back(code);
      }
    }

    std::vector<gio::VioImuSample> imu;
    if (frame > 0) {
      for (int j = 1; j <= 10; ++j) {
        const double ts = previous_stamp + j * dt / 10.0;
        const Eigen::Matrix3d Rt =
            Eigen::AngleAxisd(yaw(ts), Eigen::Vector3d::UnitZ()).toRotationMatrix();
        gio::VioImuSample sample;
        sample.stamp = ts;
        sample.accel = acc_scale * (Rt.transpose() * (acceleration(ts) +
                                                       Eigen::Vector3d(0.0, 0.0, g))) +
                       Eigen::Vector3d(acc_bias, 0.5 * acc_bias, -0.3 * acc_bias);
        sample.gyro = gyro_scale * Eigen::Vector3d(0.0, 0.0, yaw_rate) +
                      Eigen::Vector3d(0.3 * gyro_bias, -0.2 * gyro_bias, gyro_bias);
        imu.push_back(sample);
      }
    }
    const bool solve = (frame > 0 && frame % 10 == 0);
    window.addFrame(input, imu, solve);
    previous_stamp = stamp;

    if (solve) {
      const gio::VioState& state = window.state();
      const Eigen::Vector3d tp = state.T_wc.block<3, 1>(0, 3);
      const double pos_err = (tp - position(stamp)).norm();
      const double rot_err = Eigen::AngleAxisd(
                                 state.T_wc.block<3, 3>(0, 0).transpose() * R)
                                 .angle();
      std::printf("frame %2d pos_err %.6f m rot_err %.6f deg v %.4f bg %.6f ba %.6f\n",
                  frame, pos_err, rot_err * 180.0 / kPi, state.v_wb.norm(), state.bg.norm(),
                  state.ba.norm());
    }
  }
  return 0;
}
