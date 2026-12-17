#pragma once

#include "gio_conf.h"

#include <opencv2/core.hpp>

#include <string>
#include <vector>

namespace gio {

/// One camera frame of the run: when it was taken and how to get its pixels.
struct FrameRef {
  double stamp = 0.0;
  std::string path;   ///< from a directory or a manifest
  int bag_index = -1; ///< index of the bag message for bag sources
  /// Bag containing `bag_index` when `conf.bag` is a directory of bags.
  std::string bag;
  /// Bag topic this frame came from.
  std::string topic;
};

/// One inertial sample, in the units ORB-SLAM3's IMU::Point uses.
struct ImuSample {
  double stamp = 0.0;
  cv::Point3f gyro;   ///< rad/s
  cv::Point3f accel;  ///< m/s^2
};

/// The left camera's frames, in time order.
bool collectFrames(const Conf& conf, std::vector<FrameRef>* out, std::string* error);

/// The right camera's frames, in time order.
bool collectFramesRight(const Conf& conf, std::vector<FrameRef>* out, std::string* error);

/// Read one frame's pixels.
bool readFrame(const Conf& conf, const FrameRef& frame, cv::Mat* image, std::string* error);

/// The inertial samples, in time order.
bool collectImu(const Conf& conf, std::vector<ImuSample>* out, std::string* error);

/// The largest stamp in a sample list, or 0 when empty.
double lastStamp(const std::vector<ImuSample>& samples);

}  // namespace gio
