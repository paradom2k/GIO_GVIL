// GNSS ECEF track interpolation and local-world yaw alignment helpers.
#pragma once

#include "common/geodesy.h"

#include <Eigen/Core>
#include <Eigen/Geometry>

#include <algorithm>
#include <cmath>
#include <string>
#include <vector>

namespace gio {

/// Absolute ECEF antenna positions at GNSS epochs, interpolated to arbitrary local-frame stamps.
struct GnssEcefTrack {
  std::vector<double> stamps;
  std::vector<Eigen::Vector3d> positions;

  bool empty() const { return stamps.empty() || stamps.size() != positions.size(); }

  /// Linear interpolation; returns false outside the track's time span.
  bool interpolate(double stamp, Eigen::Vector3d* position) const {
    if (empty() || position == nullptr) {
      return false;
    }
    if (stamp < stamps.front() - 1e-9 || stamp > stamps.back() + 1e-9) {
      return false;
    }
    auto it = std::lower_bound(stamps.begin(), stamps.end(), stamp);
    if (it == stamps.begin()) {
      *position = positions.front();
      return true;
    }
    if (it == stamps.end()) {
      *position = positions.back();
      return true;
    }
    const std::size_t hi = static_cast<std::size_t>(it - stamps.begin());
    if (std::fabs(stamps[hi] - stamp) < 1e-9) {
      *position = positions[hi];
      return true;
    }
    const std::size_t lo = hi - 1;
    const double span = stamps[hi] - stamps[lo];
    const double a = span > 1e-9 ? (stamp - stamps[lo]) / span : 0.0;
    *position = (1.0 - a) * positions[lo] + a * positions[hi];
    return position->allFinite();
  }
};

struct GnssAlignmentOptions {
  /// More samples than this before an estimate is attempted.
  int min_samples = 8;
  /// Required horizontal (local x-y) span before yaw is observable.
  double min_horizontal_span = 50.0;
};

struct GnssAlignmentResult {
  Eigen::Matrix4d T_ECEF_G = Eigen::Matrix4d::Identity();
  double yaw = 0.0;
  double horizontal_span = 0.0;
  double residual_rms = 0.0;
  int samples = 0;
};

/// Accumulates local/ECEF antenna pairs and fits the 2D local-world -> ECEF yaw and translation.
class GnssYawAlignment {
 public:
  explicit GnssYawAlignment(const GnssAlignmentOptions& options = GnssAlignmentOptions())
      : options_(options) {}

  void reset() { samples_.clear(); }
  int samples() const { return static_cast<int>(samples_.size()); }

  void add(double stamp, const Eigen::Vector3d& local, const Eigen::Vector3d& ecef) {
    if (!local.allFinite() || !ecef.allFinite()) {
      return;
    }
    if (!samples_.empty() && std::fabs(stamp - samples_.back().stamp) < 1e-9) {
      samples_.back().local = local;
      samples_.back().ecef = ecef;
      return;
    }
    samples_.push_back(Sample{stamp, local, ecef});
  }

  bool ready() const {
    return static_cast<int>(samples_.size()) >= std::max(3, options_.min_samples) &&
           horizontalSpan() >= options_.min_horizontal_span;
  }

  double horizontalSpan() const {
    if (samples_.empty()) {
      return 0.0;
    }
    double min_x = samples_.front().local.x();
    double max_x = min_x;
    double min_y = samples_.front().local.y();
    double max_y = min_y;
    for (const Sample& sample : samples_) {
      min_x = std::min(min_x, sample.local.x());
      max_x = std::max(max_x, sample.local.x());
      min_y = std::min(min_y, sample.local.y());
      max_y = std::max(max_y, sample.local.y());
    }
    return std::hypot(max_x - min_x, max_y - min_y);
  }

  bool estimate(GnssAlignmentResult* result, std::string* error) const {
    if (result == nullptr) {
      return false;
    }
    if (!ready()) {
      if (error != nullptr) {
        *error = "not enough horizontal motion for a yaw estimate";
      }
      return false;
    }
    Eigen::Vector3d mean_local = Eigen::Vector3d::Zero();
    Eigen::Vector3d mean_ecef = Eigen::Vector3d::Zero();
    for (const Sample& sample : samples_) {
      mean_local += sample.local;
      mean_ecef += sample.ecef;
    }
    mean_local /= static_cast<double>(samples_.size());
    mean_ecef /= static_cast<double>(samples_.size());

    const jo::Geodetic origin = jo::ecefToGeodetic(mean_ecef);
    const Eigen::Matrix3d R_enu = jo::enuToEcefRotation(origin);
    double dot = 0.0;
    double cross = 0.0;
    for (const Sample& sample : samples_) {
      const Eigen::Vector3d enu =
          R_enu.transpose() * (sample.ecef - mean_ecef);
      const double x = sample.local.x();
      const double y = sample.local.y();
      dot += enu.x() * x + enu.y() * y;
      cross += enu.y() * x - enu.x() * y;
    }
    if (dot * dot + cross * cross < 1e-12) {
      if (error != nullptr) {
        *error = "degenerate horizontal alignment";
      }
      return false;
    }
    const double yaw = std::atan2(cross, dot);
    Eigen::Matrix3d Rz;
    Rz << std::cos(yaw), -std::sin(yaw), 0.0,
          std::sin(yaw), std::cos(yaw), 0.0,
          0.0, 0.0, 1.0;
    const Eigen::Matrix3d R = R_enu * Rz;
    result->T_ECEF_G.setIdentity();
    result->T_ECEF_G.block<3, 3>(0, 0) = R;
    result->T_ECEF_G.block<3, 1>(0, 3) = mean_ecef - R * mean_local;
    result->yaw = yaw;
    result->horizontal_span = horizontalSpan();
    result->samples = samples();
    double squared = 0.0;
    for (const Sample& sample : samples_) {
      const Eigen::Vector3d mapped = R * sample.local + result->T_ECEF_G.block<3, 1>(0, 3);
      squared += (mapped - sample.ecef).squaredNorm();
    }
    result->residual_rms =
        std::sqrt(squared / static_cast<double>(samples_.size()));
    return true;
  }

 private:
  struct Sample {
    double stamp = 0.0;
    Eigen::Vector3d local = Eigen::Vector3d::Zero();
    Eigen::Vector3d ecef = Eigen::Vector3d::Zero();
  };
  std::vector<Sample> samples_;
  GnssAlignmentOptions options_;
};

}  // namespace gio
