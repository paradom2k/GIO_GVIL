// LiDAR scan input: scan listing and binary scan loader (22 bytes per point).

#pragma once

#include <Eigen/Core>

#include <cstdint>
#include <string>
#include <utility>
#include <vector>

namespace gio {

struct LidarPoint {
  Eigen::Vector3f p = Eigen::Vector3f::Zero();
  float intensity = 0.f;
  float rel_time = 0.f;
  std::uint16_t ring = 0;
};

struct LidarScan {
  double stamp = 0.0;
  std::string path;
  std::vector<LidarPoint> points;
};

/// Lists scans sorted by time from <dir>/timestamps.txt.
bool listLidarScans(const std::string& dir, std::vector<std::pair<double, std::string>>* out,
                    std::string* error);

/// Reads one binary scan; non-finite or out-of-range points are dropped.
bool loadGreatLidarScan(const std::string& path, float min_range, float max_range, LidarScan* scan,
                        std::string* error);

}  // namespace gio
