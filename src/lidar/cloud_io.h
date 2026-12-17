// Dense LiDAR map output: voxel-deduplicated point cloud and binary PCD file.
// The JSON sidecar records the frame and, for ENU, the ECEF origin.
#pragma once

#include <Eigen/Core>

#include <algorithm>
#include <cstddef>
#include <cstdint>
#include <string>
#include <unordered_map>
#include <vector>

namespace gio {

struct CloudPoint {
  Eigen::Vector3f p = Eigen::Vector3f::Zero();
  float intensity = 0.0f;
};

/// Adds points and keeps at most one per voxel cell.
class CloudAccumulator {
 public:
  CloudAccumulator(double voxel, std::size_t max_points)
      : voxel_(std::max(0.05, voxel)), max_points_(max_points) {}

  void add(const Eigen::Vector3d& p, float intensity);
  void add(const Eigen::Vector3f& p, float intensity) {
    add(Eigen::Vector3d(p.x(), p.y(), p.z()), intensity);
  }

  bool empty() const { return points_.empty(); }
  std::size_t size() const { return points_.size(); }
  bool full() const { return points_.size() >= max_points_; }
  double voxel() const { return voxel_; }
  const std::vector<CloudPoint>& points() const { return points_; }

 private:
  double voxel_ = 1.0;
  std::size_t max_points_ = 2000000;
  std::unordered_map<std::uint64_t, std::size_t> keys_;
  std::vector<CloudPoint> points_;
};

struct CloudOutputInfo {
  std::string frame = "local";
  Eigen::Vector3d origin_ecef = Eigen::Vector3d::Zero();
  std::string config;
  std::string mode;
};

/// A timestamped directory under `configured` (relative paths are under `repo_root`).  Empty
/// `configured` disables the output and returns an empty string.
std::string cloudRunDirectory(const std::string& repo_root, const std::string& configured,
                              const std::string& config_stem, std::string* error);

/// Writes `<directory>/map.pcd` (binary, x/y/z/intensity/rgb) and `map.json`.
bool writeCloudMap(const std::string& directory, const CloudAccumulator& cloud,
                   const CloudOutputInfo& info, std::string* error);

/// Returns the file stem of a configuration path, used as the map directory prefix.
std::string configStem(const std::string& path);

}  // namespace gio

/// A loaded PCD and its map.json sidecar; points are in the sidecar's ENU frame.
struct CloudMap {
  std::vector<Eigen::Vector3d> points;
  std::vector<float> intensity;
  Eigen::Vector3d origin_ecef = Eigen::Vector3d::Zero();
};

/// Loads the binary PCD written by writeCloudMap and the neighbouring `<stem>.json` origin.
bool loadCloudMap(const std::string& pcd_path, CloudMap* map, std::string* error);

