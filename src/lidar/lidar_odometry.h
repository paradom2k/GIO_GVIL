// Point-to-plane LiDAR mapping: scan-to-map registration against a voxelised map of planar patches.

#pragma once

#include <Eigen/Core>
#include <cstdint>
#include <sophus/se3.hpp>

#include <cstdint>
#include <string>
#include <unordered_map>
#include <vector>

#include "lidar/lidar_scan.h"

namespace gio {

struct LidarMapperOptions {
  float scan_voxel = 0.3f;       ///< downsampling of the incoming scan
  float map_voxel = 0.5f;        ///< resolution of the map's planar patches
  float min_range = 1.0f;
  float max_range = 120.0f;
  int max_iterations = 6;
  float max_correspondence = 1.0f;  ///< residual gate, metres; tightened on later iterations
  float huber = 0.2f;
  int min_points_per_voxel = 4;    ///< fewer than this and the voxel has no normal
  int max_points_per_voxel = 4;    ///< maximum points stored per voxel
  std::size_t max_voxels = 1500000;
  /// Local map eviction radius (metres): when the voxel budget is reached, voxels
  /// farther than this from the vehicle are evicted.
  float trim_radius = 250.0f;
  /// Cap on scan-to-map point-to-plane correspondences kept for the window.
  int max_window_points = 120;
};

/// One point-to-plane correspondence for the window: source point and normal in the LiDAR
/// frame, target point in the world frame.
struct LidarPlanePoint {
  Eigen::Vector3f point = Eigen::Vector3f::Zero();
  Eigen::Vector3f target = Eigen::Vector3f::Zero();
  Eigen::Vector3f normal = Eigen::Vector3f::UnitZ();
};

struct LidarInsertStats {
  int matched = 0;        ///< correspondences used by the last iteration
  int near = 0;
  int voxel_hit = 0;
  int center_ok = 0;
  int d_05 = 0, d_10 = 0, d_20 = 0, d_big = 0;
  float std0 = 0.f;           ///< first-iteration offset between source and target means
  int planes = 0;         ///< first-iteration points with a planar voxel
  int scan_points = 0;    ///< scan points after downsampling
  std::size_t voxels = 0;
  float fitness = 0.f;    ///< mean |residual| of the used correspondences
};

class LidarMapper {
 public:
  explicit LidarMapper(const LidarMapperOptions& options);

  /// Registers scan from initial_guess (world <- lidar) and stores the result in pose.
  /// guess_is_imu is informational and does not affect the solver.
  bool addScan(const LidarScan& scan, const Sophus::SE3f& initial_guess, bool guess_is_imu,
               Sophus::SE3f* pose, LidarInsertStats* stats);

  /// Deskewed, downsampled points of the last registered scan in the world frame,
  /// and their intensities.
  const std::vector<Eigen::Vector3f>& lastWorldPoints() const { return last_world_; }
  const std::vector<float>& lastWorldIntensities() const { return last_world_intensity_; }
  /// Point-to-plane correspondences of the last scan at its final pose, for the window.
  const std::vector<LidarPlanePoint>& lastPlanePoints() const { return last_plane_; }

 private:
  struct Voxel {
    Eigen::Vector3f sum = Eigen::Vector3f::Zero();
    int count = 0;
  /// Scan index that last wrote this cell, used for eviction.
    std::int64_t last_scan = 0;
  /// Stored points of this cell for nearest-point correspondences.
    std::vector<Eigen::Vector3f> points;
  };

  /// Nearest map point to a query among the 3x3x3 neighbourhood voxels.
  /// The plane normal comes from the scan range image.
  struct Nearest {
    Eigen::Vector3f centroid = Eigen::Vector3f::Zero();
    float distance = 0.f;
    bool ok = false;
  };

  std::int64_t keyOf(const Eigen::Vector3f& p) const;
  std::int64_t keyAt(long ix, long iy, long iz) const {
    // Packs the voxel index into a 64-bit key.
    return (static_cast<std::int64_t>(ix & 0x1FFFFF) << 42) |
           (static_cast<std::int64_t>(iy & 0x1FFFFF) << 21) |
           static_cast<std::int64_t>(iz & 0x1FFFFF);
  }
  /// Closest map point around p within radius; ok is false when none is found.
  Nearest nearestPoint(const Eigen::Vector3f& p, float radius) const;
  void insertPoint(const Eigen::Vector3f& world_point);
  /// Evicts far voxels when the budget is full, tightening the radius until below 75 % of it.
  void trimMap(const Eigen::Vector3f& center);
  float voxelIndex(float x) const { return std::floor(x / options_.map_voxel); }

  LidarMapperOptions options_;
  std::unordered_map<std::int64_t, Voxel> voxels_;
  Sophus::SE3f last_pose_ = Sophus::SE3f();
  Sophus::SE3f prev_pose_ = Sophus::SE3f();
  double last_stamp_ = 0.0;
  double prev_stamp_ = 0.0;
  bool have_last_ = false;
  /// Pose of the last inserted keyframe scan, used for keyframe selection.
  Sophus::SE3f last_insert_pose_ = Sophus::SE3f();
  std::int64_t scan_counter_ = 0;
  bool have_insert_ = false;
  bool have_prev_ = false;
  std::vector<Eigen::Vector3f> last_world_;
  std::vector<float> last_world_intensity_;
  std::vector<LidarPlanePoint> last_plane_;

};

}  // namespace gio
