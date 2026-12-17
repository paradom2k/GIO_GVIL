#include "lidar/lidar_odometry.h"

#include <Eigen/Eigenvalues>
#include <Eigen/Geometry>

#include <algorithm>
#include <cmath>
#include <vector>

namespace gio {

namespace {

constexpr int kRings = 16;
constexpr float kPi = 3.14159265358979323846f;
constexpr int kColumns = 1800;  ///< azimuth columns (0.2 degrees each)

struct ScanPoint {
  Eigen::Vector3f p;
  float intensity = 0.f;
  int ring = 0;
  int col = 0;
};

/// Estimates a normal from the range image's 5x5 neighbourhood around a point.
bool rangeImageNormal(const std::vector<Eigen::Vector3f>& points, const std::vector<int>& image,
                      int ring, int col, Eigen::Vector3f* normal) {
  Eigen::Vector3f sum = Eigen::Vector3f::Zero();
  Eigen::Matrix3f sum2 = Eigen::Matrix3f::Zero();
  int count = 0;
  for (int dr = -2; dr <= 2; ++dr) {
    const int r = ring + dr;
    if (r < 0 || r >= kRings) {
      continue;
    }
    for (int dc = -2; dc <= 2; ++dc) {
      int c = (col + dc + kColumns) % kColumns;
      const int index = image[r * kColumns + c];
      if (index < 0) {
        continue;
      }
      const Eigen::Vector3f& p = points[index];
      sum += p;
      sum2 += p * p.transpose();
      ++count;
    }
  }
  if (count < 6) {
    return false;
  }
  const Eigen::Vector3f mean = sum / static_cast<float>(count);
  Eigen::Matrix3f cov = sum2 / static_cast<float>(count) - mean * mean.transpose();
  cov = 0.5f * (cov + cov.transpose());
  Eigen::SelfAdjointEigenSolver<Eigen::Matrix3f> eig(cov);
  const Eigen::Vector3f values = eig.eigenvalues();
  if (!(values(1) > 1e-6f) || values(0) > 0.2f * values(1)) {
    return false;
  }
  Eigen::Vector3f n = eig.eigenvectors().col(0);
  // Orient the normal towards the sensor.
  if (n.dot(mean) > 0.f) {
    n = -n;
  }
  *normal = n;
  return true;
}

struct ScanGrid {
  float voxel;
  std::unordered_map<std::int64_t, int> seen;
  std::vector<ScanPoint> kept;

  explicit ScanGrid(float v) : voxel(v) {}

  void add(const ScanPoint& point) {
    const Eigen::Vector3f& p = point.p;
    const auto ix = static_cast<long>(std::floor(p.x() / voxel));
    const auto iy = static_cast<long>(std::floor(p.y() / voxel));
    const auto iz = static_cast<long>(std::floor(p.z() / voxel));
    const std::int64_t key = (static_cast<std::int64_t>(ix & 0x1FFFFF) << 42) |
                             (static_cast<std::int64_t>(iy & 0x1FFFFF) << 21) |
                             static_cast<std::int64_t>(iz & 0x1FFFFF);
    if (seen.find(key) != seen.end()) {
      return;
    }
    seen.emplace(key, static_cast<int>(kept.size()));
    kept.push_back(point);
  }
};

}  // namespace

LidarMapper::LidarMapper(const LidarMapperOptions& options) : options_(options) {}

std::int64_t LidarMapper::keyOf(const Eigen::Vector3f& p) const {
  return keyAt(static_cast<long>(voxelIndex(p.x())), static_cast<long>(voxelIndex(p.y())),
               static_cast<long>(voxelIndex(p.z())));
}

LidarMapper::Nearest LidarMapper::nearestPoint(const Eigen::Vector3f& p, float radius) const {
  const long ix = static_cast<long>(voxelIndex(p.x()));
  const long iy = static_cast<long>(voxelIndex(p.y()));
  const long iz = static_cast<long>(voxelIndex(p.z()));
  Nearest nearest;
  nearest.distance = radius;
  // Checks the containing cell first, then neighbours, stopping at the first occupied cell.
  static const int kOrder[27][3] = {
      {0, 0, 0},   {1, 0, 0},   {-1, 0, 0}, {0, 1, 0},  {0, -1, 0}, {0, 0, 1},  {0, 0, -1},
      {1, 1, 0},   {1, -1, 0},  {-1, 1, 0}, {-1, -1, 0}, {1, 0, 1},  {1, 0, -1}, {-1, 0, 1},
      {-1, 0, -1}, {0, 1, 1},   {0, 1, -1}, {0, -1, 1}, {0, -1, -1}, {1, 1, 1},  {1, 1, -1},
      {1, -1, 1},  {1, -1, -1}, {-1, 1, 1}, {-1, 1, -1}, {-1, -1, 1}, {-1, -1, -1}};
  for (int k = 0; k < 27; ++k) {
    const auto it = voxels_.find(keyAt(ix + kOrder[k][0], iy + kOrder[k][1], iz + kOrder[k][2]));
    if (it == voxels_.end() || it->second.points.empty()) {
      continue;
    }
    for (const Eigen::Vector3f& q : it->second.points) {
      const float d = (q - p).norm();
      if (d < nearest.distance) {
        nearest.distance = d;
        nearest.centroid = q;
        nearest.ok = true;
      }
    }
    // Stops once an occupied cell provides a point within the radius.
    if (nearest.ok) {
      break;
    }
  }
  return nearest;
}

void LidarMapper::insertPoint(const Eigen::Vector3f& world_point) {
  const std::int64_t key = keyOf(world_point);
  auto it = voxels_.find(key);
  if (it == voxels_.end()) {
    if (voxels_.size() >= options_.max_voxels) {
      return;
    }
    Voxel v;
    v.sum = world_point;
    v.count = 1;
    v.last_scan = scan_counter_;
    v.points.push_back(world_point);
    voxels_.emplace(key, v);
    return;
  }
  Voxel& v = it->second;
  v.sum += world_point;
  ++v.count;
  v.last_scan = scan_counter_;
  if (v.points.size() < static_cast<std::size_t>(options_.max_points_per_voxel)) {
    v.points.push_back(world_point);
  }
}

void LidarMapper::trimMap(const Eigen::Vector3f& center) {
  // Evicts voxels beyond a shrinking radius until the map is below the target size.
  const std::size_t target = options_.max_voxels * 3 / 4;
  float radius = std::max(10.0f, options_.trim_radius);
  for (int attempt = 0; attempt < 3 && voxels_.size() > target; ++attempt, radius *= 0.5f) {
    const float r2 = radius * radius;
    for (auto it = voxels_.begin(); it != voxels_.end();) {
      const Voxel& v = it->second;
      const Eigen::Vector3f c = v.sum / static_cast<float>(std::max(v.count, 1));
      if ((c - center).squaredNorm() > r2) {
        it = voxels_.erase(it);
      } else {
        ++it;
      }
    }
  }
  // Fallback: removes voxels not written in the last 200 scans.
  if (voxels_.size() > target) {
    const std::int64_t cutoff = scan_counter_ - 200;
    for (auto it = voxels_.begin(); it != voxels_.end();) {
      if (it->second.last_scan < cutoff) {
        it = voxels_.erase(it);
      } else {
        ++it;
      }
    }
  }
}

bool LidarMapper::addScan(const LidarScan& scan, const Sophus::SE3f& initial_guess, bool guess_is_imu,
                          Sophus::SE3f* pose, LidarInsertStats* stats) {
  (void)guess_is_imu;
  ++scan_counter_;
  last_plane_.clear();
  // ---- deskew ----
  Sophus::SE3f twist = Sophus::SE3f();
  bool have_twist = false;
  if (have_last_ && have_prev_ && last_stamp_ > prev_stamp_) {
    const Sophus::SE3f relative = prev_pose_.inverse() * last_pose_;
    const double dt = last_stamp_ - prev_stamp_;
    // Deskews only when the inter-scan motion exceeds a small threshold.
    const bool moving = relative.translation().norm() > 0.05f ||
                        relative.so3().log().norm() > 0.01f;
    if (moving) {
      twist = Sophus::SE3f::exp(relative.log() * static_cast<float>(1.0 / dt));
      have_twist = true;
    }
  }
  std::vector<Eigen::Vector3f> points;
  points.reserve(scan.points.size());
  std::vector<float> intensities;
  intensities.reserve(scan.points.size());
  for (const LidarPoint& p : scan.points) {
    Eigen::Vector3f q = p.p;
    if (have_twist && std::isfinite(p.rel_time)) {
      q = Sophus::SE3f::exp(twist.log() * p.rel_time) * p.p;
    }
    points.push_back(q);
    intensities.push_back(p.intensity);
  }
  if (points.empty()) {
    if (pose != nullptr) {
      *pose = initial_guess;
    }
    return false;
  }

  // Range image built for the window's point-to-plane factors.
  std::vector<int> range_image(kRings * kColumns, -1);
  for (std::size_t i = 0; i < points.size(); ++i) {
    const int ring = static_cast<int>(scan.points[i].ring);
    if (ring < 0 || ring >= kRings) {
      continue;
    }
    const float azimuth = std::atan2(points[i].y(), points[i].x());
    int col = static_cast<int>((azimuth + kPi) / (2.0f * kPi) * kColumns);
    col = std::max(0, std::min(kColumns - 1, col));
    range_image[ring * kColumns + col] = static_cast<int>(i);
  }

  // Voxel-downsamples the deskewed points.
  ScanGrid grid(options_.scan_voxel);
  for (std::size_t i = 0; i < points.size(); ++i) {
    ScanPoint point;
    point.p = points[i];
    point.intensity = intensities[i];
    point.ring = static_cast<int>(scan.points[i].ring);
    const float azimuth = std::atan2(points[i].y(), points[i].x());
    point.col = std::max(0, std::min(kColumns - 1,
                                     static_cast<int>((azimuth + kPi) / (2.0f * kPi) * kColumns)));
    grid.add(point);
  }
  const std::vector<ScanPoint>& sampled = grid.kept;

  LidarInsertStats local;
  local.scan_points = static_cast<int>(sampled.size());
  if (sampled.empty()) {
    if (pose != nullptr) {
      *pose = initial_guess;
    }
    if (stats != nullptr) {
      *stats = local;
    }
    return false;
  }
  if (voxels_.empty()) {
    const Sophus::SE3f T = initial_guess;
    // First map insert: every point of the first scan is added.
    for (const Eigen::Vector3f& p : points) {
      insertPoint(T * p);
    }
    last_world_.clear();
    last_world_intensity_.clear();
    for (const ScanPoint& p : sampled) {
      last_world_.push_back(T * p.p);
      last_world_intensity_.push_back(p.intensity);
    }
    prev_pose_ = last_pose_;
    prev_stamp_ = last_stamp_;
    last_pose_ = T;
    last_stamp_ = scan.stamp;
    have_prev_ = have_last_;
    have_last_ = true;
    if (pose != nullptr) {
      *pose = T;
    }
    if (stats != nullptr) {
      local.voxels = voxels_.size();
      *stats = local;
    }
    return true;
  }

  // Point-to-point ICP: nearest-point correspondences and an SVD solve.
  Sophus::SE3f T = initial_guess;
  int used = 0;
  float fitness = 0.f;
  Eigen::Vector4f centroid_ok = Eigen::Vector4f::Zero();
  for (int iter = 0; iter < options_.max_iterations + 4; ++iter) {
    const float gate = iter == 0 ? 2.0f : (iter == 1 ? 1.0f : (iter < 4 ? 0.5f : 0.3f));
    std::vector<Eigen::Vector3f> src;
    std::vector<Eigen::Vector3f> dst;
    src.reserve(sampled.size());
    dst.reserve(sampled.size());
    int near = 0;
    int with_normal = 0;
    for (const ScanPoint& sp : sampled) {
      const Eigen::Vector3f q = T * sp.p;
      const Nearest nearest = nearestPoint(q, gate);
      if (!nearest.ok) {
        continue;
      }
      ++near;
      (void)with_normal;
      src.push_back(sp.p);
      dst.push_back(nearest.centroid);
    }
    if (iter == 0) {
      local.near = near;
      local.planes = with_normal;
      // First-iteration diagnostic offset.
      Eigen::Vector3f s_mean = Eigen::Vector3f::Zero();
      Eigen::Vector3f d_mean = Eigen::Vector3f::Zero();
      for (std::size_t i = 0; i < src.size(); ++i) {
        s_mean += src[i];
        d_mean += dst[i];
      }
      if (!src.empty()) {
        local.std0 = (s_mean / static_cast<float>(src.size()) -
                      d_mean / static_cast<float>(src.size()))
                         .norm();
      }
    }
    if (src.size() < 50) {
      used = static_cast<int>(src.size());
      break;
    }
    // Source and target centroids.
    Eigen::Vector3f cs = Eigen::Vector3f::Zero();
    Eigen::Vector3f cd = Eigen::Vector3f::Zero();
    for (std::size_t i = 0; i < src.size(); ++i) {
      cs += src[i];
      cd += dst[i];
    }
    cs /= static_cast<float>(src.size());
    cd /= static_cast<float>(src.size());
    Eigen::Matrix3f H = Eigen::Matrix3f::Zero();
    for (std::size_t i = 0; i < src.size(); ++i) {
      H += (src[i] - cs) * (dst[i] - cd).transpose();
    }
    Eigen::JacobiSVD<Eigen::Matrix3f> svd(H, Eigen::ComputeFullU | Eigen::ComputeFullV);
    Eigen::Matrix3f U = svd.matrixU();
    Eigen::Matrix3f V = svd.matrixV();
    Eigen::Matrix3f R = V * U.transpose();
    if (R.determinant() < 0.f) {
      Eigen::Matrix3f D = Eigen::Matrix3f::Identity();
      D(2, 2) = -1.f;
      R = V * D * U.transpose();
    }
    const Eigen::Vector3f t = cd - R * cs;
    const Sophus::SE3f next(Eigen::Quaternionf(R).normalized(), t);
    const float step = (next.inverse() * T).log().norm();
    T = next;
    used = static_cast<int>(src.size());
    double sum_abs = 0.0;
    for (std::size_t i = 0; i < src.size(); ++i) {
      const Eigen::Vector3f q = T * src[i];
      const Nearest nearest = nearestPoint(q, gate);
      if (nearest.ok) {
        sum_abs += (q - nearest.centroid).norm();
      }
    }
    fitness = static_cast<float>(sum_abs / std::max<std::size_t>(src.size(), 1));
    centroid_ok = Eigen::Vector4f(T.translation().x(), T.translation().y(),
                                  T.translation().z(), step);
    if (step < 5e-3f) {
      break;
    }
  }
  // Builds the window's point-to-plane correspondences from the final ICP pose
  // and the map before this scan is inserted.
  if (!sampled.empty() && options_.max_window_points > 0) {
    const std::size_t cap = static_cast<std::size_t>(options_.max_window_points);
    const std::size_t stride = std::max<std::size_t>(1, sampled.size() / cap);
    last_plane_.reserve(cap);
    for (std::size_t i = 0; i < sampled.size() && last_plane_.size() < cap; i += stride) {
      const ScanPoint& sp = sampled[i];
      Eigen::Vector3f normal;
      if (!rangeImageNormal(points, range_image, sp.ring, sp.col, &normal)) {
        continue;
      }
      const Eigen::Vector3f world = T * sp.p;
      const Nearest nearest = nearestPoint(world, 0.5f);
      if (!nearest.ok) {
        continue;
      }
      LidarPlanePoint correspondence;
      correspondence.point = sp.p;
      correspondence.target = nearest.centroid;
      correspondence.normal = normal;
      last_plane_.push_back(correspondence);
    }
  }

  const bool keyframe =
      !have_insert_ || (T.translation() - last_insert_pose_.translation()).norm() > 0.5f ||
      (last_insert_pose_.inverse() * T).so3().log().norm() > 0.035f;
  if (keyframe) {
    if (voxels_.size() >= options_.max_voxels) {
      trimMap(T.translation());
    }
    for (const Eigen::Vector3f& p : points) {
      insertPoint(T * p);
    }
    last_insert_pose_ = T;
    have_insert_ = true;
  }
  last_world_.clear();
  last_world_intensity_.clear();
  last_world_.reserve(sampled.size());
  last_world_intensity_.reserve(sampled.size());
  for (const ScanPoint& p : sampled) {
    last_world_.push_back(T * p.p);
    last_world_intensity_.push_back(p.intensity);
  }

  prev_pose_ = last_pose_;
  prev_stamp_ = last_stamp_;
  last_pose_ = T;
  last_stamp_ = scan.stamp;
  have_prev_ = have_last_;
  have_last_ = true;
  local.matched = used;
  local.fitness = fitness;
  local.voxels = voxels_.size();
  if (pose != nullptr) {
    *pose = T;
  }
  if (stats != nullptr) {
    *stats = local;
  }
  return used >= 30;
}

}  // namespace gio
