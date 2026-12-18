#include "lidar/cloud_io.h"

#include <iterator>

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <ctime>
#include <fstream>
#include <iomanip>
#include <sstream>
#include <string>

#ifdef _WIN32
#include <direct.h>
#include <io.h>
#else
#include <sys/stat.h>
#endif

namespace gio {
namespace {

bool ensureDirectory(const std::string& path) {
  if (path.empty()) {
    return false;
  }
#ifdef _WIN32
  if (_mkdir(path.c_str()) == 0) {
    return true;
  }
#else
  if (mkdir(path.c_str(), 0755) == 0) {
    return true;
  }
#endif
  // Succeeds when the directory already exists.
  std::ifstream probe(path + "/.probe");
  (void)probe;
#ifdef _WIN32
  return _access(path.c_str(), 0) == 0;
#else
  return access(path.c_str(), F_OK) == 0;
#endif
}

std::string joinPath(const std::string& a, const std::string& b) {
  if (a.empty()) {
    return b;
  }
  if (a.back() == '/' || a.back() == '\\') {
    return a + b;
  }
  return a + "/" + b;
}

std::string timestamp() {
  const std::time_t now = std::time(nullptr);
  std::tm local{};
#ifdef _WIN32
  localtime_s(&local, &now);
#else
  localtime_r(&now, &local);
#endif
  char buffer[32];
  std::strftime(buffer, sizeof(buffer), "%Y%m%d_%H%M%S", &local);
  return buffer;
}

void intensityColor(float v, float* r, float* g, float* b) {
  struct Stop {
    float t, r, g, b;
  };
  static const Stop kStops[] = {
      {0.00f, 0.04f, 0.22f, 0.05f}, {0.18f, 0.12f, 0.65f, 0.10f},
      {0.34f, 0.70f, 0.62f, 0.06f}, {0.55f, 1.00f, 0.42f, 0.05f},
      {0.80f, 0.94f, 0.90f, 0.86f}, {1.00f, 1.00f, 0.06f, 0.85f},
  };
  const int n = static_cast<int>(sizeof(kStops) / sizeof(kStops[0]));
  if (v <= kStops[0].t) {
    *r = kStops[0].r; *g = kStops[0].g; *b = kStops[0].b;
    return;
  }
  for (int i = 1; i < n; ++i) {
    if (v <= kStops[i].t) {
      const float u = (v - kStops[i - 1].t) / (kStops[i].t - kStops[i - 1].t);
      *r = kStops[i - 1].r + u * (kStops[i].r - kStops[i - 1].r);
      *g = kStops[i - 1].g + u * (kStops[i].g - kStops[i - 1].g);
      *b = kStops[i - 1].b + u * (kStops[i].b - kStops[i - 1].b);
      return;
    }
  }
  *r = kStops[n - 1].r; *g = kStops[n - 1].g; *b = kStops[n - 1].b;
}

std::uint32_t packedRgb(float intensity) {
  float r = 0.0f, g = 0.0f, b = 0.0f;
  intensityColor(std::max(0.0f, std::min(1.0f, intensity / 70.0f)), &r, &g, &b);
  const std::uint32_t ri = static_cast<std::uint32_t>(std::lround(std::max(0.0f, std::min(1.0f, r)) * 255.0f));
  const std::uint32_t gi = static_cast<std::uint32_t>(std::lround(std::max(0.0f, std::min(1.0f, g)) * 255.0f));
  const std::uint32_t bi = static_cast<std::uint32_t>(std::lround(std::max(0.0f, std::min(1.0f, b)) * 255.0f));
  return (ri << 16) | (gi << 8) | bi;
}

}  // namespace

void CloudAccumulator::add(const Eigen::Vector3d& p, float intensity) {
  if (!p.allFinite()) {
    return;
  }
  const Eigen::Vector3d coord = p;
  const auto voxelKey = [this](const Eigen::Vector3d& q) {
    const long long ix = static_cast<long long>(std::floor(q.x() / voxel_));
    const long long iy = static_cast<long long>(std::floor(q.y() / voxel_));
    const long long iz = static_cast<long long>(std::floor(q.z() / voxel_));
    return static_cast<std::uint64_t>(ix * 73856093LL) ^
           static_cast<std::uint64_t>(iy * 19349663LL) ^
           static_cast<std::uint64_t>(iz * 83492791LL);
  };
  for (int attempt = 0; attempt < 4 && points_.size() >= max_points_; ++attempt) {
    voxel_ *= 2.0;
    keys_.clear();
    std::vector<CloudPoint> merged;
    merged.reserve(points_.size() / 2 + 1);
    keys_.reserve(points_.size() / 2 + 1);
    for (const CloudPoint& old_point : points_) {
      const std::uint64_t key = voxelKey(old_point.p.cast<double>());
      if (keys_.emplace(key, merged.size()).second) {
        merged.push_back(old_point);
      }
    }
    points_.swap(merged);
  }
  if (points_.size() >= max_points_) {
    return;
  }
  const std::uint64_t key = voxelKey(coord);
  if (keys_.emplace(key, points_.size()).second) {
    CloudPoint point;
    point.p = coord.cast<float>();
    point.intensity = intensity;
    points_.push_back(point);
  }
}

std::string configStem(const std::string& path) {
  std::string stem = path;
  const std::size_t slash = stem.find_last_of("/\\");
  if (slash != std::string::npos) {
    stem = stem.substr(slash + 1);
  }
  const std::size_t dot = stem.find_last_of('.');
  if (dot != std::string::npos) {
    stem = stem.substr(0, dot);
  }
  return stem.empty() ? std::string("run") : stem;
}

std::string cloudRunDirectory(const std::string& repo_root, const std::string& configured,
                              const std::string& config_stem, std::string* error) {
  if (configured.empty()) {
    return std::string();
  }
  std::string base = configured;
  const bool absolute = base.size() >= 2 && base[1] == ':' ||
                        (!base.empty() && (base[0] == '/' || base[0] == '\\'));
  if (!absolute) {
    base = joinPath(repo_root, base);
  }
  if (!ensureDirectory(base)) {
    if (error != nullptr) {
      *error = "cannot create cloud directory " + base;
    }
    return std::string();
  }
  const std::string directory = joinPath(base, config_stem + "_" + timestamp());
  if (!ensureDirectory(directory)) {
    if (error != nullptr) {
      *error = "cannot create cloud run directory " + directory;
    }
    return std::string();
  }
  return directory;
}

bool writeCloudMap(const std::string& directory, const CloudAccumulator& cloud,
                   const CloudOutputInfo& info, std::string* error) {
  if (directory.empty()) {
    if (error != nullptr) {
      *error = "empty cloud directory";
    }
    return false;
  }
  if (cloud.empty()) {
    if (error != nullptr) {
      *error = "the cloud has no points";
    }
    return false;
  }
  const std::string pcd_path = joinPath(directory, "map.pcd");
  std::ofstream out(pcd_path, std::ios::binary);
  if (!out) {
    if (error != nullptr) {
      *error = "cannot write " + pcd_path;
    }
    return false;
  }
  const std::size_t n = cloud.size();
  out << "VERSION .7\n"
      << "FIELDS x y z intensity rgb\n"
      << "SIZE 4 4 4 4 4\n"
      << "TYPE F F F F F\n"
      << "COUNT 1 1 1 1 1\n"
      << "WIDTH " << n << "\n"
      << "HEIGHT 1\n"
      << "VIEWPOINT 0 0 0 1 0 0 0\n"
      << "POINTS " << n << "\n"
      << "DATA binary\n";
  float min_intensity = 1.0e30f;
  float max_intensity = -1.0e30f;
  for (const CloudPoint& point : cloud.points()) {
    const float xyz[4] = {point.p.x(), point.p.y(), point.p.z(), point.intensity};
    out.write(reinterpret_cast<const char*>(xyz), sizeof(xyz));
    const std::uint32_t rgb = packedRgb(point.intensity);
    // PCL's RGB convention: the 0x00RRGGBB bits carried in a float field.
    float rgb_float = 0.0f;
    std::memcpy(&rgb_float, &rgb, sizeof(rgb_float));
    out.write(reinterpret_cast<const char*>(&rgb_float), sizeof(rgb_float));
    min_intensity = std::min(min_intensity, point.intensity);
    max_intensity = std::max(max_intensity, point.intensity);
  }
  out.close();
  if (!out) {
    if (error != nullptr) {
      *error = "failed while writing " + pcd_path;
    }
    return false;
  }

  const std::string json_path = joinPath(directory, "map.json");
  std::ofstream json(json_path);
  if (!json) {
    if (error != nullptr) {
      *error = "cannot write " + json_path;
    }
    return false;
  }
  json << std::fixed << std::setprecision(6);
  json << "{\n"
       << "  \"format\": \"PCD binary, fields x y z intensity rgb (rgb is PCL float-packed)\",\n"
       << "  \"frame\": \"" << info.frame << "\",\n"
       << "  \"origin_ecef\": [" << info.origin_ecef.x() << ", " << info.origin_ecef.y()
       << ", " << info.origin_ecef.z() << "],\n"
       << "  \"config\": \"" << info.config << "\",\n"
       << "  \"mode\": \"" << info.mode << "\",\n"
       << "  \"points\": " << n << ",\n"
       << "  \"intensity_min\": " << min_intensity << ",\n"
       << "  \"intensity_max\": " << max_intensity << ",\n"
       << "  \"cell_size\": " << cloud.voxel() << ",\n"
       << "  \"created\": \"" << timestamp() << "\"\n"
       << "}\n";
  json.close();
  if (!json) {
    if (error != nullptr) {
      *error = "failed while writing " + json_path;
    }
    return false;
  }
  return true;
}

}  // namespace gio

bool loadCloudMap(const std::string& pcd_path, CloudMap* map, std::string* error) {
  std::ifstream in(pcd_path.c_str(), std::ios::binary);
  if (!in) {
    if (error != nullptr) *error = "cannot open " + pcd_path;
    return false;
  }
  std::vector<std::string> fields;
  std::size_t points = 0;
  std::string line;
  std::string data_mode;
  while (std::getline(in, line)) {
    std::istringstream header(line);
    std::string key;
    header >> key;
    if (key == "FIELDS") {
      std::string f;
      while (header >> f) fields.push_back(f);
    } else if (key == "POINTS") {
      header >> points;
    } else if (key == "DATA") {
      header >> data_mode;
      break;
    }
  }
  if (fields.empty() || points == 0 || data_mode != "binary") {
    if (error != nullptr) *error = "unsupported PCD (need FIELDS/POINTS and DATA binary)";
    return false;
  }
  int ix = -1, iy = -1, iz = -1, ii = -1;
  for (std::size_t k = 0; k < fields.size(); ++k) {
    if (fields[k] == "x") ix = static_cast<int>(k);
    if (fields[k] == "y") iy = static_cast<int>(k);
    if (fields[k] == "z") iz = static_cast<int>(k);
    if (fields[k] == "intensity") ii = static_cast<int>(k);
  }
  if (ix < 0 || iy < 0 || iz < 0) {
    if (error != nullptr) *error = "PCD has no x/y/z fields";
    return false;
  }
  const std::size_t stride = fields.size() * sizeof(float);
  std::vector<unsigned char> raw(points * stride);
  in.read(reinterpret_cast<char*>(raw.data()), static_cast<std::streamsize>(raw.size()));
  if (static_cast<std::size_t>(in.gcount()) != raw.size()) {
    if (error != nullptr) *error = "short read from " + pcd_path;
    return false;
  }
  map->points.clear();
  map->intensity.clear();
  map->points.reserve(points);
  map->intensity.reserve(points);
  for (std::size_t p = 0; p < points; ++p) {
    const unsigned char* row = raw.data() + p * stride;
    float v[3];
    std::memcpy(&v[0], row + static_cast<std::size_t>(ix) * sizeof(float), sizeof(float));
    std::memcpy(&v[1], row + static_cast<std::size_t>(iy) * sizeof(float), sizeof(float));
    std::memcpy(&v[2], row + static_cast<std::size_t>(iz) * sizeof(float), sizeof(float));
    float intensity = 0.0f;
    if (ii >= 0) {
      std::memcpy(&intensity, row + static_cast<std::size_t>(ii) * sizeof(float), sizeof(float));
    }
    map->points.emplace_back(v[0], v[1], v[2]);
    map->intensity.push_back(intensity);
  }
  std::string json = pcd_path;
  if (json.size() > 4) json.resize(json.size() - 4);
  json += ".json";
  std::ifstream sidecar(json.c_str());
  if (sidecar) {
    std::string text((std::istreambuf_iterator<char>(sidecar)), std::istreambuf_iterator<char>());
    const std::size_t at = text.find("\"origin_ecef\"");
    if (at != std::string::npos) {
      const std::size_t lb = text.find('[', at);
      if (lb != std::string::npos) {
        std::sscanf(text.c_str() + lb, "[%lf,%lf,%lf]", &map->origin_ecef.x(),
                    &map->origin_ecef.y(), &map->origin_ecef.z());
      }
    }
  }
  return true;
}

