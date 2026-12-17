#include "lidar/lidar_scan.h"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <fstream>
#include <sstream>

namespace gio {

bool listLidarScans(const std::string& dir, std::vector<std::pair<double, std::string>>* out,
                    std::string* error) {
  out->clear();
  const std::string stamps = dir + "/timestamps.txt";
  std::ifstream in(stamps);
  if (!in) {
    if (error != nullptr) {
      *error = "cannot open " + stamps;
    }
    return false;
  }
  std::string line;
  while (std::getline(in, line)) {
    if (line.empty() || line[0] == '#') {
      continue;
    }
    // `time,file` or whitespace-separated fields.
    const std::size_t comma = line.find(',');
    std::string time_text;
    std::string file_text;
    if (comma != std::string::npos) {
      time_text = line.substr(0, comma);
      file_text = line.substr(comma + 1);
    } else {
      std::istringstream fields(line);
      fields >> time_text >> file_text;
    }
    // Trims surrounding whitespace.
    auto trim = [](std::string s) {
      const std::size_t a = s.find_first_not_of(" \t\r\n");
      if (a == std::string::npos) {
        return std::string();
      }
      const std::size_t b = s.find_last_not_of(" \t\r\n");
      return s.substr(a, b - a + 1);
    };
    time_text = trim(time_text);
    file_text = trim(file_text);
    if (time_text.empty() || file_text.empty()) {
      continue;
    }
    out->emplace_back(std::atof(time_text.c_str()), dir + "/data/" + file_text);
  }
  std::sort(out->begin(), out->end(),
            [](const std::pair<double, std::string>& a, const std::pair<double, std::string>& b) {
              return a.first < b.first;
            });
  if (out->empty()) {
    if (error != nullptr) {
      *error = "no scans listed in " + stamps;
    }
    return false;
  }
  return true;
}

bool loadGreatLidarScan(const std::string& path, float min_range, float max_range, LidarScan* scan,
                        std::string* error) {
  std::FILE* f = std::fopen(path.c_str(), "rb");
  if (f == nullptr) {
    if (error != nullptr) {
      *error = "cannot open " + path;
    }
    return false;
  }
  std::fseek(f, 0, SEEK_END);
  const long bytes = std::ftell(f);
  std::fseek(f, 0, SEEK_SET);
  const std::size_t kRecord = 22;
  const std::size_t count = static_cast<std::size_t>(bytes < 0 ? 0 : bytes) / kRecord;
  std::vector<unsigned char> raw(count * kRecord);
  const std::size_t got = std::fread(raw.data(), 1, raw.size(), f);
  std::fclose(f);
  if (got != raw.size()) {
    if (error != nullptr) {
      *error = "short read from " + path;
    }
    return false;
  }
  scan->path = path;
  scan->points.clear();
  scan->points.reserve(count);
  for (std::size_t i = 0; i < count; ++i) {
    const unsigned char* r = &raw[i * kRecord];
    float xyz[3];
    float intensity = 0.f;
    float rel_time = 0.f;
    std::uint16_t ring = 0;
    std::memcpy(xyz, r, 12);
    std::memcpy(&intensity, r + 12, 4);
    std::memcpy(&ring, r + 16, 2);
    std::memcpy(&rel_time, r + 18, 4);
    const float rng = std::sqrt(xyz[0] * xyz[0] + xyz[1] * xyz[1] + xyz[2] * xyz[2]);
    if (!std::isfinite(xyz[0]) || !std::isfinite(xyz[1]) || !std::isfinite(xyz[2])) {
      continue;
    }
    if (rng < min_range || rng > max_range) {
      continue;
    }
    LidarPoint point;
    point.p = Eigen::Vector3f(xyz[0], xyz[1], xyz[2]);
    point.intensity = intensity;
    point.ring = ring;
    point.rel_time = rel_time;
    scan->points.push_back(point);
  }
  return true;
}

}  // namespace gio
