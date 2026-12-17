#pragma once

#include <cstdint>
#include <cstdio>
#include <string>
#include <utility>
#include <vector>

namespace jo {

/// Minimal ROS1 bag v2 writer for image bags.
/// Emits one connection per camera and one uncompressed chunk.
class BagWriter {
 public:
  BagWriter() = default;
  ~BagWriter();
  BagWriter(const BagWriter&) = delete;
  BagWriter& operator=(const BagWriter&) = delete;

  bool open(const std::string& path, std::string* error);
  bool addConnection(std::uint32_t id, const std::string& topic, const std::string& type,
                     std::string* error);
  /// Append one compressed-image message ("jpeg" or "png").
  bool addImage(std::uint32_t connection, double stamp, const std::string& format,
                const std::uint8_t* data, std::size_t size, std::string* error);
  bool close(std::string* error);

  const std::string& path() const { return path_; }
  std::size_t images() const { return images_; }

 private:
  bool writeBytes(const void* data, std::size_t size, std::string* error);
  bool writeTopLevelRecord(const std::vector<std::uint8_t>& header, std::string* error);
  void appendConnectionToChunk(std::uint32_t id, const std::string& topic, const std::string& type);

  FILE* file_ = nullptr;
  std::string path_;
  std::vector<std::uint8_t> chunk_;
  std::size_t images_ = 0;
  std::uint32_t sequence_ = 0;
};

}  // namespace jo
