#pragma once

#include "common/types.h"

#include <cstdint>
#include <functional>
#include <string>
#include <vector>

namespace jo {

/// A ROS1 bag v2 connection record.
struct BagConnection {
  std::uint32_t id = 0;
  std::string topic;
  std::string type;
  std::string message_definition;
};

/// Summary of one bag file, without decoding any payload.
struct BagInfo {
  bool valid = false;
  std::string path;
  std::vector<BagConnection> connections;
  /// Message count per connection id.
  std::vector<std::pair<std::uint32_t, std::size_t>> message_counts;
  std::uint64_t chunk_count = 0;
  std::uint64_t file_size = 0;
};

/// Minimal ROS1 bag v2 reader.
/// Supports uncompressed chunks; compressed chunks are not supported.
class BagReader {
 public:
  /// Scan connections, counts and sizes without decoding payloads.
  static bool inspect(const std::string& path, BagInfo* out, std::string* error);

/// Read image messages matching `topic` (empty selects the first image topic).
/// `max_frames` 0 means no limit; dimensions are read from the JPEG stream.
  static bool readImages(const std::string& path, const std::string& topic,
                         std::size_t max_frames, std::vector<ImageFrame>* out,
                         std::string* error);

/// Read images starting at `first_frame`, dropping earlier messages.
  static bool readImages(const std::string& path, const std::string& topic,
                         std::size_t first_frame, std::size_t count,
                         std::vector<ImageFrame>* out, std::string* error);

/// Read raw messages for `topic` and pass each to `on_message`.
/// `on_message` receives (stamp, payload, size) and returns false to stop.
  static bool readRaw(const std::string& path, const std::string& topic, std::size_t max_messages,
                      const std::function<bool(double, const std::uint8_t*, std::size_t)>& on_message,
                      std::size_t* delivered, std::string* error);
};

/// Location of one image message from the bag index.
struct BagImageLocation {
  double time = 0.0;                ///< message header stamp, seconds
  std::uint64_t chunk_data_offset = 0;  ///< file offset of the chunk's data
  std::uint32_t offset_in_chunk = 0;    ///< message offset inside that data
};

/// Image index of one bag: message locations in time order.
struct BagImageIndex {
  std::string path;
  std::string topic;
  std::uint32_t connection = 0;
  /// True when the bag's chunks are uncompressed.
  bool readable = false;
  /// In time order.  `chunk_data_offset + offset_in_chunk` is the message.
  std::vector<BagImageLocation> entries;
};

/// Index images for `topic` (empty selects the first image topic).
/// Does not read message payloads.
bool indexBagImages(const std::string& path, const std::string& topic,
                    BagImageIndex* out, std::string* error);

/// Cached version of indexBagImages using `cache_dir` for the index file.
/// Empty `cache_dir` disables the cache.
bool indexBagImagesCached(const std::string& path, const std::string& topic,
                          const std::string& cache_dir, BagImageIndex* out,
                          std::string* error);

/// Read one image located by an index entry.
bool readBagImage(const std::string& path, const BagImageIndex& index,
                  std::size_t frame, ImageFrame* out, std::string* error);

/// Read width, height and components from a JPEG stream.
bool jpegDimensions(const std::uint8_t* data, std::size_t size, int* width,
                    int* height, int* components);

}  // namespace jo
