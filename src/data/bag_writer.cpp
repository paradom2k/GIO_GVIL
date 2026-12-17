#include "data/bag_writer.h"

#include <cmath>
#include <cstring>

namespace jo {
namespace {

constexpr char kBagMagic[] = "#ROSBAG V2.0\n";
constexpr std::size_t kBagMagicLength = 13;

void appendU32(std::vector<std::uint8_t>* out, std::uint32_t value) {
  out->push_back(static_cast<std::uint8_t>(value & 0xFFu));
  out->push_back(static_cast<std::uint8_t>((value >> 8) & 0xFFu));
  out->push_back(static_cast<std::uint8_t>((value >> 16) & 0xFFu));
  out->push_back(static_cast<std::uint8_t>((value >> 24) & 0xFFu));
}

void appendU64(std::vector<std::uint8_t>* out, std::uint64_t value) {
  for (int i = 0; i < 8; ++i) {
    out->push_back(static_cast<std::uint8_t>((value >> (8 * i)) & 0xFFu));
  }
}

void appendBytes(std::vector<std::uint8_t>* out, const void* data, std::size_t size) {
  if (size == 0) {
    return;
  }
  const std::uint8_t* bytes = static_cast<const std::uint8_t*>(data);
  out->insert(out->end(), bytes, bytes + size);
}

/// One bag header field: uint32 length, then "name=value" with the value's raw bytes.
void appendField(std::vector<std::uint8_t>* header, const std::string& name, const void* value,
                 std::size_t size) {
  std::string field = name + "=";
  appendU32(header, static_cast<std::uint32_t>(field.size() + size));
  appendBytes(header, field.data(), field.size());
  appendBytes(header, value, size);
}

void appendStringField(std::vector<std::uint8_t>* header, const std::string& name,
                       const std::string& value) {
  appendField(header, name, value.data(), value.size());
}

void appendU32Field(std::vector<std::uint8_t>* header, const std::string& name,
                    std::uint32_t value) {
  std::vector<std::uint8_t> raw;
  appendU32(&raw, value);
  appendField(header, name, raw.data(), raw.size());
}

void appendU64Field(std::vector<std::uint8_t>* header, const std::string& name,
                    std::uint64_t value) {
  std::vector<std::uint8_t> raw;
  appendU64(&raw, value);
  appendField(header, name, raw.data(), raw.size());
}

/// A length-prefixed string, ROS serialization style.
void appendRosString(std::vector<std::uint8_t>* out, const std::string& value) {
  appendU32(out, static_cast<std::uint32_t>(value.size()));
  appendBytes(out, value.data(), value.size());
}

void stampParts(double stamp, std::uint32_t* secs, std::uint32_t* nsecs) {
  double whole = std::floor(stamp);
  double fraction = stamp - whole;
  if (fraction < 0.0) {
    fraction += 1.0;
    whole -= 1.0;
  }
  std::uint32_t s = static_cast<std::uint32_t>(whole);
  std::uint32_t ns = static_cast<std::uint32_t>(std::llround(fraction * 1.0e9));
  if (ns >= 1000000000u) {
    ++s;
    ns -= 1000000000u;
  }
  *secs = s;
  *nsecs = ns;
}

}  // namespace

BagWriter::~BagWriter() {
  if (file_ != nullptr) {
    std::fclose(file_);
    file_ = nullptr;
  }
}

bool BagWriter::writeBytes(const void* data, std::size_t size, std::string* error) {
  if (size == 0) {
    return true;
  }
  if (file_ == nullptr) {
    if (error != nullptr) {
      *error = "bag writer is not open";
    }
    return false;
  }
  if (std::fwrite(data, 1, size, file_) != size) {
    if (error != nullptr) {
      *error = "cannot write " + path_;
    }
    return false;
  }
  return true;
}

bool BagWriter::writeTopLevelRecord(const std::vector<std::uint8_t>& header, std::string* error) {
  const std::uint32_t header_size = static_cast<std::uint32_t>(header.size());
  const std::uint32_t data_size = 0;
  std::vector<std::uint8_t> prefix;
  appendU32(&prefix, header_size);
  if (!writeBytes(prefix.data(), prefix.size(), error)) {
    return false;
  }
  if (!writeBytes(header.data(), header.size(), error)) {
    return false;
  }
  std::vector<std::uint8_t> suffix;
  appendU32(&suffix, data_size);
  return writeBytes(suffix.data(), suffix.size(), error);
}

void BagWriter::appendConnectionToChunk(std::uint32_t id, const std::string& topic,
                                        const std::string& type) {
  std::vector<std::uint8_t> header;
  appendField(&header, "op", "\x07", 1);
  appendU32Field(&header, "conn", id);
  appendStringField(&header, "topic", topic);
  appendStringField(&header, "type", type);
  if (type.find("CompressedImage") != std::string::npos) {
    appendStringField(&header, "md5sum", "8f7a12909da2c9d3332d540a0977563f");
    appendStringField(&header, "message_definition",
                      "Header header\nstring format\nuint8[] data\n");
  }
  appendU32(&chunk_, static_cast<std::uint32_t>(header.size()));
  appendBytes(&chunk_, header.data(), header.size());
  appendU32(&chunk_, 0);  // connection records carry no data
}

bool BagWriter::open(const std::string& path, std::string* error) {
  if (file_ != nullptr) {
    if (error != nullptr) {
      *error = "bag writer already open";
    }
    return false;
  }
  path_ = path;
  file_ = std::fopen(path.c_str(), "wb");
  if (file_ == nullptr) {
    if (error != nullptr) {
      *error = "cannot create " + path;
    }
    return false;
  }
  chunk_.clear();
  images_ = 0;
  sequence_ = 0;
  std::setvbuf(file_, nullptr, _IOFBF, 1 << 20);
  if (!writeBytes(kBagMagic, kBagMagicLength, error)) {
    return false;
  }
  return true;
}

bool BagWriter::addConnection(std::uint32_t id, const std::string& topic, const std::string& type,
                              std::string* error) {
  std::vector<std::uint8_t> header;
  appendField(&header, "op", "\x07", 1);
  appendU32Field(&header, "conn", id);
  appendStringField(&header, "topic", topic);
  appendStringField(&header, "type", type);
  if (type.find("CompressedImage") != std::string::npos) {
    appendStringField(&header, "md5sum", "8f7a12909da2c9d3332d540a0977563f");
    appendStringField(&header, "message_definition",
                      "Header header\nstring format\nuint8[] data\n");
  }
  if (!writeTopLevelRecord(header, error)) {
    return false;
  }
  appendConnectionToChunk(id, topic, type);
  return true;
}

bool BagWriter::addImage(std::uint32_t connection, double stamp, const std::string& format,
                         const std::uint8_t* data, std::size_t size, std::string* error) {
  if (file_ == nullptr) {
    if (error != nullptr) {
      *error = "bag writer is not open";
    }
    return false;
  }
  if (size > 0xFFFFFFFFu) {
    if (error != nullptr) {
      *error = "an image is larger than 4 GiB";
    }
    return false;
  }
  std::uint32_t secs = 0;
  std::uint32_t nsecs = 0;
  stampParts(stamp, &secs, &nsecs);

  std::vector<std::uint8_t> message;
  appendU32(&message, sequence_);
  appendU32(&message, secs);
  appendU32(&message, nsecs);
  appendRosString(&message, std::string());  // frame_id
  appendRosString(&message, format);
  appendU32(&message, static_cast<std::uint32_t>(size));
  appendBytes(&message, data, size);

  std::vector<std::uint8_t> header;
  appendField(&header, "op", "\x02", 1);
  appendU32Field(&header, "conn", connection);
  const std::uint64_t stamp_ns =
      static_cast<std::uint64_t>(secs) * 1000000000ull + static_cast<std::uint64_t>(nsecs);
  appendU64Field(&header, "time", stamp_ns);

  appendU32(&chunk_, static_cast<std::uint32_t>(header.size()));
  appendBytes(&chunk_, header.data(), header.size());
  appendU32(&chunk_, static_cast<std::uint32_t>(message.size()));
  appendBytes(&chunk_, message.data(), message.size());

  ++sequence_;
  ++images_;
  return true;
}

bool BagWriter::close(std::string* error) {
  if (file_ == nullptr) {
    return true;
  }
  if (chunk_.size() > 0xFFFFFFFFu) {
    if (error != nullptr) {
      *error = "a bag chunk is larger than 4 GiB; use fewer frames per bag";
    }
    std::fclose(file_);
    file_ = nullptr;
    return false;
  }

  std::vector<std::uint8_t> header;
  appendField(&header, "op", "\x05", 1);
  appendStringField(&header, "compression", "none");
  appendU32Field(&header, "size", static_cast<std::uint32_t>(chunk_.size()));

  std::vector<std::uint8_t> prefix;
  appendU32(&prefix, static_cast<std::uint32_t>(header.size()));
  bool ok = writeBytes(prefix.data(), prefix.size(), error);
  ok = ok && writeBytes(header.data(), header.size(), error);
  std::vector<std::uint8_t> size;
  appendU32(&size, static_cast<std::uint32_t>(chunk_.size()));
  ok = ok && writeBytes(size.data(), size.size(), error);
  ok = ok && writeBytes(chunk_.data(), chunk_.size(), error);

  if (std::fflush(file_) != 0) {
    if (error != nullptr) {
      *error = "cannot flush " + path_;
    }
    ok = false;
  }
  if (std::fclose(file_) != 0) {
    if (error != nullptr) {
      *error = "cannot close " + path_;
    }
    ok = false;
  }
  file_ = nullptr;
  chunk_.clear();
  chunk_.shrink_to_fit();
  return ok;
}

}  // namespace jo
