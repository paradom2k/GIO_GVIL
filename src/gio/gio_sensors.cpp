#include "gio_sensors.h"

#include "gio_files.h"

#include "data/bag_reader.h"

#include "common/log.h"

#include <opencv2/imgcodecs.hpp>
#include <opencv2/imgproc.hpp>

#include <algorithm>
#include <cmath>
#include <cstdlib>
#include <cstring>
#include <fstream>
#include <sstream>

namespace gio {
namespace {

/// Directory or manifest for a camera's frames.
bool imageSourceOf(const Conf& conf, bool right, std::string* directory, std::string* manifest,
                   std::string* error) {
  // Right camera: explicit right dir, or left dir with `cam0` swapped for `cam1`.
  if (!right) {
    *directory = conf.images_dir.empty() ? conf.images : conf.images_dir;
    *manifest = conf.images_manifest;
    return true;
  }
  *directory = conf.images_right_dir.empty() ? conf.images_right : conf.images_right_dir;
  *manifest = conf.images_manifest_right;
  if (!directory->empty() || !manifest->empty()) {
    return true;
  }
  // Derive from the left.
  const std::string left_dir = conf.images_dir.empty() ? conf.images : conf.images_dir;
  if (left_dir.empty()) {
    if (error != nullptr) {
      *error = "the stereo mode needs the right camera's images: name `images_right_dir` (or a left "
               "directory whose name contains `cam0`, which is swapped for `cam1`)";
    }
    return false;
  }
  const std::size_t at = left_dir.find("cam0");
  if (at == std::string::npos) {
    if (error != nullptr) {
      *error = "cannot derive the right camera's directory from " + left_dir +
               " (no `cam0` in it) -- name `images_right_dir`";
    }
    return false;
  }
  *directory = left_dir.substr(0, at) + "cam1" + left_dir.substr(at + 4);
  return true;
}

}  // namespace

/// Join a directory and a file name without caring which separator the configuration used.
static std::string joinPath(const std::string& directory, const std::string& name) {
  if (directory.empty()) {
    return name;
  }
  const char last = directory.back();
  if (last == '/' || last == '\\') {
    return directory + name;
  }
  return directory + "/" + name;
}

/// Load the sidecar frame index written by the packer, if present.
static bool loadFrameIndex(const Conf& conf, bool right, std::vector<FrameRef>* out, bool* found,
                           std::string* error) {
  *found = false;
  const bool directory = gio::isDirectory(conf.bag);
  const std::string index_path =
      directory ? joinPath(conf.bag, right ? "right.idx" : "left.idx")
                : conf.bag + (right ? ".right.idx" : ".left.idx");
  if (!gio::isFile(index_path)) {
    return true;
  }
  std::ifstream in(index_path);
  if (!in) {
    if (error != nullptr) {
      *error = "cannot open bag index " + index_path;
    }
    return false;
  }
  std::string line;
  // Accepted index header variants.
  const bool header_ok = std::getline(in, line) &&
                         (line == "# gio stereo bag index v1" ||
                          line == "# ali stereo bag index v1");
  if (!header_ok) {
    if (error != nullptr) {
      *error = "unrecognised bag index header in " + index_path;
    }
    return false;
  }
  std::vector<FrameRef> frames;
  while (std::getline(in, line)) {
    if (line.empty() || line[0] == '#') {
      continue;
    }
    std::istringstream row(line);
    double stamp = 0.0;
    std::string bag_name;
    long long index = -1;
    if (!(row >> stamp >> bag_name >> index) || index < 0) {
      if (error != nullptr) {
        *error = "malformed bag index line in " + index_path + ": " + line;
      }
      return false;
    }
    FrameRef ref;
    ref.stamp = stamp;
    ref.bag_index = static_cast<int>(index);
    ref.bag = directory ? joinPath(conf.bag, bag_name) : conf.bag;
    ref.topic = right ? conf.bag_image_topic_right : conf.bag_image_topic;
    frames.push_back(ref);
  }
  if (frames.empty()) {
    if (error != nullptr) {
      *error = "empty bag index " + index_path;
    }
    return false;
  }
  // Keep only strictly increasing timestamps.
  std::sort(frames.begin(), frames.end(),
            [](const FrameRef& a, const FrameRef& b) { return a.stamp < b.stamp; });
  std::vector<FrameRef> sorted;
  sorted.reserve(frames.size());
  for (const FrameRef& frame : frames) {
    if (sorted.empty() || frame.stamp > sorted.back().stamp) {
      sorted.push_back(frame);
    }
  }
  out->swap(sorted);
  *found = true;
  return true;
}

static void applyBagWindow(const Conf& conf, std::vector<FrameRef>* frames) {
  const std::size_t first = conf.bag_start < 0 ? 0u : static_cast<std::size_t>(conf.bag_start);
  const std::size_t count = conf.bag_frames > 0 ? static_cast<std::size_t>(conf.bag_frames) : 0u;
  if (first == 0 && count == 0) {
    return;
  }
  std::vector<FrameRef> window;
  for (std::size_t i = first; i < frames->size() && (count == 0 || window.size() < count); ++i) {
    window.push_back((*frames)[i]);
  }
  frames->swap(window);
}

/// Bags named by the configuration: a file or every `.bag` in a directory, in playback order.
static bool bagsFor(const std::string& path, std::vector<std::string>* out, std::string* error) {
  out->clear();
  if (gio::isDirectory(path)) {
    return gio::listBagFiles(path, out, error);
  }
  out->push_back(path);
  return true;
}

/// Every frame of `topic` across `bags`, in order, each tagged with the bag and topic it came from.
static bool framesAcrossBags(const std::vector<std::string>& bags, const std::string& topic,
                             std::vector<FrameRef>* out, std::string* error) {
  std::string first_error;
  int empty_bags = 0;
  for (std::size_t b = 0; b < bags.size(); ++b) {
    std::vector<jo::ImageFrame> frames;
    // Skip bags with no frames on the topic; return the first error if none succeed.
    std::string bag_error;
    if (!jo::BagReader::readImages(bags[b], topic, 0, 0, &frames, &bag_error)) {
      if (first_error.empty()) first_error = bag_error;
      ++empty_bags;
      continue;
    }
    if (frames.empty()) {
      ++empty_bags;
      continue;
    }
    for (std::size_t i = 0; i < frames.size(); ++i) {
      FrameRef ref;
      ref.stamp = frames[i].time;
      ref.bag_index = static_cast<int>(i);
      ref.bag = bags[b];
      ref.topic = topic;
      out->push_back(ref);
    }
  }
  // Keep only strictly increasing timestamps.
  std::vector<FrameRef> sorted;
  sorted.reserve(out->size());
  for (std::size_t i = 0; i < out->size(); ++i) {
    if (sorted.empty() || (*out)[i].stamp > sorted.back().stamp) {
      sorted.push_back((*out)[i]);
    }
  }
  out->swap(sorted);
  if (out->empty()) {
    if (error != nullptr) {
      *error = first_error.empty() ? (topic + ": no bag in the source yielded a frame") : first_error;
    }
    return false;
  }
  if (empty_bags > 0) {
    jo::logWarnF("gio: %d of %d bag(s) in the source held nothing on %s", empty_bags,
                 static_cast<int>(bags.size()), topic.c_str());
  }
  return true;
}

bool collectFrames(const Conf& conf, std::vector<FrameRef>* out, std::string* error) {
  out->clear();
  if (conf.image_source == ImageSource::kBag) {
    bool indexed = false;
    if (!loadFrameIndex(conf, false, out, &indexed, error)) {
      return false;
    }
    if (indexed) {
      applyBagWindow(conf, out);
      return !out->empty();
    }
    std::vector<std::string> bags;
    if (!bagsFor(conf.bag, &bags, error)) {
      return false;
    }
    if (bags.size() > 1 || !conf.bag_start || conf.bag_frames) {
      // Multiple bags or a window: read all and apply the window here.
      if (!framesAcrossBags(bags, conf.bag_image_topic, out, error)) {
        return false;
      }
      const std::size_t first = conf.bag_start < 0 ? 0u : static_cast<std::size_t>(conf.bag_start);
      if (first > 0 || conf.bag_frames > 0) {
        const std::size_t count = conf.bag_frames > 0 ? static_cast<std::size_t>(conf.bag_frames) : 0u;
        std::vector<FrameRef> window;
        for (std::size_t i = first; i < out->size() && (count == 0 || window.size() < count); ++i) {
          window.push_back((*out)[i]);
        }
        out->swap(window);
      }
      return !out->empty();
    }
    std::vector<jo::ImageFrame> frames;
    if (!jo::BagReader::readImages(conf.bag, conf.bag_image_topic, 0, 0, &frames, error)) {
      return false;
    }
    for (std::size_t i = 0; i < frames.size(); ++i) {
      FrameRef ref;
      ref.stamp = frames[i].time;
      ref.bag_index = static_cast<int>(i);
      ref.bag = conf.bag;
      ref.topic = conf.bag_image_topic;
      out->push_back(ref);
    }
    return !out->empty();
  }

  std::string directory;
  std::string manifest;
  if (!imageSourceOf(conf, false, &directory, &manifest, error)) {
    return false;
  }
  if (!manifest.empty()) {
    std::vector<ManifestRow> rows;
    if (!readManifest(manifest, std::string(), &rows, error)) {
      return false;
    }
    for (const ManifestRow& row : rows) {
      FrameRef ref;
      ref.stamp = row.stamp;
      ref.path = row.path;
      out->push_back(ref);
    }
  } else {
    std::vector<std::string> files;
    if (!listImages(directory, &files, error)) {
      return false;
    }
    bool timestamps_look_real = true;
    for (const std::string& file : files) {
      FrameRef ref;
      bool looked_like_time = false;
      const double stamp = stampFromFileName(file, &looked_like_time);
      if (!looked_like_time) {
        timestamps_look_real = false;
      }
      ref.stamp = stamp;
      ref.path = file;
      out->push_back(ref);
    }
    if (!timestamps_look_real) {
      // Fall back to camera_fps when file names carry no timestamp.
      if (conf.camera.fps > 0.0) {
        for (std::size_t i = 0; i < out->size(); ++i) {
          (*out)[i].stamp = static_cast<double>(i) / conf.camera.fps;
        }
      } else if (error != nullptr) {
        *error = "the image names carry no timestamp and `camera_fps` is not set, so the frames have no "
                 "clock";
        return false;
      }
    }
  }
  // Directory frames have bag_index -1.
  return !out->empty();
}

bool collectFramesRight(const Conf& conf, std::vector<FrameRef>* out, std::string* error) {
  out->clear();
  if (conf.image_source == ImageSource::kBag) {
    bool indexed = false;
    if (!loadFrameIndex(conf, true, out, &indexed, error)) {
      return false;
    }
    if (indexed) {
      applyBagWindow(conf, out);
      return !out->empty();
    }
    std::vector<std::string> bags;
    if (!bagsFor(conf.bag, &bags, error)) {
      return false;
    }
    if (bags.size() > 1 || !conf.bag_start || conf.bag_frames) {
      // Multiple bags or a window: read all and apply the window here.
      if (!framesAcrossBags(bags, conf.bag_image_topic_right, out, error)) {
        return false;
      }
      const std::size_t first = conf.bag_start < 0 ? 0u : static_cast<std::size_t>(conf.bag_start);
      if (first > 0 || conf.bag_frames > 0) {
        const std::size_t count = conf.bag_frames > 0 ? static_cast<std::size_t>(conf.bag_frames) : 0u;
        std::vector<FrameRef> window;
        for (std::size_t i = first; i < out->size() && (count == 0 || window.size() < count); ++i) {
          window.push_back((*out)[i]);
        }
        out->swap(window);
      }
      return !out->empty();
    }
    std::vector<jo::ImageFrame> frames;
    if (!jo::BagReader::readImages(conf.bag, conf.bag_image_topic_right, 0, 0, &frames, error)) {
      return false;
    }
    for (std::size_t i = 0; i < frames.size(); ++i) {
      FrameRef ref;
      ref.stamp = frames[i].time;
      ref.bag_index = static_cast<int>(i);
      ref.bag = conf.bag;
      ref.topic = conf.bag_image_topic_right;
      out->push_back(ref);
    }
    return !out->empty();
  }

  std::string directory;
  std::string manifest;
  if (!imageSourceOf(conf, true, &directory, &manifest, error)) {
    return false;
  }
  if (!manifest.empty()) {
    std::vector<ManifestRow> rows;
    if (!readManifest(manifest, std::string(), &rows, error)) {
      return false;
    }
    for (const ManifestRow& row : rows) {
      FrameRef ref;
      ref.stamp = row.stamp;
      ref.path = row.path;
      out->push_back(ref);
    }
  } else {
    std::vector<std::string> files;
    if (!listImages(directory, &files, error)) {
      return false;
    }
    bool timestamps_look_real = true;
    for (const std::string& file : files) {
      FrameRef ref;
      bool looked_like_time = false;
      const double stamp = stampFromFileName(file, &looked_like_time);
      if (!looked_like_time) {
        timestamps_look_real = false;
      }
      ref.stamp = stamp;
      ref.path = file;
      out->push_back(ref);
    }
    if (!timestamps_look_real && conf.camera.fps > 0.0) {
      for (std::size_t i = 0; i < out->size(); ++i) {
        (*out)[i].stamp = static_cast<double>(i) / conf.camera.fps;
      }
    }
  }
  return !out->empty();
}

/// Cached frames of one bag topic.
struct BagFrameCacheEntry {
  std::string bag;
  std::string topic;
  std::vector<jo::ImageFrame> frames;
};

/// Cache of up to two bag topics, one for each stereo side.
static std::vector<BagFrameCacheEntry> g_bag_cache;

/// The frame at `index` of `topic` in `bag`, loading the bag if it is not already in hand.
static bool bagFrameAt(const std::string& bag, const std::string& topic, std::size_t index,
                       const jo::ImageFrame** out, std::string* error) {
  for (std::size_t i = 0; i < g_bag_cache.size(); ++i) {
    if (g_bag_cache[i].bag == bag && g_bag_cache[i].topic == topic) {
      if (index >= g_bag_cache[i].frames.size()) {
        if (error != nullptr) {
          *error = "the bag " + bag + " holds " + std::to_string(g_bag_cache[i].frames.size()) +
                   " frame(s) on " + topic + ", and frame " + std::to_string(index) + " was asked for";
        }
        return false;
      }
      *out = &g_bag_cache[i].frames[index];
      return true;
    }
  }

  if (g_bag_cache.size() >= 2) {
    g_bag_cache.erase(g_bag_cache.begin());
  }
  BagFrameCacheEntry entry;
  entry.bag = bag;
  entry.topic = topic;
  if (!jo::BagReader::readImages(bag, topic, 0, 0, &entry.frames, error)) {
    return false;
  }
  if (index >= entry.frames.size()) {
    if (error != nullptr) {
      *error = "the bag " + bag + " holds " + std::to_string(entry.frames.size()) +
               " frame(s) on " + topic + ", and frame " + std::to_string(index) + " was asked for";
    }
    return false;
  }
  g_bag_cache.push_back(std::move(entry));
  *out = &g_bag_cache.back().frames[index];
  return true;
}

bool readFrame(const Conf& conf, const FrameRef& frame, cv::Mat* image, std::string* error) {
  if (frame.bag_index >= 0) {
    // Bag frame: fetch by bag/topic/index; topic comes from the frame ref.
    const std::string topic = !frame.topic.empty()
                                  ? frame.topic
                                  : (!frame.path.empty() ? frame.path : conf.bag_image_topic);
    const std::string& source = frame.bag.empty() ? conf.bag : frame.bag;
    const jo::ImageFrame* one = nullptr;
    if (!bagFrameAt(source, topic, static_cast<std::size_t>(frame.bag_index), &one, error)) {
      return false;
    }
    // Decode either a raw raster or an encoded image.
    const jo::ImageFrame& frame_in_bag = *one;
    if (frame_in_bag.raw_raster) {
      const int step = frame_in_bag.step > 0 ? frame_in_bag.step : frame_in_bag.width;
      if (frame_in_bag.payload.size() <
          static_cast<std::size_t>(step) * static_cast<std::size_t>(frame_in_bag.height)) {
        if (error != nullptr) {
          *error = "the bag's raster at index " + std::to_string(frame.bag_index) +
                   " is shorter than its own geometry";
        }
        return false;
      }
      cv::Mat view(frame_in_bag.height, frame_in_bag.width, CV_8UC1,
                   const_cast<std::uint8_t*>(frame_in_bag.payload.data()),
                   static_cast<std::size_t>(step));
      view.copyTo(*image);
    } else {
      const cv::Mat encoded(1, static_cast<int>(frame_in_bag.payload.size()), CV_8UC1,
                            const_cast<std::uint8_t*>(frame_in_bag.payload.data()));
      *image = cv::imdecode(encoded, cv::IMREAD_GRAYSCALE);
    }
    if (image->empty() && error != nullptr) {
      *error = "the bag's message at index " + std::to_string(frame.bag_index) + " did not decode";
    }
    return !image->empty();
  }
  *image = cv::imread(frame.path, cv::IMREAD_GRAYSCALE);
  if (image->empty() && error != nullptr) {
    *error = "cannot read " + frame.path;
  }
  return !image->empty();
}

/// Convert configured gyro/accel units to SI.
void imuUnitScales(const ImuConf& imu, double* gyro_scale, double* accel_scale) {
  const double kDegToRad = 3.14159265358979323846 / 180.0;
  const double kG = 9.80665;
  const double rate = imu.frequency > 0.0 ? imu.frequency : 1.0;
  switch (imu.angular_unit) {
    case ImuConf::AngularUnit::kRadPerSec:    *gyro_scale = 1.0; break;
    case ImuConf::AngularUnit::kDegPerSec:    *gyro_scale = kDegToRad; break;
    case ImuConf::AngularUnit::kRadPerSample: *gyro_scale = rate; break;
    case ImuConf::AngularUnit::kDegPerSample: *gyro_scale = kDegToRad * rate; break;
  }
  switch (imu.accel_unit) {
    case ImuConf::AccelUnit::kMetresPerSec2:        *accel_scale = 1.0; break;
    case ImuConf::AccelUnit::kG:                    *accel_scale = kG; break;
    case ImuConf::AccelUnit::kMetresPerSecPerSample: *accel_scale = rate; break;
    case ImuConf::AccelUnit::kGPerSample:           *accel_scale = kG * rate; break;
  }
}

bool collectImu(const Conf& conf, std::vector<ImuSample>* out, std::string* error) {
  out->clear();
  if (conf.imu_source == ImuSource::kNone) {
    return true;
  }
  double gyro_scale = 1.0;
  double accel_scale = 1.0;
  imuUnitScales(conf.imu, &gyro_scale, &accel_scale);

  if (conf.imu_source == ImuSource::kFile) {
    std::ifstream in(conf.imu_file);
    if (!in) {
      if (error != nullptr) {
        *error = "cannot open the inertial file " + conf.imu_file;
      }
      return false;
    }
    const std::string kAngular =
        conf.imu.angular_unit == ImuConf::AngularUnit::kDegPerSec ? "deg/s"
        : conf.imu.angular_unit == ImuConf::AngularUnit::kRadPerSample ? "rad/sample"
        : conf.imu.angular_unit == ImuConf::AngularUnit::kDegPerSample ? "deg/sample" : "rad/s";
    const std::string kAccel =
        conf.imu.accel_unit == ImuConf::AccelUnit::kG ? "g"
        : conf.imu.accel_unit == ImuConf::AccelUnit::kMetresPerSecPerSample ? "m/s per sample"
        : conf.imu.accel_unit == ImuConf::AccelUnit::kGPerSample ? "g per sample" : "m/s^2";
    std::size_t reported = 0;
    std::string line;
    while (std::getline(in, line)) {
      if (line.empty() || line[0] == '#') {
        continue;
      }
      // Split fields on commas or whitespace.
      std::vector<double> values;
      std::string field;
      std::string normalised = line;
      for (std::size_t i = 0; i < normalised.size(); ++i) {
        if (normalised[i] == ',') {
          normalised[i] = ' ';
        }
      }
      std::stringstream parser(normalised);
      while (parser >> field) {
        // Skip non-numeric header lines.
        char* end = nullptr;
        const double value = std::strtod(field.c_str(), &end);
        if (end == field.c_str() || *end != '\0') {
          values.clear();
          break;
        }
        values.push_back(value);
      }
      if (values.size() < 7) {
        continue;
      }
      ImuSample sample;
      // Treat large stamps as nanoseconds and convert to seconds.
      sample.stamp = values[0] > 1.0e12 ? values[0] * 1.0e-9 : values[0];
      sample.gyro = cv::Point3f(static_cast<float>(values[1] * gyro_scale),
                                static_cast<float>(values[2] * gyro_scale),
                                static_cast<float>(values[3] * gyro_scale));
      sample.accel = cv::Point3f(static_cast<float>(values[4] * accel_scale),
                                 static_cast<float>(values[5] * accel_scale),
                                 static_cast<float>(values[6] * accel_scale));
      out->push_back(sample);
      if (reported < 2) {
        ++reported;
        jo::logInfoF("gio: imu sample %.3f  file  gyro (%.8f, %.8f, %.8f) rad/s  accel (%.6f, %.6f, %.6f) "
                     "|%.4f| m/s^2   (read as %s and %s)",
                     sample.stamp, sample.gyro.x, sample.gyro.y, sample.gyro.z, sample.accel.x,
                     sample.accel.y, sample.accel.z,
                     std::sqrt(sample.accel.x * sample.accel.x + sample.accel.y * sample.accel.y +
                               sample.accel.z * sample.accel.z),
                     kAngular.c_str(), kAccel.c_str());
      }
    }
    if (out->empty() && error != nullptr) {
      *error = "the inertial file " + conf.imu_file + " holds no usable rows (want `t gx gy gz ax ay az`)";
    }
    return !out->empty();
  }

  // Decode sensor_msgs/Imu from the bag. The layout is a variable-length
  // header string followed by orientation, angular velocity and acceleration.
  const std::string path = conf.imu_bag.empty() ? conf.bag : conf.imu_bag;
  std::size_t delivered = 0;
  std::size_t reported = 0;
  const bool ok = jo::BagReader::readRaw(
      path, conf.imu_topic, 0,
      [out, &reported, gyro_scale, accel_scale](double stamp, const std::uint8_t* payload, std::size_t size) {
        if (size < 16) {
          return true;
        }
        std::uint32_t frame_id_length = 0;
        std::memcpy(&frame_id_length, payload + 12, sizeof(frame_id_length));
        const std::size_t base = 16 + frame_id_length;
        const std::size_t gyro_at = base + 32 + 72;   // orientation, then its covariance
        const std::size_t accel_at = gyro_at + 24 + 72;
        if (accel_at + 24 > size) {
          return true;
        }
        double gyro[3];
        double accel[3];
        std::memcpy(gyro, payload + gyro_at, 24);
        std::memcpy(accel, payload + accel_at, 24);
        // Apply the configured unit scales.
        ImuSample sample;
        sample.stamp = stamp;
        sample.gyro = cv::Point3f(static_cast<float>(gyro[0] * gyro_scale),
                                  static_cast<float>(gyro[1] * gyro_scale),
                                  static_cast<float>(gyro[2] * gyro_scale));
        sample.accel = cv::Point3f(static_cast<float>(accel[0] * accel_scale),
                                   static_cast<float>(accel[1] * accel_scale),
                                   static_cast<float>(accel[2] * accel_scale));
        out->push_back(sample);
        // Log the first few samples.
        if (reported < 3) {
          ++reported;
          jo::logInfoF("gio: imu sample %.3f  frame_id %u byte(s)  accel (%.6f, %.6f, %.6f) |%.4f| m/s^2  "
                       "gyro (%.8f, %.8f, %.8f) rad/s   (x%.4g gyro, x%.4g accel)",
                       sample.stamp, frame_id_length, sample.accel.x, sample.accel.y, sample.accel.z,
                       std::sqrt(sample.accel.x * sample.accel.x + sample.accel.y * sample.accel.y +
                                 sample.accel.z * sample.accel.z),
                       sample.gyro.x, sample.gyro.y, sample.gyro.z, gyro_scale, accel_scale);
        }
        return true;
      },
      &delivered, error);
  if (!ok) {
    return false;
  }
  if (out->empty() && error != nullptr) {
    *error = "the bag " + path + " delivered no message on `" + conf.imu_topic + "`";
  }
  return !out->empty();
}

double lastStamp(const std::vector<ImuSample>& samples) {
  return samples.empty() ? 0.0 : samples.back().stamp;
}

}  // namespace gio
