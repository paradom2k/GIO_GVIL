// Pack two camera directories into ROS1 image bags, one per N stereo frames,
// with left.idx/right.idx sidecar frame indexes.
#include "data/bag_writer.h"
#include "gio/gio_conf.h"
#include "gio/gio_sensors.h"

#include <algorithm>
#include <cctype>
#include <cerrno>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <fstream>
#include <string>
#include <vector>

#ifdef _WIN32
#include <direct.h>
#else
#include <sys/stat.h>
#endif

namespace {

struct Options {
  std::string left;
  std::string right;
  std::string out;
  std::string left_topic = "/cam0/image_compressed";
  std::string right_topic = "/cam1/image_compressed";
  int frames_per_bag = 500;
  int start = 0;
  int count = 0;
  double fps = 30.0;
};

void usage() {
  std::printf(
      "pack_stereo_bag --left <dir> --right <dir> --out <dir> [options]\n"
      "  --frames-per-bag N   stereo frames per bag (default 500)\n"
      "  --start N            first left frame index (default 0)\n"
      "  --count N            number of left frames (default all)\n"
      "  --fps F              fallback frame rate when names carry no timestamp\n"
      "  --left-topic T       default /cam0/image_compressed\n"
      "  --right-topic T      default /cam1/image_compressed\n");
}

bool readFile(const std::string& path, std::vector<unsigned char>* out, std::string* error) {
  std::ifstream in(path, std::ios::binary);
  if (!in) {
    *error = "cannot open " + path;
    return false;
  }
  in.seekg(0, std::ios::end);
  const std::streamoff size = in.tellg();
  in.seekg(0, std::ios::beg);
  if (size <= 0) {
    *error = "empty image " + path;
    return false;
  }
  out->resize(static_cast<std::size_t>(size));
  in.read(reinterpret_cast<char*>(out->data()), size);
  if (!in) {
    *error = "cannot read " + path;
    return false;
  }
  return true;
}

std::string formatOf(const std::string& path) {
  const std::size_t dot = path.find_last_of('.');
  std::string ext = dot == std::string::npos ? std::string() : path.substr(dot + 1);
  std::transform(ext.begin(), ext.end(), ext.begin(),
                 [](unsigned char c) { return static_cast<char>(std::tolower(c)); });
  if (ext == "png") {
    return "png";
  }
  if (ext == "jpg" || ext == "jpeg") {
    return "jpeg";
  }
  return ext;
}

/// Nearest right frame for every left frame, within 20 ms.
bool pairFrames(const std::vector<gio::FrameRef>& left, const std::vector<gio::FrameRef>& right,
                std::vector<int>* right_for, std::string* error) {
  right_for->assign(left.size(), -1);
  std::size_t j = 0;
  for (std::size_t i = 0; i < left.size(); ++i) {
    while (j + 1 < right.size() &&
           std::fabs(right[j + 1].stamp - left[i].stamp) <=
               std::fabs(right[j].stamp - left[i].stamp)) {
      ++j;
    }
    if (!right.empty() && std::fabs(right[j].stamp - left[i].stamp) <= 0.020) {
      (*right_for)[i] = static_cast<int>(j);
    } else {
      *error = "left frame " + std::to_string(i) + " has no right frame within 20 ms";
      return false;
    }
  }
  return true;
}

bool makeDirectory(const std::string& path, std::string* error) {
#ifdef _WIN32
  const int rc = _mkdir(path.c_str());
#else
  const int rc = mkdir(path.c_str(), 0755);
#endif
  if (rc != 0 && errno != EEXIST) {
    *error = "cannot create " + path;
    return false;
  }
  return true;
}

bool parseArgs(int argc, char** argv, Options* opt) {
  for (int i = 1; i < argc; ++i) {
    const std::string arg = argv[i];
    auto next = [&](std::string* value) {
      if (i + 1 >= argc) {
        return false;
      }
      *value = argv[++i];
      return true;
    };
    if (arg == "--left") {
      if (!next(&opt->left)) return false;
    } else if (arg == "--right") {
      if (!next(&opt->right)) return false;
    } else if (arg == "--out") {
      if (!next(&opt->out)) return false;
    } else if (arg == "--left-topic") {
      if (!next(&opt->left_topic)) return false;
    } else if (arg == "--right-topic") {
      if (!next(&opt->right_topic)) return false;
    } else if (arg == "--frames-per-bag") {
      std::string v;
      if (!next(&v)) return false;
      opt->frames_per_bag = std::max(1, std::atoi(v.c_str()));
    } else if (arg == "--start") {
      std::string v;
      if (!next(&v)) return false;
      opt->start = std::max(0, std::atoi(v.c_str()));
    } else if (arg == "--count") {
      std::string v;
      if (!next(&v)) return false;
      opt->count = std::max(0, std::atoi(v.c_str()));
    } else if (arg == "--fps") {
      std::string v;
      if (!next(&v)) return false;
      opt->fps = std::atof(v.c_str());
    } else if (arg == "--help" || arg == "-h") {
      usage();
      return false;
    } else {
      std::fprintf(stderr, "unknown argument: %s\n", arg.c_str());
      return false;
    }
  }
  if (opt->left.empty() || opt->right.empty() || opt->out.empty()) {
    usage();
    return false;
  }
  return true;
}

}  // namespace

int main(int argc, char** argv) {
  Options opt;
  if (!parseArgs(argc, argv, &opt)) {
    return 1;
  }
  std::string error;

  gio::Conf conf;
  conf.image_source = gio::ImageSource::kImages;
  conf.images_dir = opt.left;
  conf.images_right_dir = opt.right;
  conf.camera.fps = opt.fps;

  std::vector<gio::FrameRef> left;
  std::vector<gio::FrameRef> right;
  if (!gio::collectFrames(conf, &left, &error)) {
    std::fprintf(stderr, "left frames: %s\n", error.c_str());
    return 1;
  }
  if (!gio::collectFramesRight(conf, &right, &error)) {
    std::fprintf(stderr, "right frames: %s\n", error.c_str());
    return 1;
  }
  std::vector<int> right_for;
  if (!pairFrames(left, right, &right_for, &error)) {
    std::fprintf(stderr, "pair: %s\n", error.c_str());
    return 1;
  }
  const std::size_t first = std::min(left.size(), static_cast<std::size_t>(std::max(0, opt.start)));
  const std::size_t end =
      opt.count > 0 ? std::min(left.size(), first + static_cast<std::size_t>(opt.count)) : left.size();
  if (first >= end) {
    std::fprintf(stderr, "the selected window is empty (%zu left frames)\n", left.size());
    return 1;
  }
  if (!makeDirectory(opt.out, &error)) {
    std::fprintf(stderr, "%s\n", error.c_str());
    return 1;
  }

  std::printf("pack: %zu left, %zu right, frames %zu..%zu, %d per bag -> %s\n", left.size(),
              right.size(), first, end, opt.frames_per_bag, opt.out.c_str());
  std::fflush(stdout);

  std::ofstream left_index(opt.out + "/left.idx");
  std::ofstream right_index(opt.out + "/right.idx");
  if (!left_index || !right_index) {
    std::fprintf(stderr, "cannot create the index files in %s\n", opt.out.c_str());
    return 1;
  }
  left_index << "# gio stereo bag index v1\n";
  right_index << "# gio stereo bag index v1\n";
  left_index.setf(std::ios::fixed);
  right_index.setf(std::ios::fixed);
  left_index.precision(9);
  right_index.precision(9);

  std::size_t packed = 0;
  std::size_t bag_index = 0;
  for (std::size_t i0 = first; i0 < end; i0 += static_cast<std::size_t>(opt.frames_per_bag)) {
    const std::size_t i1 = std::min(end, i0 + static_cast<std::size_t>(opt.frames_per_bag));
    char name[64];
    std::snprintf(name, sizeof(name), "chunk_%05zu_000.bag", bag_index);
    const std::string bag_name(name);
    const std::string bag_path = opt.out + "/" + bag_name;

    jo::BagWriter writer;
    if (!writer.open(bag_path, &error)) {
      std::fprintf(stderr, "%s\n", error.c_str());
      return 1;
    }
    if (!writer.addConnection(1, opt.left_topic, "sensor_msgs/CompressedImage", &error) ||
        !writer.addConnection(2, opt.right_topic, "sensor_msgs/CompressedImage", &error)) {
      std::fprintf(stderr, "%s\n", error.c_str());
      return 1;
    }

    std::size_t left_in_bag = 0;
    std::size_t right_in_bag = 0;
    for (std::size_t i = i0; i < i1; ++i) {
      const int r = right_for[i];
      if (r < 0) {
        std::fprintf(stderr, "left frame %zu has no right frame\n", i);
        return 1;
      }
      std::vector<unsigned char> left_bytes;
      std::vector<unsigned char> right_bytes;
      if (!readFile(left[i].path, &left_bytes, &error) ||
          !readFile(right[static_cast<std::size_t>(r)].path, &right_bytes, &error)) {
        std::fprintf(stderr, "%s\n", error.c_str());
        return 1;
      }
      if (!writer.addImage(1, left[i].stamp, formatOf(left[i].path), left_bytes.data(),
                           left_bytes.size(), &error) ||
          !writer.addImage(2, right[static_cast<std::size_t>(r)].stamp,
                           formatOf(right[static_cast<std::size_t>(r)].path), right_bytes.data(),
                           right_bytes.size(), &error)) {
        std::fprintf(stderr, "%s\n", error.c_str());
        return 1;
      }
      left_index << left[i].stamp << " " << bag_name << " " << left_in_bag << "\n";
      right_index << right[static_cast<std::size_t>(r)].stamp << " " << bag_name << " "
                  << right_in_bag << "\n";
      ++left_in_bag;
      ++right_in_bag;
      ++packed;
      if (packed % 100 == 0) {
        std::printf("pack: %zu/%zu (%.1f%%), %zu bag(s)\n", packed,
                    end - first, 100.0 * static_cast<double>(packed) /
                                     static_cast<double>(end - first),
                    bag_index + 1);
        std::fflush(stdout);
      }
    }
    if (!writer.close(&error)) {
      std::fprintf(stderr, "%s\n", error.c_str());
      return 1;
    }
    std::printf("pack: wrote %s (%zu stereo frames)\n", bag_path.c_str(), left_in_bag);
    std::fflush(stdout);
    ++bag_index;
  }

  left_index.close();
  right_index.close();
  std::printf("pack: done, %zu stereo frames in %zu bag(s) under %s\n", packed, bag_index,
              opt.out.c_str());
  return 0;
}
