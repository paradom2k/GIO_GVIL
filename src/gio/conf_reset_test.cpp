// Verify configuration reuse does not leak fields between configs.
#include "gio_conf.h"

#include <cstdio>
#include <fstream>
#include <string>

namespace {

const char* kVisualOnlyConf = "conf_reset_visual_only.conf";

bool writeVisualOnlyConf(std::string* error) {
  std::ofstream out(kVisualOnlyConf);
  if (!out) {
    *error = "cannot create the temporary visual-only configuration";
    return false;
  }
  out << "name = conf_reset_test visual-only\n"
         "mode = epipolar\n"
         "input = images\n"
         "images_dir = .\n"
         "camera_model = pinhole\n"
         "camera_fx = 500\n"
         "camera_fy = 500\n"
         "camera_cx = 320\n"
         "camera_cy = 240\n"
         "camera_width = 640\n"
         "camera_height = 480\n"
         "camera_distortion = 0 0 0 0\n"
         "camera_right_model = pinhole\n"
         "camera_right_fx = 500\n"
         "camera_right_fy = 500\n"
         "camera_right_cx = 320\n"
         "camera_right_cy = 240\n"
         "camera_right_width = 640\n"
         "camera_right_height = 480\n"
         "camera_right_distortion = 0 0 0 0\n"
         "baseline = 0.3\n";
  return true;
}

}  // namespace

int main() {
  gio::Conf conf;
  std::string error;
  if (!gio::loadConf("conf/great_campus01_gi.conf", &conf, &error)) {
    std::fprintf(stderr, "load gnss: %s\n", error.c_str());
    return 1;
  }
  if (!conf.gnss_dd || conf.gnss_rover.empty()) {
    std::fprintf(stderr, "GNSS config did not enable GNSS\n");
    return 1;
  }
  if (!gio::loadConf("conf/great_campus01_vi.conf", &conf, &error)) {
    std::fprintf(stderr, "load epipolar: %s\n", error.c_str());
    return 1;
  }
  if (conf.mode != gio::Mode::kEpipolarVio) {
    std::fprintf(stderr, "epipolar mode leaked: %s\n", gio::modeName(conf.mode));
    return 1;
  }
  if (conf.gnss_dd || !conf.gnss_rover.empty() || !conf.gnss_base.empty() ||
      !conf.gnss_nav.empty()) {
    std::fprintf(stderr, "GNSS fields leaked into the epipolar configuration\n");
    return 1;
  }
    // Verify reuse also clears the inertial source.
  if (!gio::loadConf("conf/great_campus01_gi.conf", &conf, &error)) {
    std::fprintf(stderr, "load gnss-imu: %s\n", error.c_str());
    return 1;
  }
  if (!writeVisualOnlyConf(&error) || !gio::loadConf(kVisualOnlyConf, &conf, &error)) {
    std::fprintf(stderr, "load visual-only: %s\n", error.c_str());
    std::remove(kVisualOnlyConf);
    return 1;
  }
  std::remove(kVisualOnlyConf);
  if (conf.mode != gio::Mode::kEpipolarStereo) {
    std::fprintf(stderr, "visual-only mode leaked: %s\n", gio::modeName(conf.mode));
    return 1;
  }
  if (conf.imu_source != gio::ImuSource::kNone) {
    std::fprintf(stderr, "IMU source leaked into the visual-only epipolar configuration\n");
    return 1;
  }
  std::printf("conf_reset_test: PASS (GNSS/IMU fields cleared between configurations)\n");
  return 0;
}
