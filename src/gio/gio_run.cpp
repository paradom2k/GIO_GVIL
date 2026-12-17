#include "gio_run.h"

#include "gio_lidar.h"
#include "gio_epipolar.h"
#include "gio_gnss.h"

#include "gio_files.h"
#include "gio_sensors.h"

#include "common/log.h"

#include "System.h"

#include <opencv2/imgcodecs.hpp>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <condition_variable>
#include <csignal>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <deque>
#include <exception>
#include <fstream>
#include <iomanip>
#include <mutex>
#include <stdexcept>
#include <string>
#include <thread>
#include <vector>

#if defined(_WIN32)
#include <windows.h>
#include <dbghelp.h>
#pragma comment(lib, "dbghelp.lib")
#endif

namespace gio {

namespace {

#if defined(_WIN32)
// Crash handler writes a crash log, minidump and copy of the build map.
std::string g_active_conf_path;
volatile LONG g_faulting = 0;

/// Repository root derived from the executable location.
bool crashRootPath(char* out, std::size_t size) {
  char exe[MAX_PATH] = {0};
  if (GetModuleFileNameA(nullptr, exe, static_cast<DWORD>(MAX_PATH)) == 0) {
    return false;
  }
  char* slash = std::strrchr(exe, '\\');
  if (slash == nullptr) {
    slash = std::strrchr(exe, '/');
  }
  if (slash == nullptr) {
    return false;
  }
  *slash = '\0';  // the executable's directory
  char* leaf = std::strrchr(exe, '\\');
  if (leaf == nullptr) {
    leaf = std::strrchr(exe, '/');
  }
  if (leaf != nullptr) {
    const char* name = leaf + 1;
    if (std::strcmp(name, "bin") == 0 || std::strcmp(name, "build") == 0) {
      *leaf = '\0';
    }
  }
  if (std::strlen(exe) + 1 > size) {
    return false;
  }
  std::snprintf(out, size, "%s", exe);
  return true;
}

/// Index of the last path separator.
char* lastSeparator(char* path) {
  char* back = std::strrchr(path, '\\');
  char* forward = std::strrchr(path, '/');
  if (back == nullptr) {
    return forward;
  }
  if (forward == nullptr) {
    return back;
  }
  return back > forward ? back : forward;
}

/// Write a crash log, minidump and build map copies.
void writeFaultReport(const char* kind, EXCEPTION_POINTERS* info, unsigned long code, const void* where,
                      bool want_dump) {
  if (InterlockedCompareExchange(&g_faulting, 1, 0) != 0) {
    std::_Exit(3);
  }
  HMODULE module = GetModuleHandleW(nullptr);
  void* frames[64];
  const USHORT count = CaptureStackBackTrace(0, 64, frames, nullptr);

  char root[MAX_PATH] = {0};
  const bool have_root = crashRootPath(root, sizeof(root));
  char log_path[MAX_PATH + 64] = {0};
  std::FILE* log = nullptr;
  if (have_root) {
    std::snprintf(log_path, sizeof(log_path), "%s/reports/gio_crash.log", root);
    log = std::fopen(log_path, "a");
  }
  if (log == nullptr) {
    char temp[MAX_PATH] = {0};
    if (GetTempPathA(static_cast<DWORD>(MAX_PATH), temp) == 0) {
      return;
    }
    std::snprintf(log_path, sizeof(log_path), "%sgio_crash.log", temp);
    log = std::fopen(log_path, "a");
    if (log == nullptr) {
      return;
    }
  }

  SYSTEMTIME now;
  GetLocalTime(&now);
  auto emit = [&](const char* line) {
    std::fprintf(stderr, "%s", line);
    std::fputs(line, log);
  };
  char line[1024];
  std::snprintf(line, sizeof(line),
                "\n[FAULT] %04u-%02u-%02u %02u:%02u:%02u  %s  code %08lX at %p, module base %p, "
                "%u frames\n",
                now.wYear, now.wMonth, now.wDay, now.wHour, now.wMinute, now.wSecond, kind, code, where,
                static_cast<void*>(module), static_cast<unsigned>(count));
  emit(line);
  std::snprintf(line, sizeof(line), "[FAULT] config: %s\n",
                g_active_conf_path.empty() ? "(not set)" : g_active_conf_path.c_str());
  emit(line);
  std::snprintf(line, sizeof(line), "[FAULT] command line: %s\n", GetCommandLineA());
  emit(line);
  for (USHORT i = 0; i < count; ++i) {
    const std::uintptr_t rva = reinterpret_cast<std::uintptr_t>(frames[i]) -
                               reinterpret_cast<std::uintptr_t>(module);
    std::snprintf(line, sizeof(line), "[FAULT] frame %2u  rva 0x%llX\n", static_cast<unsigned>(i),
                  static_cast<unsigned long long>(rva));
    emit(line);
  }

    // Copy the link map and executable next to the crash log.
  char map_dst_for_log[MAX_PATH + 128] = {0};
  char exe[MAX_PATH] = {0};
  if (have_root && GetModuleFileNameA(nullptr, exe, static_cast<DWORD>(MAX_PATH)) != 0) {
    char* base = std::strrchr(exe, '\\');
    base = base == nullptr ? exe : base + 1;
    char stem[MAX_PATH] = {0};
    std::snprintf(stem, sizeof(stem), "%s", base);
    char* dot = std::strrchr(stem, '.');
    if (dot != nullptr) {
      *dot = '\0';
    }
    char map_src[MAX_PATH + 64] = {0};
    std::snprintf(map_src, sizeof(map_src), "%s/build/%s.map", root, stem);
    char* log_slash = lastSeparator(log_path);
    if (log_slash != nullptr) {
      const char separator = *log_slash;
      *log_slash = '\0';
      char exe_dst[MAX_PATH + 128] = {0};
      std::snprintf(map_dst_for_log, sizeof(map_dst_for_log), "%s/gio_crash_%lu.map", log_path,
                    static_cast<unsigned long>(GetCurrentProcessId()));
      std::snprintf(exe_dst, sizeof(exe_dst), "%s/gio_crash_%lu.exe", log_path,
                    static_cast<unsigned long>(GetCurrentProcessId()));
      if (CopyFileA(map_src, map_dst_for_log, FALSE)) {
        std::snprintf(line, sizeof(line), "[FAULT] map: %s\n", map_dst_for_log);
        emit(line);
      } else {
        std::snprintf(line, sizeof(line), "[FAULT] map copy failed: %s\n", map_src);
        emit(line);
        map_dst_for_log[0] = '\0';
      }
      if (CopyFileA(exe, exe_dst, FALSE)) {
        std::snprintf(line, sizeof(line), "[FAULT] exe: %s\n", exe_dst);
        emit(line);
      }
      *log_slash = separator;
    }
  }

  if (want_dump && log_path[0] != 0) {
    char dump_path[MAX_PATH + 128];
    std::snprintf(dump_path, sizeof(dump_path), "%s", log_path);
    char* slash = lastSeparator(dump_path);
    if (slash != nullptr) {
      *slash = '\0';
      std::snprintf(dump_path + std::strlen(dump_path), sizeof(dump_path) - std::strlen(dump_path),
                    "/gio_crash_%lu.dmp", static_cast<unsigned long>(GetCurrentProcessId()));
      HANDLE dump = CreateFileA(dump_path, GENERIC_WRITE, 0, nullptr, CREATE_ALWAYS,
                                FILE_ATTRIBUTE_NORMAL, nullptr);
      if (dump != INVALID_HANDLE_VALUE) {
        MINIDUMP_EXCEPTION_INFORMATION exception_info;
        exception_info.ThreadId = GetCurrentThreadId();
        exception_info.ExceptionPointers = info;
        exception_info.ClientPointers = FALSE;
        MiniDumpWriteDump(GetCurrentProcess(), GetCurrentProcessId(), dump, MiniDumpNormal,
                          info != nullptr ? &exception_info : nullptr, nullptr, nullptr);
        CloseHandle(dump);
        std::snprintf(line, sizeof(line), "[FAULT] minidump: %s\n", dump_path);
        emit(line);
      }
    }
  }
  if (map_dst_for_log[0] != 0) {
    std::snprintf(line, sizeof(line),
                  "[FAULT] resolve with: python tools/resolve_map.py %s %s\n", log_path,
                  map_dst_for_log);
    emit(line);
  } else {
    emit("[FAULT] map not copied; resolve against build/<name>.map from the same build\n");
  }
  std::fflush(stderr);
  std::fflush(log);
  std::fclose(log);
}

LONG WINAPI crashHandler(EXCEPTION_POINTERS* info) {
  const unsigned long code = info != nullptr && info->ExceptionRecord != nullptr
                                 ? info->ExceptionRecord->ExceptionCode
                                 : 0;
  const void* const where = info != nullptr && info->ExceptionRecord != nullptr
                                ? info->ExceptionRecord->ExceptionAddress
                                : nullptr;
  const char* kind = code == 0xE06D7363ul ? "uncaught C++ exception" : "SEH exception";
  writeFaultReport(kind, info, code, where, true);
  return EXCEPTION_EXECUTE_HANDLER;
}

void terminateHandler() {
  writeFaultReport("std::terminate", nullptr, 0xE0000000ul, nullptr, true);
  std::_Exit(3);
}

void abortHandler(int) {
  writeFaultReport("SIGABRT", nullptr, 0xE0000000ul, nullptr, true);
  std::_Exit(3);
}

void installCrashHandler() {
  SetUnhandledExceptionFilter(&crashHandler);
  std::set_terminate(&terminateHandler);
  std::signal(SIGABRT, &abortHandler);
}
#else
void installCrashHandler() {}
#endif

/// Decoded frames produced ahead of the tracker by one thread.
struct FramePair {
  std::size_t index = 0;   ///< the left-frame index this belongs to
  cv::Mat left;
  cv::Mat right;
  std::string left_error;  ///< empty when `left` was read
  std::string right_error; ///< empty when `right` was read or not requested
};

class FramePrefetcher {
 public:
  FramePrefetcher(const Conf& conf, const std::vector<FrameRef>& left,
                  const std::vector<FrameRef>& right, bool stereo, std::size_t first_used,
                  double end_stamp, bool threaded)
      : conf_(conf), left_(left), right_(right), stereo_(stereo), first_used_(first_used),
        end_stamp_(end_stamp), threaded_(threaded), next_index_(first_used) {
    if (threaded_) {
      worker_ = std::thread([this]() { run(); });
    }
  }

  ~FramePrefetcher() { stop(); }

    /// Stop the producer thread and join it.
  void stop() {
    {
      std::lock_guard<std::mutex> lock(mutex_);
      stopping_ = true;
    }
    not_full_.notify_all();
    not_empty_.notify_all();
    if (worker_.joinable()) {
      worker_.join();
    }
  }

    /// Total time the producer spent decoding.
  double decodeSeconds() const { return decode_seconds_; }

    /// Total time the tracker waited for the prefetch producer.
  double waitSeconds() const { return wait_seconds_; }

    /// Wait for the next frame; false when the sequence is exhausted.
  bool next(FramePair* out) {
    if (!threaded_) {
            // Serial path: decode inline in loop order.
      if (next_index_ >= left_.size() || left_[next_index_].stamp > end_stamp_) {
        return false;
      }
            // Serial decode time counts as decode, not producer wait.
      decodeInto(next_index_, out);
      ++next_index_;
      return true;
    }
    const auto wait_started = std::chrono::steady_clock::now();
    std::unique_lock<std::mutex> lock(mutex_);
    not_empty_.wait(lock, [this]() { return !queue_.empty() || done_; });
    if (queue_.empty()) {
      return false;
    }
    *out = std::move(queue_.front());
    queue_.pop_front();
    lock.unlock();
    not_full_.notify_one();
    wait_seconds_ +=
        std::chrono::duration<double>(std::chrono::steady_clock::now() - wait_started).count();
    return true;
  }

 private:
    /// Right frame paired with left index `i`.
  std::size_t rightFor(std::size_t i) const {
    if (right_.empty()) {
      return 0;
    }
    std::size_t j = std::min(i, right_.size() - 1);
    if (right_.size() != left_.size()) {
      std::size_t best = 0;
      double best_gap = 1.0e18;
      for (std::size_t k = 0; k < right_.size(); ++k) {
        const double gap = std::fabs(right_[k].stamp - left_[i].stamp);
        if (gap < best_gap) {
          best_gap = gap;
          best = k;
        }
      }
      j = best;
    }
    return j;
  }

    /// Read one frame pair and account for decode time.
  void decodeInto(std::size_t i, FramePair* item) {
    item->index = i;
    std::string error;
    const auto decode_started = std::chrono::steady_clock::now();
    if (!readFrame(conf_, left_[i], &item->left, &error)) {
      item->left_error = error;
    } else if (stereo_) {
      if (!readFrame(conf_, right_[rightFor(i)], &item->right, &error)) {
        item->right_error = error;
      }
    }
    decode_seconds_ +=
        std::chrono::duration<double>(std::chrono::steady_clock::now() - decode_started).count();
  }

  void run() {
#ifdef _WIN32
        // Decode with below-normal priority to avoid competing with estimation.
    SetThreadPriority(GetCurrentThread(), THREAD_PRIORITY_BELOW_NORMAL);
#endif
        // Queue depth covers a bag chunk load (256 frames).
    const std::size_t depth = 256;
    for (std::size_t i = first_used_; i < left_.size(); ++i) {
      if (left_[i].stamp > end_stamp_) {
        break;
      }
      FramePair item;
      decodeInto(i, &item);
      {
        std::unique_lock<std::mutex> lock(mutex_);
        not_full_.wait(lock, [this, depth]() { return queue_.size() < depth || stopping_; });
        if (stopping_) {
          break;
        }
        queue_.push_back(std::move(item));
      }
      not_empty_.notify_one();
    }
    {
      std::lock_guard<std::mutex> lock(mutex_);
      done_ = true;
    }
    not_empty_.notify_all();
  }

  const Conf& conf_;
  const std::vector<FrameRef>& left_;
  const std::vector<FrameRef>& right_;
  bool stereo_ = false;
  std::size_t first_used_ = 0;
  double end_stamp_ = 1.0e18;
  bool threaded_ = true;        ///< false = decode inline (serial path)
  std::size_t next_index_ = 0;  ///< the serial path's cursor
  std::thread worker_;
  std::mutex mutex_;
  std::condition_variable not_empty_;
  std::condition_variable not_full_;
  std::deque<FramePair> queue_;
  bool done_ = false;
  bool stopping_ = false;
  double decode_seconds_ = 0.0;   ///< written by the producer, read after `stop()`
  double wait_seconds_ = 0.0;     ///< written by the consumer in next(), read after the loop
};

std::string joinPath(const std::string& a, const std::string& b) {
  if (a.empty()) {
    return b;
  }
  const char last = a.back();
  return (last == '/' || last == '\\') ? a + b : a + "/" + b;
}

/// Rotation angle of a pose in degrees.
float rotationAngleDeg(const Sophus::SE3f& pose) {
  return static_cast<float>(Eigen::AngleAxisf(pose.rotationMatrix()).angle() * 180.0 /
                            3.14159265358979323846);
}

/// ORB-SLAM3 `Camera.type` string for a camera model name.
std::string orbCameraType(const std::string& model) {
  if (model == "kannala_brandt" || model == "kannalabrandt8" || model == "equidistant" ||
      model == "fisheye") {
    return "KannalaBrandt8";
  }
  return "PinHole";
}

/// Format a floating-point value as a real for OpenCV FileStorage.
std::string real(double value) {
  char buffer[64];
  std::snprintf(buffer, sizeof(buffer), "%.12g", value);
  std::string text(buffer);
  if (text.find('.') == std::string::npos && text.find('e') == std::string::npos &&
      text.find("inf") == std::string::npos && text.find("nan") == std::string::npos) {
    text += ".0";
  }
  return text;
}

std::string matrixRow(const double* m, int row, int cols) {
  std::string out = "   [";
  for (int c = 0; c < cols; ++c) {
    char buffer[64];
    std::snprintf(buffer, sizeof(buffer), c == 0 ? "%.12g" : ", %.12g", m[row * cols + c]);
    out += buffer;
  }
  out += "]";
  return out;
}

void writeCamera(std::ofstream& out, const CameraConf& cam, const char* prefix) {
  const std::string type = orbCameraType(cam.model);
  out << prefix << ".fx: " << real(cam.fx) << "\n";
  out << prefix << ".fy: " << real(cam.fy) << "\n";
  out << prefix << ".cx: " << real(cam.cx) << "\n";
  out << prefix << ".cy: " << real(cam.cy) << "\n";
  if (type == "KannalaBrandt8") {
        // The equidistant model takes four radial terms.
    for (int i = 0; i < 4; ++i) {
      const double k = i < static_cast<int>(cam.distortion.size()) ? cam.distortion[(std::size_t)i] : 0.0;
      out << prefix << ".k" << (i + 1) << ": " << real(k) << "\n";
    }
  } else {
        // Pinhole: k1 k2 p1 p2 [k3]; k3 written only when supplied.
    const double k1 = cam.distortion.size() > 0 ? cam.distortion[0] : 0.0;
    const double k2 = cam.distortion.size() > 1 ? cam.distortion[1] : 0.0;
    const double p1 = cam.distortion.size() > 2 ? cam.distortion[2] : 0.0;
    const double p2 = cam.distortion.size() > 3 ? cam.distortion[3] : 0.0;
    out << prefix << ".k1: " << real(k1) << "\n";
    out << prefix << ".k2: " << real(k2) << "\n";
    out << prefix << ".p1: " << real(p1) << "\n";
    out << prefix << ".p2: " << real(p2) << "\n";
    if (cam.distortion.size() > 4) {
      out << prefix << ".k3: " << real(cam.distortion[4]) << "\n";
    }
  }
}

}  // namespace

int sensorFor(Mode mode) {
  switch (mode) {
    case Mode::kMono: return ORB_SLAM3::System::MONOCULAR;
    case Mode::kMonoInertial: return ORB_SLAM3::System::IMU_MONOCULAR;
    case Mode::kStereo: return ORB_SLAM3::System::STEREO;
    case Mode::kStereoInertial: return ORB_SLAM3::System::IMU_STEREO;
    case Mode::kEpipolarStereo: return ORB_SLAM3::System::STEREO;
    case Mode::kEpipolarStereoInertial: return ORB_SLAM3::System::IMU_STEREO;
    case Mode::kEpipolarVio: return ORB_SLAM3::System::IMU_STEREO;
    case Mode::kGnss:
    case Mode::kGnssInertial:
    case Mode::kGnssInertialEpipolar:
    case Mode::kGnssInertialLidar:
    case Mode::kGnssInertialLidarEpipolar:
    case Mode::kLvi:
            // GNSS and LVI routes do not construct an ORB-SLAM3 System.
      return ORB_SLAM3::System::MONOCULAR;
  }
  return ORB_SLAM3::System::MONOCULAR;
}

std::string settingsPathFor(const Conf& conf, const std::string& repo_root) {
  if (!conf.settings_out.empty()) {
    return conf.settings_out;
  }
    // Settings path beside the trajectory, using the configuration stem.
  const std::string solution = conf.resolvedSolution(repo_root);
  const std::size_t dot = solution.find_last_of('.');
  const std::string stem = dot == std::string::npos ? solution : solution.substr(0, dot);
  return joinPath(repo_root.empty() ? std::string(".") : repo_root + "/sol", "settings.yaml");
}

bool writeSettings(const Conf& conf, const std::string& path, std::string* error) {
  std::ofstream out(path);
  if (!out) {
    if (error != nullptr) {
      *error = "cannot write the settings file " + path;
    }
    return false;
  }
  const bool stereo = (conf.mode == Mode::kStereo || conf.mode == Mode::kStereoInertial);
  const bool inertial = (conf.mode == Mode::kMonoInertial || conf.mode == Mode::kStereoInertial);

  out << "%YAML:1.0\n";
  out << "# Generated by GIO_GVIL from " << conf.path << ".  Do not hand-edit: every line here comes\n";
  out << "# from a key in that configuration file, and a change made here is lost on the next run.\n";
  out << "File.version: \"1.0\"\n\n";

  out << "Camera.type: \"" << orbCameraType(conf.camera.model) << "\"\n\n";
  writeCamera(out, conf.camera, "Camera1");
  if (stereo) {
    writeCamera(out, conf.camera_right, "Camera2");
  }

  out << "\nCamera.width: " << conf.camera.width << "\n";
  out << "Camera.height: " << conf.camera.height << "\n";
  out << "Camera.fps: " << (conf.camera.fps > 0.0 ? static_cast<int>(std::lround(conf.camera.fps)) : 30)
      << "\n";
  out << "Camera.RGB: 1\n\n";

  if (stereo) {
        // Write the stereo baseline and `T_c1_c2`.
    double t[3] = {-conf.baseline, 0.0, 0.0};
    double r[9] = {1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0};
    if (conf.camera_right.has_extrinsic) {
            // Right camera pose in left camera frame: T_c1_c2 = (T_b_c1)^-1 * T_b_c2.
      const double* tl = conf.camera.t_bc;
      const double* rl = conf.camera.r_bc;
      const double* tr = conf.camera_right.t_bc;
      const double* rr = conf.camera_right.r_bc;
            // R_c1_b = R_b_c1^T
      double r1t[9];
      for (int i = 0; i < 3; ++i) {
        for (int j = 0; j < 3; ++j) {
          r1t[i * 3 + j] = rl[j * 3 + i];
        }
      }
            // R_c1_c2 = R_c1_b * R_b_c2
      for (int i = 0; i < 3; ++i) {
        for (int j = 0; j < 3; ++j) {
          double sum = 0.0;
          for (int k = 0; k < 3; ++k) {
            sum += r1t[i * 3 + k] * rr[k * 3 + j];
          }
          r[i * 3 + j] = sum;
        }
      }
            // t_c1_c2 = R_c1_b * (t_b_c2 - t_b_c1)
      for (int i = 0; i < 3; ++i) {
        double sum = 0.0;
        for (int k = 0; k < 3; ++k) {
          sum += r1t[i * 3 + k] * (tr[k] - tl[k]);
        }
        t[i] = sum;
      }
    }
    out << "Stereo.b: " << real(conf.has_baseline ? conf.baseline : std::fabs(t[0])) << "\n";
    out << "Stereo.T_c1_c2: !!opencv-matrix\n";
    out << "   rows: 4\n   cols: 4\n   dt: f\n   data: [";
    for (int i = 0; i < 3; ++i) {
      char buffer[256];
      std::snprintf(buffer, sizeof(buffer), "%.12g, %.12g, %.12g, %.12g, ", r[i * 3 + 0], r[i * 3 + 1],
                    r[i * 3 + 2], t[i]);
      out << buffer;
    }
    out << "0.0, 0.0, 0.0, 1.0]\n\n";
        // Stereo depth threshold in baseline units (40 = default).
    const double baseline = conf.has_baseline ? conf.baseline : std::fabs(t[0]);
    out << "Stereo.ThDepth: " << real(std::max(30.0, 40.0 * baseline)) << "\n\n";
  }

  if (inertial) {
        // Write `IMU.T_b_c1`, the camera pose in the body frame.
    out << "IMU.T_b_c1: !!opencv-matrix\n";
    out << "   rows: 4\n   cols: 4\n   dt: f\n   data: [";
    for (int i = 0; i < 3; ++i) {
      char buffer[256];
      std::snprintf(buffer, sizeof(buffer), "%.12g, %.12g, %.12g, %.12g, ", conf.camera.r_bc[i * 3 + 0],
                    conf.camera.r_bc[i * 3 + 1], conf.camera.r_bc[i * 3 + 2], conf.camera.t_bc[i]);
      out << buffer;
    }
    out << "0.0, 0.0, 0.0, 1.0]\n\n";
    out << "IMU.NoiseGyro: " << real(conf.imu.noise_gyro) << "\n";
    out << "IMU.NoiseAcc: " << real(conf.imu.noise_acc) << "\n";
    out << "IMU.GyroWalk: " << real(conf.imu.gyro_walk) << "\n";
    out << "IMU.AccWalk: " << real(conf.imu.acc_walk) << "\n";
    out << "IMU.Frequency: " << real(conf.imu.frequency > 0.0 ? conf.imu.frequency : 200.0) << "\n";
        // Write `IMU.fastInit` for the inertial initialisation gate.
    out << "IMU.fastInit: " << (conf.imu.fast_init ? 1 : 0) << "\n";
    out << "IMU.resetMapIfNotInitialized: " << (conf.imu.reset_map_if_imu_not_init ? 1 : 0) << "\n";
    if (conf.imu.gravity > 0.0) {
      out << "IMU.gravity: " << real(conf.imu.gravity) << "\n";
    }
    out << "IMU.InsertKFsWhenLost: " << (conf.imu.insert_kfs_when_lost ? 1 : 0) << "\n";
        // Write `IMU.InertialPoseTracking`.
    out << "IMU.InertialPoseTracking: " << (conf.imu.inertial_pose_tracking ? 1 : 0) << "\n";
    out << "IMU.EstimateScale: " << (conf.imu.estimate_scale ? 1 : 0) << "\n";
        // Write `IMU.InitMinKeyFrames` (0 = default).
    out << "IMU.InitMinKeyFrames: " << conf.imu.init_min_keyframes << "\n";
        // Write `IMU.UseInertialFactors`.
    out << "IMU.UseInertialFactors: " << (conf.imu.use_inertial_factors ? 1 : 0) << "\n\n";
  }

    // Minimum frames between keyframes (0 = default).
  out << "KeyframeMinFrames: " << conf.keyframe_min_frames << "\n";

    // Monocular initialiser minimum disparity.
  out << "IMU.minInitialParallax: " << real(conf.imu.min_initial_parallax) << "\n";
    // Parallax statistic: 0 = mean, 1 = median.
  out << "IMU.relocalizeBeforeImuInit: "
      << (conf.imu.relocalize_before_imu_init ? 1 : 0) << "\n";
  out << "IMU.minInitialParallaxStatistic: "
      << (conf.imu.parallax_statistic == ImuConf::ParallaxStatistic::kMedian ? 1 : 0) << "\n";
    // Matched-inlier minimum before IMU initialisation.
  out << "IMU.minMatchesInliersPreInit: " << conf.imu.min_inliers_pre_init << "\n";
    // Allow stationary-motion map reset.
  out << "IMU.resetIfNotEnoughMotion: " << (conf.imu.reset_if_not_enough_motion ? 1 : 0) << "\n";
    // Accumulated motion (s) before first and second alignment.
  out << "IMU.firstAlignmentSeconds: " << real(conf.first_alignment_seconds) << "\n";
  out << "IMU.secondAlignmentSeconds: " << real(conf.second_alignment_seconds) << "\n";
        // Periodic scale and gyro-bias refinement on monocular maps.
    out << "slam.scale_refinement: " << (conf.imu.scale_refinement ? 1 : 0) << "\n";

  out << "ORBextractor.nFeatures: " << conf.features << "\n";
  out << "ORBextractor.scaleFactor: " << real(conf.scale_factor) << "\n";
  out << "ORBextractor.nLevels: " << conf.levels << "\n";
  out << "ORBextractor.iniThFAST: " << conf.ini_th_fast << "\n";
  out << "ORBextractor.minThFAST: " << conf.min_th_fast << "\n\n";

    // Viewer settings required by ORB-SLAM3 Settings.
  out << "Viewer.KeyFrameSize: " << real(0.05) << "\n";
  out << "Viewer.KeyFrameLineWidth: " << real(1.0) << "\n";
  out << "Viewer.GraphLineWidth: " << real(0.9) << "\n";
  out << "Viewer.PointSize: " << real(2.0) << "\n";
  out << "Viewer.CameraSize: " << real(0.08) << "\n";
  out << "Viewer.CameraLineWidth: " << real(3.0) << "\n";
  out << "Viewer.ViewpointX: " << real(0.0) << "\n";
  out << "Viewer.ViewpointY: " << real(-0.7) << "\n";
  out << "Viewer.ViewpointZ: " << real(-1.8) << "\n";
  out << "Viewer.ViewpointF: " << real(500.0) << "\n";
  out << "Viewer.imageViewScale: " << real(1.0) << "\n";
  return true;
}

RunResult runConf(const Conf& conf, const std::string& repo_root,
                  void (*progress)(const ProgressInfo&, void*), void* progress_user,
                  const std::atomic<bool>* cancel) {
  installCrashHandler();
  g_active_conf_path = conf.path;
    // Crash handler test hook (`GIO_CRASH_TEST`).
  if (const char* crash_test = std::getenv("GIO_CRASH_TEST")) {
    if (std::strcmp(crash_test, "terminate") == 0) {
      std::terminate();
    }
    volatile int* invalid = nullptr;
    *invalid = 1;
  }
  if (isGnssMode(conf.mode)) {
    return runGnssConf(conf, repo_root, progress, progress_user, cancel);
  }
  if (conf.mode == Mode::kLidar || conf.mode == Mode::kLidarInertial || conf.mode == Mode::kLvi) {
    return runLidarConf(conf, repo_root, progress, progress_user, cancel);
  }
  if (isEpipolarMode(conf.mode)) {
    return runEpipolarConf(conf, repo_root, progress, progress_user, cancel);
  }
  RunResult result;
  const auto started = std::chrono::steady_clock::now();

    // ---- settings ----
  result.settings_path = settingsPathFor(conf, repo_root);
  std::string error;
  if (!writeSettings(conf, result.settings_path, &error)) {
    result.error = error;
    return result;
  }

    // ---- frames ----
  std::vector<FrameRef> left;
  if (!collectFrames(conf, &left, &error)) {
    result.error = "frames: " + error;
    return result;
  }
  const bool stereo = (conf.mode == Mode::kStereo || conf.mode == Mode::kStereoInertial);
  std::vector<FrameRef> right;
  if (stereo) {
    if (!collectFramesRight(conf, &right, &error)) {
      result.error = "right frames: " + error;
      return result;
    }
        // Pair stereo frames by stamp; tolerance is half a frame period.
    const std::string right_source =
        !conf.images_right_dir.empty() ? conf.images_right_dir
        : !conf.images_right.empty()    ? conf.images_right
        : !conf.images_manifest_right.empty() ? conf.images_manifest_right
                                              : std::string("(derived from the left: cam0 -> cam1)");
    jo::logInfoF("gio: resolved left %zu from '%s', right %zu from '%s'", left.size(),
                 conf.images_dir.c_str(), right.size(), right_source.c_str());
    if (left.size() != right.size()) {
      jo::logWarnF("gio: left has %zu frame(s) and right has %zu; pairing by nearest stamp",
                   left.size(), right.size());
    }
  }

    // ---- inertial data ----
  const bool inertial = (conf.mode == Mode::kMonoInertial || conf.mode == Mode::kStereoInertial);
  std::vector<ImuSample> imu;
  if (inertial) {
    if (!collectImu(conf, &imu, &error)) {
      result.error = "imu: " + error;
      return result;
    }
    jo::logInfoF("gio: %zu IMU sample(s), %.3f .. %.3f", imu.size(), imu.front().stamp,
                 imu.back().stamp);
    if (imu.back().stamp < left.back().stamp) {
      jo::logWarnF("gio: the inertial data stop at %.3f but the images run to %.3f; the tail of the run "
                   "has no inertial support and will drift",
                   imu.back().stamp, left.back().stamp);
    }
  }

    // ---- start ORB-SLAM3 ----
  const int sensor = sensorFor(conf.mode);
  jo::logInfoF("gio: starting ORB-SLAM3 in mode %s (sensor %d), %zu frame(s)", modeName(conf.mode), sensor,
               left.size());
    // Reset ORB-SLAM3's static id counters for each run.
  ORB_SLAM3::Frame::nNextId = 0;
  ORB_SLAM3::KeyFrame::nNextId = 0;
  ORB_SLAM3::Map::nNextId = 0;
  ORB_SLAM3::MapPoint::nNextId = 0;
  ORB_SLAM3::System slam(conf.vocabulary, result.settings_path,
                         static_cast<ORB_SLAM3::System::eSensor>(sensor), conf.viewer);

    // ---- the loop ----
  // Collect trajectory poses as the tracker produces them.
  std::vector<double> pose_stamp;
    // Reused pose vector for progress updates.
  std::vector<float> keypoints_scratch;
  std::vector<float> keypoints_right_scratch;
  std::vector<Sophus::SE3f> pose_twc;
  std::size_t imu_cursor = 0;
  double previous_stamp = left.empty() ? 0.0 : left.front().stamp;
    // Duration window starts at the first frame actually used.
  const std::size_t first_used =
      std::min(static_cast<std::size_t>(std::max(0, conf.start_frame)), left.empty() ? 0 : left.size() - 1);
  const double end_stamp =
      conf.duration > 0.0 ? left[first_used].stamp + conf.duration : 1.0e18;
    // Frames are decoded one thread ahead by FramePrefetcher.
  FramePrefetcher prefetcher(conf, left, right, stereo, first_used, end_stamp, conf.prefetch_frames);
  for (;;) {
    FramePair frame;
    if (!prefetcher.next(&frame)) {
      break;
    }
    const std::size_t i = frame.index;
        // Poll cancellation at the frame boundary.
    if (cancel != nullptr && cancel->load(std::memory_order_relaxed)) {
      jo::logInfoF("gio: stopping at frame %zu, cancellation was requested", i);
      result.cancelled = true;
      break;
    }
    if (!frame.left_error.empty()) {
      jo::logWarnF("gio: frame %zu: %s", i, frame.left_error.c_str());
      continue;
    }
    cv::Mat& image_left = frame.left;
    cv::Mat& image_right = frame.right;
    if (stereo && !frame.right_error.empty()) {
      jo::logWarnF("gio: frame %zu: right: %s", i, frame.right_error.c_str());
      continue;
    }

        // Pass IMU samples with the image that closes their interval.
    std::vector<ORB_SLAM3::IMU::Point> measurements;
    if (inertial) {
      const double until = left[i].stamp + conf.imu.time_shift;
      while (imu_cursor < imu.size() && imu[imu_cursor].stamp <= until) {
        const ImuSample& sample = imu[imu_cursor];
        measurements.emplace_back(sample.accel.x, sample.accel.y, sample.accel.z, sample.gyro.x,
                                  sample.gyro.y, sample.gyro.z, sample.stamp);
        ++imu_cursor;
      }
    }

        // Current pose for the live view.
    const auto track_started = std::chrono::steady_clock::now();
    Sophus::SE3f tracked;
    if (stereo) {
      tracked = slam.TrackStereo(image_left, image_right, left[i].stamp, measurements);
    } else {
      tracked = slam.TrackMonocular(image_left, left[i].stamp, measurements);
    }
    result.seconds_track += std::chrono::duration<double>(std::chrono::steady_clock::now() - track_started).count();
    ++result.frames;
    previous_stamp = left[i].stamp;
        // Periodic per-frame diagnostic line.
    if (conf.debug_every > 0 && i % static_cast<std::size_t>(conf.debug_every) == 0) {
      const cv::Scalar mean = cv::mean(image_left);
      const Eigen::Vector3f t_now = tracked.inverse().translation();
            // Include matched-point count and depth histogram in the diagnostic.
      const std::vector<ORB_SLAM3::MapPoint*> matched = slam.GetTrackedMapPoints();
      int n_matched = 0;
      std::vector<float> depths;
      depths.reserve(matched.size());
      for (std::size_t k = 0; k < matched.size(); ++k) {
        if (matched[k] == nullptr || matched[k]->isBad()) {
          continue;
        }
        ++n_matched;
        const Eigen::Vector3f p_cam = tracked * matched[k]->GetWorldPos();
        if (p_cam.allFinite() && p_cam.z() > 0.0f) {
          depths.push_back(p_cam.z());
        }
      }
      float depth_median = 0.0f;
      if (!depths.empty()) {
        std::sort(depths.begin(), depths.end());
        depth_median = depths[depths.size() / 2];
      }
            // Coarse histogram of matched depths.
      int near_bin = 0, mid_bin = 0, far_bin = 0, very_far_bin = 0;
      for (std::size_t k = 0; k < depths.size(); ++k) {
        if (depths[k] < 1.0f) ++near_bin;
        else if (depths[k] < 5.0f) ++mid_bin;
        else if (depths[k] < 20.0f) ++far_bin;
        else ++very_far_bin;
      }
      int map_keyframes = 0;
      int map_points = 0;
      bool mapper_accepts = false;
      slam.GetMapSize(&map_keyframes, &map_points, &mapper_accepts);
      double map_spread = 0.0;
      int spread_points = 0;
      int queue = 0;
      slam.GetMapSpread(&map_spread, &spread_points, &queue);
      int local_keyframes = 0;
      int local_points = 0;
      slam.GetLocalMapSize(&local_keyframes, &local_points);
            // Print the rotation angle of the pose.
      const float rot_deg = static_cast<float>(std::fabs(rotationAngleDeg(tracked.inverse())));
      jo::logInfoF("gio: frame %5zu t %.3f  mean %6.2f  state %d  Twc (%.3f, %.3f, %.3f)  "
                   "rot %7.2f deg  inliers %4d  matched %4d  keys %4zu  depth med %7.2f  bins %d/%d/%d/%d  "
                   "map %5d KF %6d MP  local %4d KF %5d MP  spread %8.3f  queue %2d  %s",
                   i, left[i].stamp, mean[0], slam.GetTrackingState(), t_now.x(), t_now.y(), t_now.z(),
                   rot_deg, slam.GetMatchesInliers(), n_matched, slam.GetTrackedKeyPointsUn().size(),
                   depth_median, near_bin, mid_bin, far_bin, very_far_bin, map_keyframes, map_points,
                   local_keyframes, local_points, map_spread, queue,
                   mapper_accepts ? "accepting" : "holding");
      std::fflush(stdout);
    }
        // Tracking state constant for tracking OK.
    const int kTrackingOk = 2;
    {
            // Record the pose only while tracking is OK.
      if (slam.GetTrackingState() == kTrackingOk) {
        const Sophus::SE3f twc = tracked.inverse();
        const Eigen::Vector3f t = twc.translation();
        if (t.allFinite() && std::fabs(t.x()) < 1.0e6f && std::fabs(t.y()) < 1.0e6f &&
            std::fabs(t.z()) < 1.0e6f) {
          pose_stamp.push_back(left[i].stamp);
          pose_twc.push_back(twc);
        }
      }
    }
    if (progress != nullptr) {
      ProgressInfo info;
      info.frame = i;
      info.frames = left.size();
      info.stamp = left[i].stamp;
            // Convert Tcw to Twc for the trajectory and live view.
      const Sophus::SE3f twc = tracked.inverse();
      const Eigen::Vector3f t = twc.translation();
            // Use the same tracking-state rule as the writer for the live view.
      info.tracked = (slam.GetTrackingState() == kTrackingOk) && t.allFinite() && std::fabs(t.x()) < 1.0e6f;
      info.x = t.x();
      info.y = t.y();
      info.z = t.z();
      if (image_left.isContinuous() && image_left.type() == CV_8UC1) {
        info.gray = image_left.data;
        info.width = image_left.cols;
        info.height = image_left.rows;
                // Zero-copy handoff of the left frame Mat.
        info.gray_mat = image_left;
                // Publish the tracker's keypoints when the image was requested.
        const std::vector<cv::KeyPoint> tracked_keys = slam.GetTrackedKeyPointsUn();
        keypoints_scratch.clear();
        keypoints_scratch.reserve(tracked_keys.size() * 2);
        for (const cv::KeyPoint& kp : tracked_keys) {
          keypoints_scratch.push_back(kp.pt.x);
          keypoints_scratch.push_back(kp.pt.y);
        }
        info.keypoints_xy = keypoints_scratch.empty() ? nullptr : keypoints_scratch.data();
        info.keypoint_count = tracked_keys.size();
      }
            // Publish the right frame and its keypoints.
      if (stereo && !image_right.empty() && image_right.isContinuous() &&
          image_right.type() == CV_8UC1) {
        info.gray_right = image_right.data;
        info.width_right = image_right.cols;
        info.height_right = image_right.rows;
        info.gray_right_mat = image_right;
        const std::vector<cv::KeyPoint> tracked_right = slam.GetTrackedKeyPointsRight();
        keypoints_right_scratch.clear();
        keypoints_right_scratch.reserve(tracked_right.size() * 2);
        for (const cv::KeyPoint& kp : tracked_right) {
          keypoints_right_scratch.push_back(kp.pt.x);
          keypoints_right_scratch.push_back(kp.pt.y);
        }
        info.keypoints_right_xy =
            keypoints_right_scratch.empty() ? nullptr : keypoints_right_scratch.data();
        info.keypoint_right_count = tracked_right.size();
      }
      {
                // Time the UI progress callback separately from tracking.
        const auto callback_started = std::chrono::steady_clock::now();
        progress(info, progress_user);
        result.seconds_progress +=
            std::chrono::duration<double>(std::chrono::steady_clock::now() - callback_started).count();
      }
    }
  }
    // Join the producer before reading decode time and shutting down.
  prefetcher.stop();
  result.seconds_decode = prefetcher.decodeSeconds();
  result.seconds_io_wait = prefetcher.waitSeconds();
  result.prefetched = conf.prefetch_frames;
  (void)previous_stamp;

    // ---- the trajectory ----
  const std::string solution = conf.resolvedSolution(repo_root);
  {
    std::ofstream out(solution);
    if (!out) {
      result.error = "cannot write " + solution;
      slam.Shutdown();
      return result;
    }
        // Write trajectory rows as fixed-point with six decimals.
    out << std::fixed << std::setprecision(6);
    out << "# timestamp x y z qx qy qz qw\n";
    for (std::size_t k = 0; k < pose_stamp.size(); ++k) {
      const Eigen::Vector3f t = pose_twc[k].translation();
      const Eigen::Quaternionf q = pose_twc[k].unit_quaternion();
      out << pose_stamp[k] << " " << t.x() << " " << t.y() << " " << t.z() << " " << q.x() << " "
          << q.y() << " " << q.z() << " " << q.w() << "\n";
    }
    result.poses = pose_stamp.size();
  }
  result.solution_path = solution;
  {
        // Count written poses for the result.
    std::ifstream in(solution);
    std::string line;
    std::size_t lines = 0;
    while (std::getline(in, line)) {
      if (!line.empty() && line[0] != '#') {
        ++lines;
      }
    }
    result.poses = lines;
  }

  slam.Shutdown();

  const auto finished = std::chrono::steady_clock::now();
  result.wall_seconds = std::chrono::duration<double>(finished - started).count();
    // A cancelled run is not a failure and may contain no poses.
  result.ok = result.poses > 0 || result.cancelled;
  if (!result.ok) {
    result.error = "the run produced no pose -- the tracker did not initialise";
  }
  return result;
}

}  // namespace gio
