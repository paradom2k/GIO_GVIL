// gio_run: one configuration in, one trajectory out.
// Output: sol/<conf stem>.txt (`timestamp tx ty tz qx qy qz qw`).

#include "gio_conf.h"
#include "gio_files.h"
#include "gio_run.h"

#include "common/log.h"

#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <string>
#include <vector>

namespace {

void usage() {
  std::printf(
      "gio_run -- ORB-SLAM3 mono / mono-inertial / stereo / stereo-inertial, driven by a conf file.\n\n"
      "  --config <file>     the configuration to run (required)\n"
      "  --check-only        parse the configuration, report it, and exit without running\n"
      "  --duration <s>      override the configuration's duration (0 = the whole sequence)\n"
      "  --start-frame <n>   override the first frame index\n"
      "  --imu-time-shift <s> override the inertial time shift, seconds\n"
      "  --out <file>        override the trajectory path\n"
      "  --then <file>       after the first run, run this configuration in the SAME process\n"
      "                      (reproduces the UI's run-one-then-another path for cross-run state)\n"
      "  --repo <dir>        the repository root, when the executable is not inside it\n"
      "  --help, -h          this text\n\n"
      "Every other input -- mode, intrinsics, distortion, extrinsics, noise, whether the input is a bag or\n"
      "a directory of images, and which topics a bag is read on -- comes from the configuration file and\n"
      "nowhere else.\n");
}

}  // namespace

int main(int argc, char** argv) {
  jo::Log::instance().setLevel(jo::LogLevel::kInfo);
  jo::Log::instance().setEchoToStderr(true);

  std::string config_path;
  std::vector<std::string> then_paths;
  std::string out_override;
  std::string repo_override;
  double duration_override = -1.0;
  int start_override = -1;
  double time_shift_override = 0.0;
  bool has_time_shift = false;
  double min_parallax_override = -1.0;
  bool check_only = false;

  for (int i = 1; i < argc; ++i) {
    const std::string arg = argv[i];
    const bool has_next = (i + 1) < argc;
    if (arg == "--config" && has_next) {
      config_path = argv[++i];
    } else if (arg == "--then" && has_next) {
      then_paths.push_back(argv[++i]);
    } else if (arg == "--out" && has_next) {
      out_override = argv[++i];
    } else if (arg == "--repo" && has_next) {
      repo_override = argv[++i];
    } else if (arg == "--duration" && has_next) {
      duration_override = std::atof(argv[++i]);
    } else if (arg == "--start-frame" && has_next) {
      start_override = std::atoi(argv[++i]);
    } else if (arg == "--imu-time-shift" && has_next) {
      time_shift_override = std::atof(argv[++i]);
      has_time_shift = true;
    } else if (arg == "--min-parallax" && has_next) {
      min_parallax_override = std::atof(argv[++i]);
    } else if (arg == "--check-only") {
      check_only = true;
    } else if (arg == "--help" || arg == "-h") {
      usage();
      return 0;
    } else {
      std::fprintf(stderr, "unknown or incomplete argument: %s\n", arg.c_str());
      usage();
      return 2;
    }
  }
  if (config_path.empty()) {
    usage();
    return 2;
  }

  gio::Conf conf;
  std::string error;
  if (!gio::loadConf(config_path, &conf, &error)) {
    std::fprintf(stderr, "[E] %s: %s\n", config_path.c_str(), error.c_str());
    return 1;
  }
  for (const std::string& warning : conf.warnings) {
    jo::logWarn("gio: " + warning);
  }
  if (duration_override >= 0.0) {
    conf.duration = duration_override;
  }
  if (start_override >= 0) {
    conf.start_frame = start_override;
  }
  if (!out_override.empty()) {
    conf.solution = out_override;
  }
    // `--imu-time-shift`: override the IMU time shift in seconds.
  if (has_time_shift) {
    conf.imu.time_shift = time_shift_override;
  }

    // `--min-parallax`: override the initial disparity gate.
  if (min_parallax_override >= 0.0) {
    conf.imu.min_initial_parallax = min_parallax_override;
  }

  std::string repo_root = repo_override;
  if (repo_root.empty()) {
    repo_root = gio::repoRootFrom(gio::executablePath());
  }

  std::printf("gio_run: %s (%s)\n", conf.name.empty() ? config_path.c_str() : conf.name.c_str(),
              gio::modeName(conf.mode));
  for (const std::string& line : gio::describeConf(conf)) {
    std::printf("  %s\n", line.c_str());
  }
  std::printf("  solution             %s\n", conf.resolvedSolution(repo_root).c_str());
  if (check_only) {
    std::printf("gio_run: --check-only, nothing was run\n");
    return 0;
  }

  const gio::RunResult result = gio::runConf(conf, repo_root, nullptr, nullptr);
  std::printf("gio_run: %zu frame(s), %zu pose(s), %.1f s wall\n", result.frames, result.poses,
              result.wall_seconds);
    // Print the wall-time breakdown; decode is separate when prefetched.
  if (result.frames > 0) {
    const double per_frame = result.wall_seconds / static_cast<double>(result.frames);
    const double track = result.seconds_track / static_cast<double>(result.frames);
    const double callback = result.seconds_progress / static_cast<double>(result.frames);
    std::printf("gio_run: %.1f ms/frame -- track %.1f, decode %.1f (%s), callback %.1f, other %.1f\n",
                1000.0 * per_frame, 1000.0 * track,
                1000.0 * result.seconds_decode / static_cast<double>(result.frames),
                result.prefetched ? "overlapped" : "in other", 1000.0 * callback,
                1000.0 * (per_frame - track - callback));
  }
  std::printf("gio_run: trajectory %s\n", result.solution_path.c_str());
  std::printf("gio_run: settings   %s\n", result.settings_path.c_str());
  if (!result.ok) {
    std::fprintf(stderr, "[E] %s\n", result.error.c_str());
    return 1;
  }

    // `--then`: run another configuration in the same process.
  for (const std::string& then_path : then_paths) {
    gio::Conf conf2;
    std::string error2;
    if (!gio::loadConf(then_path, &conf2, &error2)) {
      std::fprintf(stderr, "[E] %s: %s\n", then_path.c_str(), error2.c_str());
      return 1;
    }
    for (const std::string& warning : conf2.warnings) {
      jo::logWarn("gio: " + warning);
    }
    if (duration_override >= 0.0) {
      conf2.duration = duration_override;
    }
    if (start_override >= 0) {
      conf2.start_frame = start_override;
    }
    std::printf("\n[--then] next configuration in the same process: %s (%s)\n",
                conf2.name.empty() ? then_path.c_str() : conf2.name.c_str(), gio::modeName(conf2.mode));
    for (const std::string& line : gio::describeConf(conf2)) {
      std::printf("  %s\n", line.c_str());
    }
    std::printf("  solution             %s\n", conf2.resolvedSolution(repo_root).c_str());
    const gio::RunResult result2 = gio::runConf(conf2, repo_root, nullptr, nullptr);
    std::printf("gio_run[then]: %zu frame(s), %zu pose(s), %.1f s wall\n", result2.frames,
                result2.poses, result2.wall_seconds);
    if (result2.frames > 0) {
      const double per_frame = result2.wall_seconds / static_cast<double>(result2.frames);
      std::printf("gio_run[then]: %.1f ms/frame\n", 1000.0 * per_frame);
    }
    std::printf("gio_run[then]: trajectory %s\n", result2.solution_path.c_str());
    if (!result2.ok) {
      std::fprintf(stderr, "[E] %s\n", result2.error.c_str());
      return 1;
    }
  }
  return 0;
}
