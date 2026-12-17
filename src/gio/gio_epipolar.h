// Epipolar stereo branches: point-to-epipolar-line visual odometry, with and without the gyro.
// Writes trajectories as `timestamp tx ty tz qx qy qz qw`.

#pragma once

#include <atomic>
#include <string>

#include "gio_run.h"

namespace gio {

RunResult runEpipolarConf(const Conf& conf, const std::string& repo_root,
                       void (*progress)(const ProgressInfo&, void*) = nullptr,
                       void* progress_user = nullptr,
                       const std::atomic<bool>* cancel = nullptr);

}  // namespace gio
