#pragma once

#include <atomic>
#include <string>
#include <vector>

#include <Eigen/Core>

#include "gio_run.h"
#include "gnss/gnss_prep.h"

namespace gio {

/// Run the camera-less GNSS routes (`kGnss`: DD epochs only; `kGnssInertial`: GNSS+IMU)
/// in the shared VioWindow and optimizer; returns the run result.
RunResult runGnssConf(const Conf& conf, const std::string& repo_root,
                      void (*progress)(const ProgressInfo&, void*), void* progress_user,
                      const std::atomic<bool>* cancel);

/// Run the camera-less GNSS window once and return its ECEF antenna positions.
/// Provides the absolute ECEF track for initialising the visual/LiDAR local-world gauge.
bool solveGnssOnlyPositions(const Conf& conf, const std::vector<GnssDdEpoch>& epochs,
                            std::vector<Eigen::Vector3d>* positions, std::string* error);

}  // namespace gio
