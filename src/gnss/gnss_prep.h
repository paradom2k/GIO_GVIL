// GNSS preparation: RINEX rover/base/nav decoding, base-epoch reconstruction, and
// double-difference pseudorange/carrier measurements.
#pragma once

#include <Eigen/Core>
#include <Eigen/Geometry>

#include <string>
#include <vector>

#include "vio/vio_gnss_edge.h"

namespace gio {

struct GreatTruthPose {
  double stamp = 0.0;
  Eigen::Matrix4d T_ECEF_body = Eigen::Matrix4d::Identity();
};

struct GnssPrepOptions {
  std::string rover_obs;
  std::string base_obs;
  std::string nav;
  Eigen::Vector3d base_ecef = Eigen::Vector3d(-2267750.1464, 5009154.5069, 3221294.3799);
  Eigen::Vector3d lever_body = Eigen::Vector3d::Zero();
  double start = 0.0;
  double end = 0.0;
  /// Constellations used for DD formation and ambiguity resolution.
  std::string systems = "GEC";
  double code_sigma = 0.6;
  /// Carrier-phase sigma used for the window phase edges (metres, zenith).
  double phase_sigma = 0.05;
  /// Carrier-phase sigma used inside the GNSS sequential RTK/ambiguity filter (metres, zenith).
  double ambiguity_phase_sigma = 0.03;
  /// Doppler phase-continuity slip threshold (metres); a new arc starts when the phase
  /// increment differs from -Doppler*dt by more than this value.
  double phase_slip_threshold = 0.5;
  /// Geometry-free (L1-L2) DD phase slip threshold in metres; 0 disables the geometry-free test.
  double geometry_free_slip_threshold = 0.05;
  /// Code-DD outlier gate at the reference antenna (metres); 0 disables it.
  double code_outlier_threshold = 0.0;
  /// Minimum satellite elevation for DD formation, degrees.
  double min_elevation_deg = 15.0;
  /// Apply broadcast Klobuchar ionosphere and Saastamoinen troposphere DD corrections.
  bool apply_ionosphere = true;
  bool apply_troposphere = true;
  /// Apply the base station RINEX ANTENNA: DELTA H/E/N offset to the effective base phase centre.
  bool apply_base_antenna_delta = false;
};

struct GnssDdEpoch {
  double stamp = 0.0;
  std::vector<VioGnssCode> code;
  std::vector<VioGnssPhase> phase;
  /// Seconds since the previous prepared epoch; large values indicate a data gap.
  double gap_before = 0.0;
  int code_count = 0;
  int phase_count = 0;
  Eigen::Vector3d position_ecef = Eigen::Vector3d::Zero();
};

bool loadGreatTruth(const std::string& path, std::vector<GreatTruthPose>* out,
                    std::string* error);
bool truthPoseAt(const std::vector<GreatTruthPose>& truth, double stamp,
                 Eigen::Matrix4d* T_ECEF_body);

/// Form the DD measurements for every rover epoch in [start, end] using the code-DD
/// position, SPP bootstrap/fallback, and ambiguity estimation with optional LAMBDA fixing.
bool prepareGnssDd(const GnssPrepOptions& options, std::vector<GnssDdEpoch>* out,
                   std::string* error);

}  // namespace gio
