#pragma once

#include "common/types.h"
#include "data/rinex_nav_reader.h"

#include <cstdint>
#include <string>
#include <vector>

namespace jo {

/// One double-differenced observation with receiver-independent terms resolved.
/// The model is (|p_s - p_r| - |p_ref - p_r|) - (|p_s - p_b| - |p_ref - p_b|).
struct DoubleDifference {
  double time = 0.0;  ///< receiver epoch, seconds of week
  std::string satellite;   ///< the non-reference satellite, e.g. "G05"
  std::string reference;   ///< the reference satellite, e.g. "G13"
  char system = '?';
  std::string observation_code;  ///< signal identifier, e.g. "1C"
  double frequency_hz = 0.0;
  double wavelength = 0.0;

  /// Double-difference observation value in metres (phase scaled by wavelength).
  double value = 0.0;
  bool is_phase = false;
  /// Double-differenced Doppler for phase rows (Hz), used for cycle-slip detection.
  double doppler = 0.0;
  bool has_doppler = false;
  /// OR-ed RINEX loss-of-lock indicators for the rover/base satellites in this difference.
  std::uint8_t lli = 0;

  /// Satellite positions at the transmit time, ECEF metres.
  Vec3 satellite_position = Vec3::Zero();
  Vec3 reference_position = Vec3::Zero();

  /// Geometric ranges from the base station, metres.
  double base_range = 0.0;
  double base_reference_range = 0.0;

  /// Elevations at the rover, radians, for the satellite and reference.
  double elevation_rad = 0.0;
  double reference_elevation_rad = 0.0;

  /// Modelled DD value in metres for a given rover ECEF position.
  double model(const Vec3& rover_ecef) const;
};

/// Options controlling how double differences are formed.
struct DoubleDifferenceOptions {
  /// Constellations to use; empty means all supported systems.
  std::string systems = "GEC";
  /// Elevation mask at the rover, degrees.
  double min_elevation_deg = 15.0;
  /// Maximum age of a broadcast ephemeris, seconds.
  double max_ephemeris_age_seconds = 14400.0;
  /// Ignore BeiDou geostationary satellites.  See isBeiDouGeostationary().
  bool exclude_bds_geostationary = true;
  /// Minimum elevation for a reference satellite, degrees.
  double min_reference_elevation_deg = 15.0;
  /// Apply broadcast Klobuchar ionosphere and Saastamoinen troposphere DD corrections.
  bool apply_ionosphere = true;
  bool apply_troposphere = true;
  /// GPS Klobuchar alpha/beta coefficients (IONOSPHERIC CORR GPSA/GPSB in the navigation header).
  double iono_alpha[4] = {0.0, 0.0, 0.0, 0.0};
  double iono_beta[4] = {0.0, 0.0, 0.0, 0.0};
  /// Apply the base station's RINEX ANTENNA: DELTA H/E/N offset to its effective phase centre.
  bool apply_base_antenna_delta = true;
};

/// Form the double differences for one epoch. The reference satellite is the
/// highest-elevation common satellite; signals are matched by carrier frequency.
std::vector<DoubleDifference> formDoubleDifferences(
    double time, const std::vector<GnssObs>& rover_observations,
    const std::vector<GnssObs>& base_observations, const Vec3& rover_ecef,
    const Vec3& base_ecef,
    const std::vector<BroadcastEphemeris>& ephemerides,
    const DoubleDifferenceOptions& options);

}  // namespace jo
