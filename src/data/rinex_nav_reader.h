#pragma once

#include "common/types.h"

#include <string>
#include <vector>

namespace jo {

/// One Keplerian broadcast ephemeris record (GPS, Galileo, BeiDou, QZSS).
/// GLONASS records are skipped.
struct BroadcastEphemeris {
  std::string satellite;  ///< "G05", "C21", "E11"
  char system = '?';
  int prn = 0;

  /// Time of clock, seconds of week, and its week number.
  double toc = 0.0;
  int toc_week = 0;

  double af0 = 0.0;
  double af1 = 0.0;
  double af2 = 0.0;

  double crs = 0.0;
  double delta_n = 0.0;      ///< mean motion difference, rad/s
  double m0 = 0.0;
  double cuc = 0.0;
  double eccentricity = 0.0;
  double cus = 0.0;
  double sqrt_a = 0.0;       ///< sqrt of the semi-major axis, sqrt(m)
  double toe = 0.0;          ///< seconds of week
  double cic = 0.0;
  double omega0 = 0.0;
  double cis = 0.0;
  double i0 = 0.0;
  double crc = 0.0;
  double omega = 0.0;        ///< argument of perigee
  double omega_dot = 0.0;
  double idot = 0.0;

  int week = 0;              ///< week of `toe`, in the system's own week count

  double accuracy = 0.0;     ///< URA / SISA, metres
  double health = 0.0;
  /// Group delay: TGD for GPS, BGD E5a/E1 for Galileo, TGD1 for BeiDou.
  double group_delay = 0.0;
  double transmit_time = 0.0;
  double fit_interval = 0.0;

  double semiMajorAxis() const { return sqrt_a * sqrt_a; }
};

/// Statistics from reading a navigation file.
struct RinexNavStats {
  std::size_t record_count = 0;
  std::size_t skipped_glonass = 0;
  std::size_t skipped_other = 0;
  std::size_t malformed_records = 0;
  double first_time = 0.0;
  double last_time = 0.0;
  /// Record counts keyed by system letter.
  std::vector<std::pair<std::string, std::size_t>> records_by_system;
};

/// A satellite's position and clock, resolved into ECEF.
struct SatelliteState {
  Vec3 p_ecef = Vec3::Zero();
  /// Satellite clock bias in seconds (ICD sign convention).
  double clock_bias = 0.0;
  double clock_drift = 0.0;  ///< s/s
  /// Geometric range at the time of transmission, before any correction.
  double geometric_range = 0.0;
  double elevation_rad = 0.0;
  bool valid = false;
};

/// Reader for RINEX 3 mixed navigation files (broadcast ephemeris).
class RinexNavReader {
 public:
  /// Read every Keplerian record in the file.  `max_records` of 0 means "all".
  static bool read(const std::string& path, std::size_t max_records,
                   std::vector<BroadcastEphemeris>* out, RinexNavStats* stats,
                   std::string* error);
};

/// Earth rotation rate used in the broadcast orbit computation.
double broadcastEarthRotationRate(char system);

/// Offset from GPS time to the system's broadcast time scale, seconds.
double systemTimeOffsetSeconds(char system);

/// True for a BeiDou geostationary satellite.
bool isBeiDouGeostationary(const BroadcastEphemeris& ephemeris);

/// Evaluate a broadcast ephemeris at a GPS transmit time (seconds of week).
SatelliteState evaluateEphemeris(const BroadcastEphemeris& ephemeris,
                                 double transmit_time_sow);

/// Solve light time and Earth rotation (Sagnac) for a satellite position.
/// `pseudorange` is the initial range guess; `receiver_ecef` is optional for elevation.
SatelliteState solveSatellite(const BroadcastEphemeris& ephemeris,
                              double receive_time_sow, double pseudorange,
                              const Vec3& receiver_ecef);

/// Choose the closest ephemeris within `max_age_seconds`; nullptr if none.
const BroadcastEphemeris* selectEphemeris(
    const std::vector<BroadcastEphemeris>& ephemerides,
    const std::string& satellite, double time_sow, double max_age_seconds);

}  // namespace jo
