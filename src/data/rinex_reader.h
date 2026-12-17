#pragma once

#include "common/types.h"

#include <map>
#include <set>
#include <string>
#include <vector>

namespace jo {

/// Signal band descriptor parsed from a RINEX 3 observation type code such as
/// "C1C", "L5X" or "D2W".
struct RinexObservationType {
  char kind = '?';   ///< 'C' code, 'L' phase, 'D' doppler, 'S' strength
  int frequency = 0; ///< RINEX frequency slot: 1, 2, 3, 5, 6, 7, 8
  char attribute = '?';
  std::string code;  ///< the raw three-character code
};

/// Header of a RINEX 3 observation file.
struct RinexHeader {
  std::string version;
  std::string file_type;
  std::string satellite_system;
  Vec3 approx_position = Vec3::Zero();
  bool has_approx_position = false;
  double interval = 0.0;
  std::string time_of_first_observation;
  std::string receiver_number_type_version;
  std::string marker_name;
  std::string antenna_delta_hen;  ///< raw string, metres
  /// RINEX 3.04 SYS / PHASE SHIFT corrections in cycles, keyed by "SYSTEM|CODE".
  std::map<std::string, double> phase_shift;
  /// Satellite PRNs covered by each phase-shift entry; empty means all.
  std::map<std::string, std::set<std::string>> phase_shift_satellites;
  /// Observation types keyed by satellite system letter.
  std::vector<std::pair<std::string, std::vector<RinexObservationType>>>
      observation_types;
};

/// Statistics gathered while reading.
struct RinexStats {
  std::size_t epoch_count = 0;
  std::size_t observation_count = 0;
  std::size_t phase_count = 0;
  std::size_t doppler_count = 0;
  double first_time = 0.0;
  double last_time = 0.0;
  std::size_t interval_gaps = 0;
  std::size_t satellites_seen = 0;
  /// Observation counts keyed by satellite system letter.
  std::vector<std::pair<std::string, std::size_t>> satellites_by_system;
};

/// Reader for RINEX 3 observation files (versions 3.00 through 3.05).
/// RINEX 4 and later are rejected.
class RinexReader {
 public:
  /// Parse the header only.
  static bool readHeader(const std::string& path, RinexHeader* out,
                         std::string* error);

  /// Parse the whole file.  `max_epochs` of 0 means "all".
  static bool read(const std::string& path, std::size_t max_epochs,
                   RinexHeader* header, std::vector<GnssEpoch>* epochs,
                   RinexStats* stats, std::string* error);
};

/// Map a RINEX frequency slot number to a band name ("L1", "L2", ...).
std::string frequencySlotToBandName(int frequency);

/// System letter ('G', 'C', 'E', 'R', 'J', 'I', 'S') to a readable name.
std::string satelliteSystemName(char system);

}  // namespace jo
