#include "data/rinex_reader.h"

#include "common/log.h"
#include "common/time_system.h"

#include <algorithm>
#include <cmath>
#include <cstdlib>
#include <cstring>
#include <fstream>
#include <map>
#include <sstream>

namespace jo {
namespace {

/// A RINEX 3 header label occupies columns 61..80, i.e. offset 60.
constexpr std::size_t kHeaderLabelOffset = 60;
constexpr std::size_t kHeaderLabelWidth = 20;

std::string trim(const std::string& text) {
  const std::size_t first = text.find_first_not_of(" \t\r\n");
  if (first == std::string::npos) {
    return std::string();
  }
  const std::size_t last = text.find_last_not_of(" \t\r\n");
  return text.substr(first, last - first + 1);
}

std::string headerLabel(const std::string& line) {
  if (line.size() <= kHeaderLabelOffset) {
    return std::string();
  }
  const std::size_t available = line.size() - kHeaderLabelOffset;
  return trim(line.substr(kHeaderLabelOffset,
                          std::min(kHeaderLabelWidth, available)));
}

std::string headerValue(const std::string& line) {
  if (line.size() <= kHeaderLabelOffset) {
    return trim(line);
  }
  return trim(line.substr(0, kHeaderLabelOffset));
}

/// Parse the "SYS / # / OBS TYPES" continuation and first lines into codes.
void parseObservationTypeLine(const std::string& line,
                              std::vector<RinexObservationType>* codes) {
  const std::string value = headerValue(line);
  if (value.size() < 1) {
    return;
  }
  // First line starts with the system letter; continuations start with spaces.
  std::istringstream stream(value);
  if (!line.empty() && std::isalpha(static_cast<unsigned char>(line[0]))) {
    std::string system_and_count;
    stream >> system_and_count;  // system letter
    stream >> system_and_count;  // number of observation codes
  }

  std::string code;
  while (stream >> code) {
    if (code.size() != 3) {
      continue;
    }
    RinexObservationType type;
    type.code = code;
    type.kind = code[0];
    type.frequency = code[1] - '0';
    type.attribute = code[2];
    codes->push_back(type);
  }
}

}  // namespace

std::string frequencySlotToBandName(int frequency) {
  switch (frequency) {
    case 1:
      return "L1";
    case 2:
      return "L2";
    case 3:
      return "L3";
    case 5:
      return "L5";
    case 6:
      return "L6";
    case 7:
      return "L7";
    case 8:
      return "L8";
    default:
      break;
  }
  std::ostringstream out;
  out << "L" << frequency;
  return out.str();
}

std::string satelliteSystemName(char system) {
  switch (system) {
    case 'G':
      return "GPS";
    case 'C':
      return "BeiDou";
    case 'E':
      return "Galileo";
    case 'R':
      return "GLONASS";
    case 'J':
      return "QZSS";
    case 'I':
      return "IRNSS";
    case 'S':
      return "SBAS";
    default:
      break;
  }
  return std::string(1, system);
}

bool RinexReader::readHeader(const std::string& path, RinexHeader* out,
                             std::string* error) {
  std::ifstream stream(path);
  if (!stream) {
    if (error != nullptr) {
      *error = "cannot open RINEX observation file: " + path;
    }
    return false;
  }

  RinexHeader header;
  std::string pending_system;
  std::string pending_phase_shift_key;
  std::string line;
  bool found_end = false;
  while (std::getline(stream, line)) {
    if (line.find("END OF HEADER") != std::string::npos) {
      found_end = true;
      break;
    }
    const std::string label = headerLabel(line);
    const std::string value = headerValue(line);

    if (label == "RINEX VERSION / TYPE") {
      std::istringstream fields(value);
      fields >> header.version >> header.file_type >> header.satellite_system;
    } else if (label == "APPROX POSITION XYZ") {
      std::istringstream fields(value);
      fields >> header.approx_position.x() >> header.approx_position.y() >>
          header.approx_position.z();
      header.has_approx_position = true;
    } else if (label == "INTERVAL") {
      std::istringstream fields(value);
      fields >> header.interval;
    } else if (label == "TIME OF FIRST OBS") {
      header.time_of_first_observation = value;
    } else if (label == "REC # / TYPE / VERS") {
      header.receiver_number_type_version = value;
    } else if (label == "MARKER NAME") {
      header.marker_name = value;
    } else if (label == "ANTENNA: DELTA H/E/N") {
      header.antenna_delta_hen = value;
    } else if (label == "SYS / PHASE SHIFT" || label == "SYS / PHASE SHIFTS") {
      // Parse phase-shift entry and any continuation satellite list.
      const auto addPhaseShiftSatellites = [&](const std::string& key, const std::string& text,
                                               bool first_token_is_count) {
        std::istringstream tokens(text);
        std::string token;
        bool skip_first = first_token_is_count;
        while (tokens >> token) {
          if (skip_first) {
            skip_first = false;
            continue;
          }
          if (token.size() == 3 && std::isalpha(static_cast<unsigned char>(token[0])) &&
              std::isdigit(static_cast<unsigned char>(token[1])) &&
              std::isdigit(static_cast<unsigned char>(token[2]))) {
            header.phase_shift_satellites[key].insert(token);
          }
        }
      };
      if (!line.empty() && std::isalpha(static_cast<unsigned char>(line[0]))) {
        pending_phase_shift_key.clear();
        std::istringstream fields(value);
        std::string system_token;
        std::string code_token;
        fields >> system_token >> code_token;
        if (system_token.size() == 1 && !code_token.empty()) {
          std::string code = code_token;
          if (code.size() >= 2 && (code[0] == 'L' || code[0] == 'C')) {
            code = code.substr(1);
          }
          if (code.size() >= 2) {
            const std::string key = system_token + "|" + code.substr(0, 2);
            double shift = 0.0;
            bool has_shift = static_cast<bool>(fields >> shift);
            if (!has_shift) {
              shift = 0.0;
              fields.clear();
              // Satellite count and PRNs follow the numeric shift.
              std::string rest;
              std::getline(fields, rest);
            }
            header.phase_shift[key] = shift;
            pending_phase_shift_key = key;
            std::string rest;
            std::getline(fields, rest);
            addPhaseShiftSatellites(key, rest, has_shift);
          }
        }
      } else if (!pending_phase_shift_key.empty()) {
        addPhaseShiftSatellites(pending_phase_shift_key, value, false);
      }
    } else if (label == "SYS / # / OBS TYPES") {
      // System blocks start with the system letter in column 1.
      if (!line.empty() && std::isalpha(static_cast<unsigned char>(line[0]))) {
        pending_system = std::string(1, line[0]);
        header.observation_types.emplace_back(pending_system,
                                              std::vector<RinexObservationType>{});
      } else if (pending_system.empty()) {
        // Continuation without a system cannot be attributed.
        continue;
      }
      parseObservationTypeLine(line, &header.observation_types.back().second);
    }
  }

  if (!found_end) {
    if (error != nullptr) {
      *error = "RINEX header has no END OF HEADER: " + path;
    }
    return false;
  }

  // Reject RINEX 4 and later.
  if (!header.version.empty() && header.version[0] >= '4') {
    if (error != nullptr) {
      *error = "RINEX " + header.version +
               " is not supported (3.x only): " + path;
    }
    return false;
  }

  *out = std::move(header);
  return true;
}

bool RinexReader::read(const std::string& path, std::size_t max_epochs,
                       RinexHeader* header, std::vector<GnssEpoch>* epochs,
                       RinexStats* stats, std::string* error) {
  RinexHeader parsed_header;
  if (!readHeader(path, &parsed_header, error)) {
    return false;
  }
  if (epochs == nullptr) {
    if (header != nullptr) {
      *header = std::move(parsed_header);
    }
    return true;
  }

  // Index observation types by system.
  std::map<char, std::vector<RinexObservationType>> types_by_system;
  for (const auto& entry : parsed_header.observation_types) {
    if (!entry.first.empty()) {
      types_by_system[entry.first[0]] = entry.second;
    }
  }

  std::ifstream stream(path);
  if (!stream) {
    if (error != nullptr) {
      *error = "cannot open RINEX observation file: " + path;
    }
    return false;
  }

  // Skip the header.
  std::string line;
  while (std::getline(stream, line)) {
    if (line.find("END OF HEADER") != std::string::npos) {
      break;
    }
  }

  RinexStats local_stats;
  std::map<char, std::size_t> per_system;
  std::vector<GnssEpoch> out;
  std::vector<std::string> warnings;
  double previous_time = 0.0;
  bool have_previous = false;

  while (std::getline(stream, line)) {
    if (line.empty()) {
      continue;
    }
    if (line[0] != '>') {
      // Log orphan observation lines once.
      if (warnings.size() < 4) {
        warnings.push_back("observation line outside an epoch: " + trim(line));
      }
      continue;
    }

    // Epoch record: "> YYYY MM DD HH MM SS.SSSSSSS  flag  nsat  [rcvclk]"
    std::istringstream header_fields(line.substr(1));
    int year = 0, month = 0, day = 0, hour = 0, minute = 0;
    double second = 0.0;
    int flag = 0;
    int satellite_count = 0;
    header_fields >> year >> month >> day >> hour >> minute >> second >> flag >>
        satellite_count;
    (void)satellite_count;

    if (flag != 0) {
      // Event flag: skip the associated records.
      std::size_t records_to_skip = static_cast<std::size_t>(satellite_count);
      for (std::size_t i = 0; i < records_to_skip; ++i) {
        if (!std::getline(stream, line)) {
          break;
        }
      }
      continue;
    }

    // Convert civil GPS time to seconds of week.
    const double time =
        civilToSecondsOfWeek(year, month, day, hour, minute, second);

    GnssEpoch epoch;
    epoch.time = time;

    // Observation records follow, one per satellite.
    for (int satellite_index = 0; satellite_index < satellite_count;
         ++satellite_index) {
      if (!std::getline(stream, line)) {
        break;
      }
      if (line.size() < 3) {
        continue;
      }
      const char system = line[0];
      const std::string satellite = trim(line.substr(0, 3));
      if (satellite.size() != 3) {
        continue;
      }
      per_system[system] += 1;

      auto type_it = types_by_system.find(system);
      if (type_it == types_by_system.end()) {
        continue;
      }
      const std::vector<RinexObservationType>& types = type_it->second;

      // RINEX 3 observation fields are 16 characters from column 4; detect and
      // remap the wider 6-column-per-group layout when present.
      std::vector<std::size_t> field_starts;
      field_starts.reserve(types.size());
      bool wide_layout = line.size() > 3 + types.size() * 16 + 8;
      bool remapped = false;
      if (wide_layout && !types.empty()) {
        std::vector<std::size_t> group_sizes;
        char last_kind = 0;
        bool contiguous = true;
        for (std::size_t i = 0; i < types.size(); ++i) {
          const char k = types[i].kind;
          if (i == 0) {
            group_sizes.push_back(1);
            last_kind = k;
          } else if (k == last_kind) {
            group_sizes.back() += 1;
          } else {
            if (types[i - 1].kind != last_kind) contiguous = false;
            group_sizes.push_back(1);
            last_kind = k;
          }
        }
        bool equal_five = !group_sizes.empty();
        for (std::size_t sz : group_sizes) if (sz != 5) equal_five = false;
        if (contiguous && equal_five && group_sizes.size() == 4) {
          const std::size_t raw_slots = (line.size() > 3) ? ((line.size() - 3 + 15) / 16) : 0;
          // Map five declared codes per group onto slots 0,1,3,4,5 of a 6-slot block.
          (void)raw_slots;
          if (true) {
            std::size_t group_idx = 0;
            std::size_t local_idx = 0;
            for (std::size_t i = 0; i < types.size(); ++i) {
              if (i > 0 && types[i].kind != types[i - 1].kind) {
                ++group_idx;
                local_idx = 0;
              }
              const std::size_t slot = group_idx * 6 + (local_idx < 2 ? local_idx : local_idx + 1);
              field_starts.push_back(3 + slot * 16);
              ++local_idx;
            }
            remapped = true;
          }
        }
      }
      if (!remapped) {
        for (std::size_t i = 0; i < types.size(); ++i) {
          field_starts.push_back(3 + i * 16);
        }
      }
      for (std::size_t i = 0; i < types.size(); ++i) {
        const std::size_t start = field_starts[i];
        if (start >= line.size()) {
          break;
        }
        const std::string field =
            line.substr(start, std::min<std::size_t>(16, line.size() - start));
        // First 14 columns are the numeric value; column 15 is LLI and 16 SSI.
        const std::string numeric = field.size() > 14 ? field.substr(0, 14) : field;
        const std::string text = trim(numeric);
        if (text.empty()) {
          continue;
        }

        double value = 0.0;
        try {
          value = std::stod(text);
        } catch (...) {
          continue;
        }
        const std::uint8_t lli =
            field.size() >= 15 && field[14] >= '0' && field[14] <= '9'
                ? static_cast<std::uint8_t>(field[14] - '0')
                : 0;

        const RinexObservationType& type = types[i];
        const std::string band = frequencySlotToBandName(type.frequency);
        const std::string observation_code =
            type.code.size() >= 3 ? type.code.substr(1) : type.code;

        // Find or create the observation entry for this satellite and band.
        GnssObs* target = nullptr;
        for (GnssObs& existing : epoch.observations) {
          if (existing.satellite == satellite && existing.band == band) {
            target = &existing;
            break;
          }
        }
        if (target == nullptr) {
          GnssObs fresh;
          fresh.satellite = satellite;
          fresh.band = band;
          // Record the observation code suffix identifying the signal.
          fresh.observation_code = observation_code;
          epoch.observations.push_back(fresh);
          target = &epoch.observations.back();
        }

        switch (type.kind) {
          case 'C':
            // Keep the first pseudorange listed for this band.
            if (!target->has_pseudorange) {
              target->pseudorange = value;
              target->has_pseudorange = true;
              ++local_stats.observation_count;
            }
            break;
          case 'L':
            if (!target->has_carrier_phase) {
              double shift = 0.0;
              const std::string shift_key =
                  std::string(1, system) + "|" + observation_code;
              const auto shift_it = parsed_header.phase_shift.find(shift_key);
              if (shift_it != parsed_header.phase_shift.end()) {
                const auto sat_it =
                    parsed_header.phase_shift_satellites.find(shift_key);
                const bool applies =
                    sat_it == parsed_header.phase_shift_satellites.end() ||
                    sat_it->second.empty() || sat_it->second.count(satellite) != 0;
                if (applies) shift = shift_it->second;
              }
              const char* shift_sign_env = std::getenv("GIO_PHASE_SHIFT_SIGN");
              const double shift_sign = shift_sign_env != nullptr ? std::atof(shift_sign_env) : 1.0;
              target->carrier_phase = value + shift_sign * shift;
              target->has_carrier_phase = true;
              target->lli = lli;
              ++local_stats.phase_count;
            }
            break;
          case 'D':
            if (!target->has_doppler) {
              target->doppler = value;
              target->has_doppler = true;
              ++local_stats.doppler_count;
            }
            break;
          case 'S':
            target->signal_strength = value;
            break;
          default:
            break;
        }
      }
    }

    if (have_previous && local_stats.interval_gaps == 0 &&
        (time - previous_time) > 1.5) {
      ++local_stats.interval_gaps;
    }
    previous_time = time;
    have_previous = true;

    if (local_stats.epoch_count == 0) {
      local_stats.first_time = time;
    }
    local_stats.last_time = time;
    ++local_stats.epoch_count;

    out.push_back(std::move(epoch));

    if (max_epochs > 0 && out.size() >= max_epochs) {
      break;
    }
  }

  local_stats.satellites_seen = per_system.size();
  for (const auto& entry : per_system) {
    local_stats.satellites_by_system.emplace_back(
        satelliteSystemName(entry.first), entry.second);
  }

  for (const std::string& warning : warnings) {
    logWarnF("rinex: %s : %s", path.c_str(), warning.c_str());
  }

  if (header != nullptr) {
    *header = std::move(parsed_header);
  }
  *epochs = std::move(out);
  if (stats != nullptr) {
    *stats = local_stats;
  }
  return true;
}

}  // namespace jo
