#include "gnss/dd.h"

#include "common/geodesy.h"
#include "common/log.h"
#include "gnss/signal.h"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <map>

namespace jo {
namespace {

constexpr double kPi = 3.14159265358979323846;

/// Everything one receiver recorded for one satellite, keyed by signal.
struct ReceiverRow {
  std::map<std::string, double> pseudorange_by_code;  ///< code -> metres
  std::map<std::string, double> phase_by_code;        ///< code -> metres
  std::map<std::string, double> doppler_by_code;      ///< code -> Hz
  std::map<std::string, std::uint8_t> lli_by_code;    ///< code -> RINEX LLI
  double elevation_rad = 0.0;
};

struct LocalAzEl {
  double az = 0.0;
  double el = 0.0;
};

LocalAzEl satelliteAzEl(const Vec3& satellite, const Vec3& receiver) {
  LocalAzEl out;
  if (receiver.squaredNorm() <= 0.0) return out;
  const Geodetic geodetic = ecefToGeodetic(receiver);
  const Vec3 ned = ecefToNedRotation(geodetic) * (satellite - receiver);
  const double horizontal = std::hypot(ned.x(), ned.y());
  out.az = std::atan2(ned.y(), ned.x());
  out.el = std::atan2(-ned.z(), horizontal);
  return out;
}

/// Klobuchar broadcast ionosphere delay (metres) on L1, scaled to the signal frequency.
double klobucharDelay(double time_sow, const Vec3& receiver, const Vec3& satellite,
                      double frequency_hz, const double alpha[4], const double beta[4]) {
  if (frequency_hz <= 0.0) return 0.0;
  const LocalAzEl azel = satelliteAzEl(satellite, receiver);
  if (azel.el <= 0.0) return 0.0;
  const Geodetic geodetic = ecefToGeodetic(receiver);
  // Earth-centred angle (semicircles) and the sub-ionospheric point.
  const double el_sc = azel.el / kPi;
  const double psi = 0.0137 / (el_sc + 0.11) - 0.022;
  double phi = geodetic.lat / kPi + psi * std::cos(azel.az);
  if (phi > 0.416) phi = 0.416;
  else if (phi < -0.416) phi = -0.416;
  double lam = geodetic.lon / kPi + psi * std::sin(azel.az) / std::cos(phi * kPi);
  phi += 0.064 * std::cos((lam - 1.617) * kPi);
  double tt = 43200.0 * lam + time_sow;
  tt -= std::floor(tt / 86400.0) * 86400.0;
  const double f = 1.0 + 16.0 * std::pow(0.53 - el_sc, 3.0);
  double amp = alpha[0] + phi * (alpha[1] + phi * (alpha[2] + phi * alpha[3]));
  double per = beta[0] + phi * (beta[1] + phi * (beta[2] + phi * beta[3]));
  if (amp < 0.0) amp = 0.0;
  if (per < 72000.0) per = 72000.0;
  const double x = 2.0 * kPi * (tt - 50400.0) / per;
  const double l1_delay =
      299792458.0 * f *
      (std::fabs(x) < 1.57
           ? 5.0e-9 + amp * (1.0 + x * x * (-0.5 + x * x / 24.0))
           : 5.0e-9);
  const double ratio = 1575.42e6 / frequency_hz;
  return l1_delay * ratio * ratio;
}

/// Saastamoinen slant troposphere delay (metres), following RTKLIB's tropmodel().
double troposphereDelay(const Vec3& receiver, const Vec3& satellite) {
  const LocalAzEl azel = satelliteAzEl(satellite, receiver);
  if (azel.el <= 0.0) return 0.0;
  const Geodetic geodetic = ecefToGeodetic(receiver);
  const double hgt = std::max(0.0, geodetic.height);
  const double pres = 1013.25 * std::pow(1.0 - 2.2557e-5 * hgt, 5.2568);
  const double temp = 15.0 - 6.5e-3 * hgt + 273.16;
  const double humi = 0.7;
  const double e = 6.108 * humi * std::exp((17.15 * temp - 4684.0) / (temp - 38.45));
  const double sin_el = std::max(0.05, std::sin(azel.el));
  const double trph =
      0.0022768 * pres /
      (1.0 - 0.00266 * std::cos(2.0 * geodetic.lat) - 0.00028 * hgt / 1e3) / sin_el;
  const double trpw = 0.002277 * (1255.0 / temp + 0.05) * e / sin_el;
  return trph + trpw;
}

/// DD atmosphere correction to subtract from the DD range:
/// code gets +iono, carrier phase gets -iono.
double atmosphereCorrection(bool is_phase, double time_sow, const Vec3& rover_ecef,
                            const Vec3& base_ecef, const Vec3& satellite,
                            const Vec3& reference, double frequency_hz,
                            const DoubleDifferenceOptions& options) {
  double correction = 0.0;
  if (options.apply_troposphere) {
    // Double-difference of slant troposphere delays between rover and base.
    const double rover_dd =
        troposphereDelay(rover_ecef, satellite) - troposphereDelay(rover_ecef, reference);
    const double base_dd =
        troposphereDelay(base_ecef, satellite) - troposphereDelay(base_ecef, reference);
    correction += rover_dd - base_dd;
  }
  if (options.apply_ionosphere) {
    const double rover_dd =
        klobucharDelay(time_sow, rover_ecef, satellite, frequency_hz,
                       options.iono_alpha, options.iono_beta) -
        klobucharDelay(time_sow, rover_ecef, reference, frequency_hz,
                       options.iono_alpha, options.iono_beta);
    const double base_dd =
        klobucharDelay(time_sow, base_ecef, satellite, frequency_hz,
                       options.iono_alpha, options.iono_beta) -
        klobucharDelay(time_sow, base_ecef, reference, frequency_hz,
                       options.iono_alpha, options.iono_beta);
    const double iono_dd = rover_dd - base_dd;
    correction += is_phase ? -iono_dd : iono_dd;
  }
  return correction;
}

}  // namespace

double DoubleDifference::model(const Vec3& rover_ecef) const {
  const double rover_range = (satellite_position - rover_ecef).norm();
  const double rover_reference_range =
      (reference_position - rover_ecef).norm();
  return (rover_range - rover_reference_range) -
         (base_range - base_reference_range);
}

std::vector<DoubleDifference> formDoubleDifferences(
    double time, const std::vector<GnssObs>& rover_observations,
    const std::vector<GnssObs>& base_observations, const Vec3& rover_ecef,
    const Vec3& base_ecef,
    const std::vector<BroadcastEphemeris>& ephemerides,
    const DoubleDifferenceOptions& options) {
  std::vector<DoubleDifference> out;
  if (rover_observations.empty() || base_observations.empty()) {
    return out;
  }

  // Collect per-satellite observations for each receiver.
  std::map<std::string, ReceiverRow> rover;
  for (const GnssObs& obs : rover_observations) {
    if (obs.satellite.size() != 3) {
      continue;
    }
    if (options.systems.find(obs.satellite[0]) == std::string::npos) {
      continue;
    }
    ReceiverRow& row = rover[obs.satellite];
    if (obs.has_pseudorange) {
      row.pseudorange_by_code[obs.observation_code] = obs.pseudorange;
    }
    if (obs.has_carrier_phase) {
      const double wavelength =
          signalWavelengthMeters(obs.satellite[0], obs.observation_code);
      if (wavelength > 0.0) {
        row.phase_by_code[obs.observation_code] = obs.carrier_phase * wavelength;
        row.lli_by_code[obs.observation_code] = obs.lli;
      }
    }
    if (obs.has_doppler) row.doppler_by_code[obs.observation_code] = obs.doppler;
  }

  std::map<std::string, ReceiverRow> base;
  for (const GnssObs& obs : base_observations) {
    if (obs.satellite.size() != 3) {
      continue;
    }
    ReceiverRow& row = base[obs.satellite];
    if (obs.has_pseudorange) {
      row.pseudorange_by_code[obs.observation_code] = obs.pseudorange;
    }
    if (obs.has_carrier_phase) {
      const double wavelength =
          signalWavelengthMeters(obs.satellite[0], obs.observation_code);
      if (wavelength > 0.0) {
        row.phase_by_code[obs.observation_code] = obs.carrier_phase * wavelength;
        row.lli_by_code[obs.observation_code] = obs.lli;
      }
    }
    if (obs.has_doppler) row.doppler_by_code[obs.observation_code] = obs.doppler;
  }

  // Satellite geometry per satellite, shared by both receivers.
  struct Geometry {
    Vec3 position = Vec3::Zero();
    double rover_range = 0.0;
    double base_range = 0.0;
    double elevation_rad = 0.0;
    bool valid = false;
  };
  std::map<std::string, Geometry> geometry;

  for (const auto& entry : rover) {
    const std::string& satellite = entry.first;
    const ReceiverRow& rover_row = entry.second;
    auto base_it = base.find(satellite);
    if (base_it == base.end()) {
      continue;
    }
    const BroadcastEphemeris* ephemeris =
        selectEphemeris(ephemerides, satellite, time,
                        options.max_ephemeris_age_seconds);
    if (ephemeris == nullptr) {
      continue;
    }
    if (options.exclude_bds_geostationary &&
        isBeiDouGeostationary(*ephemeris)) {
      continue;
    }

    // Initial pseudorange guess for satellite transit time.
    double guess = 0.0;
    if (!rover_row.pseudorange_by_code.empty()) {
      guess = rover_row.pseudorange_by_code.begin()->second;
    } else if (!base_it->second.pseudorange_by_code.empty()) {
      guess = base_it->second.pseudorange_by_code.begin()->second;
    } else {
      continue;
    }

    const SatelliteState state =
        solveSatellite(*ephemeris, time, guess, rover_ecef);
    if (!state.valid) {
      continue;
    }
    // Base satellite state for base-range geometry and Sagnac rotation.
    const SatelliteState base_state =
        solveSatellite(*ephemeris, time, guess, base_ecef);
    if (!base_state.valid) {
      continue;
    }

    Geometry g;
    g.position = state.p_ecef;
    g.rover_range = (g.position - rover_ecef).norm();
    g.base_range = (base_state.p_ecef - base_ecef).norm();
    g.elevation_rad = state.elevation_rad;
    g.valid = true;
    geometry[satellite] = g;
  }

  // Reference satellite per system, frequency, and observation kind,
  // chosen among satellites carrying the requested signal on both receivers.
  const auto matchCode = [&](const ReceiverRow& row, char system, double frequency) -> const std::string* {
    for (const auto& candidate : row.pseudorange_by_code) {
      if (std::abs(signalFrequencyHz(system, candidate.first) - frequency) < 1.0) {
        return &candidate.first;
      }
    }
    return nullptr;
  };
  const auto signalAvailable = [&](const std::string& sat, char system, double frequency,
                                   bool need_phase) -> bool {
    auto git = geometry.find(sat);
    if (git == geometry.end() || !git->second.valid) return false;
    auto rit = rover.find(sat);
    auto bit = base.find(sat);
    if (rit == rover.end() || bit == base.end()) return false;
    const ReceiverRow& rr = rit->second;
    const ReceiverRow& br = bit->second;
    const std::string* rcode = matchCode(rr, system, frequency);
    const std::string* bcode = matchCode(br, system, frequency);
    if (rcode == nullptr || bcode == nullptr) return false;
    if (need_phase) {
      if (rr.phase_by_code.find(*rcode) == rr.phase_by_code.end()) return false;
      if (br.phase_by_code.find(*bcode) == br.phase_by_code.end()) return false;
    }
    return true;
  };
  std::map<std::string, std::string> primary_cache;
  const auto primaryReference = [&](char system) -> std::string {
    auto cached = primary_cache.find(std::string(1, system));
    if (cached != primary_cache.end()) return cached->second;
    std::string best;
    double best_elevation_deg = -1.0e9;
    for (const auto& entry : geometry) {
      const std::string& sat = entry.first;
      if (sat.empty() || sat[0] != system || !entry.second.valid) continue;
      const double elevation_deg = entry.second.elevation_rad * 180.0 / kPi;
      if (elevation_deg < options.min_elevation_deg ||
          elevation_deg < options.min_reference_elevation_deg) {
        continue;
      }
      if (elevation_deg > best_elevation_deg) {
        best_elevation_deg = elevation_deg;
        best = sat;
      }
    }
    primary_cache[std::string(1, system)] = best;
    return best;
  };
  const auto primaryHasPhase = [&](const std::string& sat) -> bool {
    if (sat.empty()) return false;
    auto rit = rover.find(sat);
    auto bit = base.find(sat);
    if (rit == rover.end() || bit == base.end()) return false;
    return !rit->second.phase_by_code.empty() && !bit->second.phase_by_code.empty();
  };
  std::map<std::string, std::string> reference_cache;
  const auto referenceFor = [&](char system, double frequency, bool need_phase) -> std::string {
    const std::string primary = primaryReference(system);
    if (!need_phase) return primary;
    // Keep the primary reference if it carries phase; otherwise pick the highest
    // satellite with valid phase on this frequency.
    if (primaryHasPhase(primary)) return primary;
    std::ostringstream key;
    key << system << "|" << static_cast<long long>(std::llround(frequency)) << "|P";
    const std::string cache_key = key.str();
    auto cached = reference_cache.find(cache_key);
    if (cached != reference_cache.end()) return cached->second;
    std::string best;
    double best_elevation_deg = -1.0e9;
    for (const auto& entry : geometry) {
      const std::string& sat = entry.first;
      if (sat.empty() || sat[0] != system || !entry.second.valid) continue;
      const double elevation_deg = entry.second.elevation_rad * 180.0 / kPi;
      if (elevation_deg < options.min_elevation_deg ||
          elevation_deg < options.min_reference_elevation_deg) {
        continue;
      }
      if (!signalAvailable(sat, system, frequency, true)) continue;
      if (elevation_deg > best_elevation_deg) {
        best_elevation_deg = elevation_deg;
        best = sat;
      }
    }
    reference_cache[cache_key] = best;
    return best;
  };

  for (const auto& entry : geometry) {
    const std::string& satellite = entry.first;
    const Geometry& g = entry.second;
    if (!g.valid) {
      continue;
    }
    const char system = satellite[0];
    const double elevation_deg = g.elevation_rad * 180.0 / kPi;
    if (elevation_deg < options.min_elevation_deg) {
      continue;
    }
    const ReceiverRow& rover_row = rover[satellite];
    const ReceiverRow& base_row = base[satellite];

    // Match signals by carrier frequency rather than RINEX slot.
    for (const auto& signal : rover_row.pseudorange_by_code) {
      const double frequency = signalFrequencyHz(system, signal.first);
      if (frequency <= 0.0) continue;
      const double wavelength = signalWavelengthMeters(system, signal.first);
      if (wavelength <= 0.0) continue;
      const std::string* base_code = matchCode(base_row, system, frequency);
      if (base_code == nullptr) continue;

      // Code DD for this frequency.
      const std::string code_reference = referenceFor(system, frequency, false);
      if (!code_reference.empty() && code_reference != satellite) {
        auto ref_geo_it = geometry.find(code_reference);
        if (ref_geo_it != geometry.end() && ref_geo_it->second.valid) {
          const Geometry& ref = ref_geo_it->second;
          const ReceiverRow& rover_ref_row = rover[code_reference];
          const ReceiverRow& base_ref_row = base[code_reference];
          const std::string* rover_reference_code = matchCode(rover_ref_row, system, frequency);
          const std::string* base_reference_code = matchCode(base_ref_row, system, frequency);
          if (rover_reference_code != nullptr && base_reference_code != nullptr &&
              rover_ref_row.pseudorange_by_code.find(*rover_reference_code) != rover_ref_row.pseudorange_by_code.end() &&
              base_ref_row.pseudorange_by_code.find(*base_reference_code) != base_ref_row.pseudorange_by_code.end()) {
            DoubleDifference dd;
            dd.time = time;
            dd.satellite = satellite;
            dd.reference = code_reference;
            dd.system = system;
            dd.observation_code = signal.first;
            dd.frequency_hz = frequency;
            dd.wavelength = wavelength;
            dd.is_phase = false;
            dd.satellite_position = g.position;
            dd.reference_position = ref.position;
            dd.base_range = g.base_range;
            dd.base_reference_range = ref.base_range;
            dd.elevation_rad = g.elevation_rad;
            dd.reference_elevation_rad = ref.elevation_rad;
            dd.value = (signal.second - rover_ref_row.pseudorange_by_code.at(*rover_reference_code)) -
                       (base_row.pseudorange_by_code.at(*base_code) -
                        base_ref_row.pseudorange_by_code.at(*base_reference_code));
            dd.value -= atmosphereCorrection(false, time, rover_ecef, base_ecef, g.position,
                                            ref.position, frequency, options);
            out.push_back(dd);
          }
        }
      }

      // Phase DD for this frequency.

      const std::string phase_reference = referenceFor(system, frequency, true);
      if (phase_reference.empty() || phase_reference == satellite) continue;
      auto ref_geo_it = geometry.find(phase_reference);
      if (ref_geo_it == geometry.end() || !ref_geo_it->second.valid) continue;
      const Geometry& ref = ref_geo_it->second;
      const ReceiverRow& rover_ref_row = rover[phase_reference];
      const ReceiverRow& base_ref_row = base[phase_reference];
      const std::string* rover_reference_code = matchCode(rover_ref_row, system, frequency);
      const std::string* base_reference_code = matchCode(base_ref_row, system, frequency);
      if (rover_reference_code == nullptr || base_reference_code == nullptr) continue;
      auto rover_phase = rover_row.phase_by_code.find(signal.first);
      auto base_phase = base_row.phase_by_code.find(*base_code);
      auto rover_ref_phase = rover_ref_row.phase_by_code.find(*rover_reference_code);
      auto base_ref_phase = base_ref_row.phase_by_code.find(*base_reference_code);
      if (rover_phase == rover_row.phase_by_code.end() ||
          base_phase == base_row.phase_by_code.end() ||
          rover_ref_phase == rover_ref_row.phase_by_code.end() ||
          base_ref_phase == base_ref_row.phase_by_code.end()) {
        continue;
      }
      DoubleDifference phase_dd;
      phase_dd.time = time;
      phase_dd.satellite = satellite;
      phase_dd.reference = phase_reference;
      phase_dd.system = system;
      phase_dd.observation_code = signal.first;
      phase_dd.frequency_hz = frequency;
      phase_dd.wavelength = wavelength;
      phase_dd.is_phase = true;
      phase_dd.satellite_position = g.position;
      phase_dd.reference_position = ref.position;
      phase_dd.base_range = g.base_range;
      phase_dd.base_reference_range = ref.base_range;
      phase_dd.elevation_rad = g.elevation_rad;
      phase_dd.reference_elevation_rad = ref.elevation_rad;
      phase_dd.value = (rover_phase->second - rover_ref_phase->second) -
                       (base_phase->second - base_ref_phase->second);
      phase_dd.value -= atmosphereCorrection(true, time, rover_ecef, base_ecef, g.position,
                                            ref.position, frequency, options);
      const auto rover_doppler = rover_row.doppler_by_code.find(signal.first);
      const auto rover_ref_doppler = rover_ref_row.doppler_by_code.find(*rover_reference_code);
      const auto base_doppler = base_row.doppler_by_code.find(*base_code);
      const auto base_ref_doppler = base_ref_row.doppler_by_code.find(*base_reference_code);
      if (rover_doppler != rover_row.doppler_by_code.end() &&
          rover_ref_doppler != rover_ref_row.doppler_by_code.end() &&
          base_doppler != base_row.doppler_by_code.end() &&
          base_ref_doppler != base_ref_row.doppler_by_code.end()) {
        phase_dd.doppler = (rover_doppler->second - rover_ref_doppler->second) -
                           (base_doppler->second - base_ref_doppler->second);
        phase_dd.has_doppler = true;
      }
      const auto rover_lli = rover_row.lli_by_code.find(signal.first);
      const auto rover_ref_lli = rover_ref_row.lli_by_code.find(*rover_reference_code);
      const auto base_lli = base_row.lli_by_code.find(*base_code);
      const auto base_ref_lli = base_ref_row.lli_by_code.find(*base_reference_code);
      if (rover_lli != rover_row.lli_by_code.end()) phase_dd.lli |= rover_lli->second;
      if (rover_ref_lli != rover_ref_row.lli_by_code.end()) phase_dd.lli |= rover_ref_lli->second;
      if (base_lli != base_row.lli_by_code.end()) phase_dd.lli |= base_lli->second;
      if (base_ref_lli != base_ref_row.lli_by_code.end()) phase_dd.lli |= base_ref_lli->second;
      out.push_back(phase_dd);
    }
  }

  return out;
}

}  // namespace jo
