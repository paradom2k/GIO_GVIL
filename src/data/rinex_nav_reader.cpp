#include "data/rinex_nav_reader.h"

#include "common/geodesy.h"
#include "common/log.h"
#include "common/time_system.h"

#include <algorithm>
#include <cmath>
#include <fstream>
#include <map>
#include <sstream>

namespace jo {
namespace {

/// WGS84 gravitational constant, m^3/s^2.
constexpr double kMu = 3.986005e14;
/// Earth rotation rate used by the GPS ICD, rad/s.
constexpr double kEarthRotationRateGps = 7.2921151467e-5;
/// Earth rotation rate used by the BeiDou ICD, rad/s.
constexpr double kEarthRotationRateBds = 7.292115e-5;
constexpr double kSpeedOfLight = 299792458.0;
/// Relativistic clock coefficient, -2*sqrt(mu)/c^2, s/sqrt(m).
constexpr double kRelativisticF = -4.442807633e-10;
constexpr double kSecondsPerWeek = 604800.0;
constexpr double kHalfWeek = 302400.0;
constexpr double kPi = 3.14159265358979323846;

std::string trim(const std::string& text) {
  const std::size_t first = text.find_first_not_of(" \t\r\n");
  if (first == std::string::npos) {
    return std::string();
  }
  const std::size_t last = text.find_last_not_of(" \t\r\n");
  return text.substr(first, last - first + 1);
}

/// Read field `index` of a RINEX 3 navigation continuation line.
/// Returns false when the field is absent or blank.
bool parseNavField(const std::string& line, std::size_t index, double* out) {
  const std::size_t start = 4 + index * 19;
  if (start >= line.size()) {
    return false;
  }
  std::string field =
      trim(line.substr(start, std::min<std::size_t>(19, line.size() - start)));
  if (field.empty()) {
    return false;
  }
  // Normalize Fortran D exponents to E.
  for (char& c : field) {
    if (c == 'D' || c == 'd') {
      c = 'E';
    }
  }
  try {
    *out = std::stod(field);
  } catch (...) {
    return false;
  }
  return true;
}

/// Read field `index` if present; otherwise leave the value unchanged.
void takeField(const std::string& line, std::size_t index, double* out) {
  parseNavField(line, index, out);
}

/// Solve Kepler's equation by Newton iteration.
double solveKepler(double mean_anomaly, double eccentricity) {
  double eccentric_anomaly = mean_anomaly;
  for (int i = 0; i < 30; ++i) {
    const double f = eccentric_anomaly - eccentricity * std::sin(eccentric_anomaly) -
                     mean_anomaly;
    const double fp = 1.0 - eccentricity * std::cos(eccentric_anomaly);
    const double step = f / fp;
    eccentric_anomaly -= step;
    if (std::abs(step) < 1e-13) {
      break;
    }
  }
  return eccentric_anomaly;
}

/// Fold a time difference into [-302400, 302400] seconds.
double wrapToHalfWeek(double seconds) {
  while (seconds > kHalfWeek) {
    seconds -= kSecondsPerWeek;
  }
  while (seconds < -kHalfWeek) {
    seconds += kSecondsPerWeek;
  }
  return seconds;
}

}  // namespace

double broadcastEarthRotationRate(char system) {
  return system == 'C' ? kEarthRotationRateBds : kEarthRotationRateGps;
}

double systemTimeOffsetSeconds(char system) {
  // BDT is 14 s behind GPST; other systems need no offset.
  return system == 'C' ? 14.0 : 0.0;
}

bool isBeiDouGeostationary(const BroadcastEphemeris& ephemeris) {
  if (ephemeris.system != 'C') {
    return false;
  }
  const double a = ephemeris.semiMajorAxis();
  const double inclination_deg = ephemeris.i0 * 180.0 / kPi;
  return std::abs(a - 42164000.0) < 1.0e6 && std::abs(inclination_deg) < 10.0;
}

bool RinexNavReader::read(const std::string& path, std::size_t max_records,
                          std::vector<BroadcastEphemeris>* out,
                          RinexNavStats* stats, std::string* error) {
  std::ifstream stream(path);
  if (!stream) {
    if (error != nullptr) {
      *error = "cannot open RINEX navigation file: " + path;
    }
    return false;
  }

  std::string line;
  bool saw_end_of_header = false;
  while (std::getline(stream, line)) {
    if (line.find("END OF HEADER") != std::string::npos) {
      saw_end_of_header = true;
      break;
    }
  }
  if (!saw_end_of_header) {
    if (error != nullptr) {
      *error = "no END OF HEADER in " + path;
    }
    return false;
  }

  RinexNavStats local;
  std::map<char, std::size_t> per_system;
  std::vector<BroadcastEphemeris> records;

  while (std::getline(stream, line)) {
    if (line.size() < 3 || !std::isalpha(static_cast<unsigned char>(line[0]))) {
      continue;
    }
    const char system = line[0];
    const std::string satellite = trim(line.substr(0, 3));
    if (satellite.size() != 3) {
      continue;
    }

    if (max_records != 0 && records.size() >= max_records) {
      break;
    }

    // Read epoch and clock polynomial from the first line.
    std::istringstream first(line.substr(3));
    int year = 0, month = 0, day = 0, hour = 0, minute = 0;
    double second = 0.0, af0 = 0.0, af1 = 0.0, af2 = 0.0;
    first >> year >> month >> day >> hour >> minute >> second >> af0 >> af1 >> af2;

    // Collect body lines (8 lines per record; 4 for GLONASS).
    const int body_lines = (system == 'R') ? 3 : 7;
    std::vector<std::string> body;
    body.reserve(static_cast<std::size_t>(body_lines));
    for (int i = 0; i < body_lines; ++i) {
      if (!std::getline(stream, line)) {
        break;
      }
      body.push_back(line);
    }

    if (system == 'R') {
      ++local.skipped_glonass;
      continue;
    }
    if (system != 'G' && system != 'E' && system != 'C' && system != 'J') {
      ++local.skipped_other;
      continue;
    }
    if (static_cast<int>(body.size()) < body_lines) {
      ++local.malformed_records;
      continue;
    }

    BroadcastEphemeris eph;
    eph.satellite = satellite;
    eph.system = system;
    eph.prn = std::atoi(satellite.c_str() + 1);
    eph.af0 = af0;
    eph.af1 = af1;
    eph.af2 = af2;
    GpsTime toc_time;
    if (!civilToGpsTime(year, month, day, hour, minute, second, &toc_time)) {
      ++local.malformed_records;
      continue;
    }
    eph.toc = toc_time.sow;
    eph.toc_week = toc_time.week;

    // Body lines hold orbital parameters, week (line 5 slot 3), accuracy/health/
    // group delay (line 6), and transmit time/fit interval (line 7).
    takeField(body[0], 1, &eph.crs);
    takeField(body[0], 2, &eph.delta_n);
    takeField(body[0], 3, &eph.m0);
    takeField(body[1], 0, &eph.cuc);
    takeField(body[1], 1, &eph.eccentricity);
    takeField(body[1], 2, &eph.cus);
    takeField(body[1], 3, &eph.sqrt_a);
    takeField(body[2], 0, &eph.toe);
    takeField(body[2], 1, &eph.cic);
    takeField(body[2], 2, &eph.omega0);
    takeField(body[2], 3, &eph.cis);
    takeField(body[3], 0, &eph.i0);
    takeField(body[3], 1, &eph.crc);
    takeField(body[3], 2, &eph.omega);
    takeField(body[3], 3, &eph.omega_dot);
    takeField(body[4], 0, &eph.idot);
    double week_value = 0.0;
    takeField(body[4], 2, &week_value);
    eph.week = static_cast<int>(std::lround(week_value));
    takeField(body[5], 0, &eph.accuracy);
    takeField(body[5], 1, &eph.health);
    takeField(body[5], 2, &eph.group_delay);
    takeField(body[6], 0, &eph.transmit_time);
    takeField(body[6], 1, &eph.fit_interval);

    if (!(eph.sqrt_a > 0.0) || !(eph.eccentricity >= 0.0) ||
        !(eph.eccentricity < 1.0)) {
      ++local.malformed_records;
      continue;
    }

    if (records.empty()) {
      local.first_time = eph.toc;
    }
    local.last_time = eph.toc;
    per_system[system] += 1;
    records.push_back(eph);
  }

  local.record_count = records.size();
  for (const auto& entry : per_system) {
    local.records_by_system.emplace_back(std::string(1, entry.first),
                                         entry.second);
  }
  std::sort(local.records_by_system.begin(), local.records_by_system.end());
  if (out != nullptr) {
    *out = std::move(records);
  }
  if (stats != nullptr) {
    *stats = local;
  }
  return true;
}

SatelliteState evaluateEphemeris(const BroadcastEphemeris& ephemeris,
                                 double transmit_time_sow) {
  SatelliteState state;
  const double a = ephemeris.semiMajorAxis();
  if (!(a > 0.0)) {
    return state;
  }

  const double n0 = std::sqrt(kMu / (a * a * a));
  const double n = n0 + ephemeris.delta_n;
  // Convert transmit time to the system's broadcast time scale.
  const double system_time =
      transmit_time_sow - systemTimeOffsetSeconds(ephemeris.system);
  const double tk = wrapToHalfWeek(system_time - ephemeris.toe);
  const double mean_anomaly = ephemeris.m0 + n * tk;

  const double e = ephemeris.eccentricity;
  const double eccentric_anomaly = solveKepler(mean_anomaly, e);

  const double sin_e = std::sin(eccentric_anomaly);
  const double cos_e = std::cos(eccentric_anomaly);
  const double true_anomaly =
      std::atan2(std::sqrt(1.0 - e * e) * sin_e, cos_e - e);
  const double phi = true_anomaly + ephemeris.omega;

  const double sin2phi = std::sin(2.0 * phi);
  const double cos2phi = std::cos(2.0 * phi);

  const double du = ephemeris.cus * sin2phi + ephemeris.cuc * cos2phi;
  const double dr = ephemeris.crs * sin2phi + ephemeris.crc * cos2phi;
  const double di = ephemeris.cis * sin2phi + ephemeris.cic * cos2phi;

  const double u = phi + du;
  const double r = a * (1.0 - e * cos_e) + dr;
  const double i = ephemeris.i0 + ephemeris.idot * tk + di;

  const double x_orbit = r * std::cos(u);
  const double y_orbit = r * std::sin(u);

  const double omega_e = broadcastEarthRotationRate(ephemeris.system);
  const double ascending_node = ephemeris.omega0 +
                                (ephemeris.omega_dot - omega_e) * tk -
                                omega_e * ephemeris.toe;

  const double cos_node = std::cos(ascending_node);
  const double sin_node = std::sin(ascending_node);
  const double cos_i = std::cos(i);
  const double sin_i = std::sin(i);

  state.p_ecef.x() = x_orbit * cos_node - y_orbit * cos_i * sin_node;
  state.p_ecef.y() = x_orbit * sin_node + y_orbit * cos_i * cos_node;
  state.p_ecef.z() = y_orbit * sin_i;

  // No extra BeiDou geostationary rotations are applied here.

  // Clock bias: polynomial plus relativistic eccentricity term.
  const double dt = wrapToHalfWeek(system_time - ephemeris.toc);
  const double relativistic = kRelativisticF * e * ephemeris.sqrt_a * sin_e;
  state.clock_bias = ephemeris.af0 + ephemeris.af1 * dt +
                     ephemeris.af2 * dt * dt + relativistic;
  state.clock_drift = ephemeris.af1 + 2.0 * ephemeris.af2 * dt;
  state.valid = true;
  return state;
}

SatelliteState solveSatellite(const BroadcastEphemeris& ephemeris,
                              double receive_time_sow, double pseudorange,
                              const Vec3& receiver_ecef) {
  SatelliteState state;
  // Iterate light time and satellite clock to refine transit time.
  double transit = pseudorange / kSpeedOfLight;
  for (int iteration = 0; iteration < 4; ++iteration) {
    state = evaluateEphemeris(ephemeris, receive_time_sow - transit);
    if (!state.valid) {
      return state;
    }
    const double geometric = (state.p_ecef - receiver_ecef).norm() / kSpeedOfLight;
    const double updated = geometric + state.clock_bias;
    if (std::abs(updated - transit) < 1e-12) {
      transit = updated;
      break;
    }
    transit = updated;
  }
  state = evaluateEphemeris(ephemeris, receive_time_sow - transit);
  if (!state.valid) {
    return state;
  }
  // Sagnac rotation uses the geometric transit time.
  const double geometric_transit = (state.p_ecef - receiver_ecef).norm() / kSpeedOfLight;

  // Rotate the satellite position for Earth rotation during transit
  // (Sagnac term, Rz(-omega * tau)).
  const double omega_e = broadcastEarthRotationRate(ephemeris.system);
  const double theta = omega_e * geometric_transit;
  const double cos_t = std::cos(theta);
  const double sin_t = std::sin(theta);
  // Rz(-theta).
  const Vec3 rotated(cos_t * state.p_ecef.x() + sin_t * state.p_ecef.y(),
                     -sin_t * state.p_ecef.x() + cos_t * state.p_ecef.y(),
                     state.p_ecef.z());
  state.p_ecef = rotated;

  state.geometric_range = (state.p_ecef - receiver_ecef).norm();

  if (receiver_ecef.squaredNorm() > 0.0) {
    const Geodetic here = ecefToGeodetic(receiver_ecef);
    const Mat3 ecef_to_ned = ecefToNedRotation(here);
    const Vec3 line_of_sight = ecef_to_ned * (state.p_ecef - receiver_ecef);
    const double horizontal = std::hypot(line_of_sight.x(), line_of_sight.y());
    state.elevation_rad = std::atan2(-line_of_sight.z(), horizontal);
  }
  return state;
}

const BroadcastEphemeris* selectEphemeris(
    const std::vector<BroadcastEphemeris>& ephemerides,
    const std::string& satellite, double time_sow, double max_age_seconds) {
  const BroadcastEphemeris* best = nullptr;
  double best_age = max_age_seconds;
  for (const BroadcastEphemeris& candidate : ephemerides) {
    if (candidate.satellite != satellite) {
      continue;
    }
    const double age = std::abs(wrapToHalfWeek(time_sow - candidate.toc));
    if (age <= best_age) {
      best_age = age;
      best = &candidate;
    }
  }
  return best;
}

}  // namespace jo
