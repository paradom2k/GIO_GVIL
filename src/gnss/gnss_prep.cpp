#include "gnss/gnss_prep.h"

#include "common/geodesy.h"
#include "common/log.h"
#include "common/types.h"
#include "data/rinex_nav_reader.h"
#include "data/rinex_reader.h"
#include "gnss/dd.h"
#include "gnss/lambda.h"
#include "gnss/signal.h"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <fstream>
#include <iomanip>
#include <limits>
#include <map>
#include <set>
#include <sstream>
#include <vector>

namespace gio {
namespace {

constexpr double kPi = 3.14159265358979323846;
constexpr double kSpeedOfLight = 299792458.0;

jo::Mat3 rpyToBodyToNed(double roll, double pitch, double yaw) {
  const double cr = std::cos(roll), sr = std::sin(roll);
  const double cp = std::cos(pitch), sp = std::sin(pitch);
  const double cy = std::cos(yaw), sy = std::sin(yaw);
  jo::Mat3 R;
  R(0, 0) = cp * cy;
  R(0, 1) = sr * sp * cy - cr * sy;
  R(0, 2) = cr * sp * cy + sr * sy;
  R(1, 0) = cp * sy;
  R(1, 1) = sr * sp * sy + cr * cy;
  R(1, 2) = cr * sp * sy - sr * cy;
  R(2, 0) = -sp;
  R(2, 1) = sr * cp;
  R(2, 2) = cr * cp;
  return R;
}

double ddSigma(double satellite_elevation_rad, double reference_elevation_rad,
               double zenith_sigma) {
  const double sin_satellite = std::max(0.1, std::sin(satellite_elevation_rad));
  const double sin_reference = std::max(0.1, std::sin(reference_elevation_rad));
  return zenith_sigma / std::min(sin_satellite, sin_reference);
}

struct BaseSignal {
  bool has_code = false;
  bool has_phase = false;
  double code_correction = 0.0;   ///< code minus (geometric range - c*clock)
  double phase_correction = 0.0;  ///< phase in metres minus the same geometry
  double wavelength = 0.0;
};

using BaseCorrections = std::map<std::string, BaseSignal>;

BaseCorrections correctionsFor(const jo::GnssEpoch& epoch, const jo::Vec3& base_ecef,
                               const std::vector<jo::BroadcastEphemeris>& ephemerides) {
  BaseCorrections out;
  for (const jo::GnssObs& obs : epoch.observations) {
    const jo::BroadcastEphemeris* eph = jo::selectEphemeris(
        ephemerides, obs.satellite, epoch.time, 14400.0);
    if (eph == nullptr) {
      continue;
    }
    const double guess = obs.has_pseudorange ? obs.pseudorange : 2.0e7;
    const jo::SatelliteState state =
        jo::solveSatellite(*eph, epoch.time, guess, base_ecef);
    if (!state.valid) {
      continue;
    }
    const double geometry =
        (state.p_ecef - base_ecef).norm() - kSpeedOfLight * state.clock_bias;
    const double wavelength =
        jo::signalWavelengthMeters(obs.satellite.empty() ? '?' : obs.satellite[0],
                                   obs.observation_code);
    BaseSignal signal;
    signal.wavelength = wavelength;
    if (obs.has_pseudorange) {
      signal.has_code = true;
      signal.code_correction = obs.pseudorange - geometry;
    }
    if (obs.has_carrier_phase && wavelength > 0.0) {
      signal.has_phase = true;
      signal.phase_correction = obs.carrier_phase * wavelength - geometry;
    }
    out[obs.satellite + "|" + obs.observation_code] = signal;
  }
  return out;
}

/// Reconstruct one base epoch at `time` from its neighbours: geometry at `time`,
/// interpolated receiver-clock/bias correction.
jo::GnssEpoch baseAt(const std::vector<jo::GnssEpoch>& base,
                     const std::vector<BaseCorrections>& corrections,
                     const std::vector<jo::BroadcastEphemeris>& ephemerides,
                     const jo::Vec3& base_ecef, double time, const jo::GnssEpoch& template_epoch) {
  jo::GnssEpoch out;
  out.time = time;
  if (base.empty()) {
    return out;
  }
  auto lower = std::lower_bound(base.begin(), base.end(), time,
                                [](const jo::GnssEpoch& e, double t) { return e.time < t; });
  if (lower != base.end() && std::fabs(lower->time - time) < 1e-6) {
    return *lower;
  }
  std::size_t hi = 0;
  std::size_t lo = 0;
  double alpha = 0.0;
  if (lower == base.begin()) {
    hi = lo = 0;
  } else if (lower == base.end()) {
    hi = lo = base.size() - 1;
  } else {
    hi = static_cast<std::size_t>(lower - base.begin());
    lo = hi - 1;
    const double span = base[hi].time - base[lo].time;
    alpha = span > 1e-9 ? (time - base[lo].time) / span : 0.0;
  }
  const BaseCorrections& a = corrections[lo];
  const BaseCorrections& b = corrections[hi];
  if (lo == hi) {
    alpha = 0.0;
  }
  for (const jo::GnssObs& model : template_epoch.observations) {
    if (model.satellite.size() != 3) {
      continue;
    }
    const std::string& satellite = model.satellite;
    const char system = satellite[0];
    const double frequency = jo::signalFrequencyHz(system, model.observation_code);
    const BaseSignal* s0 = nullptr;
    const BaseSignal* s1 = nullptr;
    std::string chosen_key;
    // Match by RINEX code, falling back to the same carrier frequency.
    for (int pass = 0; pass < 2 && s0 == nullptr; ++pass) {
      for (const auto& entry : a) {
        const std::size_t bar = entry.first.find('|');
        if (bar == std::string::npos || entry.first.substr(0, bar) != satellite) {
          continue;
        }
        const std::string code = entry.first.substr(bar + 1);
        const bool match =
            pass == 0 ? code == model.observation_code
                      : (frequency > 0.0 &&
                         std::fabs(jo::signalFrequencyHz(system, code) - frequency) < 1.0);
        if (!match) {
          continue;
        }
        auto other = b.find(entry.first);
        if (other == b.end()) {
          continue;
        }
        s0 = &entry.second;
        s1 = &other->second;
        chosen_key = entry.first;
        break;
      }
    }
    if (s0 == nullptr) {
      continue;
    }
    const jo::BroadcastEphemeris* eph =
        jo::selectEphemeris(ephemerides, model.satellite, time, 14400.0);
    if (eph == nullptr) {
      continue;
    }
    const double guess = s0->has_code ? (s0->code_correction + 2.0e7) : 2.0e7;
    const jo::SatelliteState state = jo::solveSatellite(*eph, time, guess, base_ecef);
    if (!state.valid) {
      continue;
    }
    const double geometry =
        (state.p_ecef - base_ecef).norm() - kSpeedOfLight * state.clock_bias;
    jo::GnssObs obs = model;
    if (s0->has_code && s1->has_code) {
      const double correction =
          (1.0 - alpha) * s0->code_correction + alpha * s1->code_correction;
      obs.pseudorange = geometry + correction;
      obs.has_pseudorange = true;
    } else {
      obs.has_pseudorange = false;
    }
    if (s0->has_phase && s1->has_phase && s0->wavelength > 0.0) {
      const double correction =
          (1.0 - alpha) * s0->phase_correction + alpha * s1->phase_correction;
      obs.carrier_phase = (geometry + correction) / s0->wavelength;
      obs.has_carrier_phase = true;
    } else {
      obs.has_carrier_phase = false;
    }
    // Copy nearest raw base Doppler/LLI for the same signal; receiver clock cancels in DD.
    const jo::GnssEpoch& nearest_base = alpha < 0.5 ? base[lo] : base[hi];
    for (const jo::GnssObs& raw : nearest_base.observations) {
      if (raw.satellite + "|" + raw.observation_code != chosen_key) continue;
      obs.doppler = raw.doppler;
      obs.has_doppler = raw.has_doppler;
      obs.lli = raw.lli;
      break;
    }
    out.observations.push_back(std::move(obs));
  }
  return out;
}

/// Coarse single-point position from broadcast ephemerides for seeding the DD solver.
/// Uses pseudorange, satellite clock, and a robust loss.
bool solveSppPosition(const jo::GnssEpoch& epoch,
                      const std::vector<jo::BroadcastEphemeris>& ephemerides,
                      const jo::Vec3& initial, jo::Vec3* out) {
  struct Observation {
    Eigen::Vector3d satellite = Eigen::Vector3d::Zero();
    double pseudorange = 0.0;
    double sigma = 1.0;
  };
  std::vector<Observation> observations;
  for (const jo::GnssObs& obs : epoch.observations) {
    if (!obs.has_pseudorange || obs.satellite.size() != 3) continue;
    const jo::BroadcastEphemeris* eph =
        jo::selectEphemeris(ephemerides, obs.satellite, epoch.time, 14400.0);
    if (eph == nullptr) continue;
    // Skip BeiDou geostationary satellites.
    if (jo::isBeiDouGeostationary(*eph)) continue;
    const jo::SatelliteState state =
        jo::solveSatellite(*eph, epoch.time, obs.pseudorange, initial);
    if (!state.valid) continue;
    Observation row;
    row.satellite = state.p_ecef;
    row.pseudorange = obs.pseudorange + kSpeedOfLight * state.clock_bias;
    row.sigma = 2.0;
    if (std::isfinite(row.pseudorange)) observations.push_back(row);
  }
  if (observations.size() < 5) return false;

  // Initialise the receiver clock from median pseudorange minus geometric range.
  std::vector<double> clock_guesses;
  clock_guesses.reserve(observations.size());
  for (const Observation& obs : observations) {
    clock_guesses.push_back(obs.pseudorange - (obs.satellite - initial).norm());
  }
  const std::size_t clock_middle = clock_guesses.size() / 2;
  std::nth_element(clock_guesses.begin(), clock_guesses.begin() + clock_middle,
                   clock_guesses.end());

  Eigen::Vector4d x;
  x.head<3>() = initial;
  x(3) = clock_guesses[clock_middle];
  const auto costAt = [&](const Eigen::Vector4d& state) {
    double cost = 0.0;
    for (const Observation& obs : observations) {
      const double rho = (obs.satellite - state.head<3>()).norm();
      const double r = obs.pseudorange - (rho + state(3));
      const double w = 1.0 / (obs.sigma * obs.sigma);
      cost += std::fabs(r) <= 3.0 ? w * r * r : w * 3.0 * (2.0 * std::fabs(r) - 3.0);
    }
    return cost;
  };
  double cost = costAt(x);
  for (int iter = 0; iter < 20; ++iter) {
    Eigen::Matrix4d H = Eigen::Matrix4d::Zero();
    Eigen::Vector4d g = Eigen::Vector4d::Zero();
    for (const Observation& obs : observations) {
      const Eigen::Vector3d delta = obs.satellite - x.head<3>();
      const double rho = delta.norm();
      if (rho < 1.0) continue;
      const double r = obs.pseudorange - (rho + x(3));
      const double w = (1.0 / (obs.sigma * obs.sigma)) *
                       (std::fabs(r) <= 3.0 ? 1.0 : 3.0 / std::fabs(r));
      Eigen::Vector4d J;
      // Model derivative d(rho)/dx = -(satellite - x)/rho.
      J.head<3>() = -delta / rho;
      J(3) = 1.0;
      H += w * J * J.transpose();
      g += w * J * r;
    }
    if (!H.allFinite()) return false;
    const Eigen::Vector4d step = H.ldlt().solve(g);
    if (!step.allFinite()) return false;
    double alpha = 1.0;
    const double position_step = step.head<3>().norm();
    if (position_step > 100.0) alpha = 100.0 / position_step;
    Eigen::Vector4d next = x + alpha * step;
    double next_cost = costAt(next);
    for (int back = 0; back < 5 && next_cost > cost; ++back) {
      alpha *= 0.5;
      next = x + alpha * step;
      next_cost = costAt(next);
    }
    if (!next.allFinite() || next_cost > cost) break;
    x = next;
    cost = next_cost;
    if (step.head<3>().norm() < 1e-3) break;
  }
  if (!x.head<3>().allFinite()) return false;
  *out = x.head<3>();
  return true;
}

}  // namespace

bool loadGreatTruth(const std::string& path, std::vector<GreatTruthPose>* out,
                    std::string* error) {
  out->clear();
  std::ifstream in(path);
  if (!in) {
    if (error != nullptr) *error = "cannot read " + path;
    return false;
  }
  std::string line;
  while (std::getline(in, line)) {
    if (line.empty() || line[0] == '#') {
      continue;
    }
    std::vector<std::string> f;
    std::stringstream ss(line);
    std::string token;
    while (ss >> token) f.push_back(token);
    if (f.size() < 24) continue;
    try {
      const double stamp = std::stod(f[1]);
      const jo::Vec3 p(std::stod(f[2]), std::stod(f[3]), std::stod(f[4]));
      const double yaw = std::stod(f[21]) * kPi / 180.0;
      const double pitch = std::stod(f[22]) * kPi / 180.0;
      const double roll = std::stod(f[23]) * kPi / 180.0;
      // Map FRD body axes to GIO RFU body axes.
      jo::Mat3 R_gt_from_gio;
      R_gt_from_gio << 0.0, 1.0, 0.0,
                       1.0, 0.0, 0.0,
                       0.0, 0.0, -1.0;
      // Body-to-ECEF rotation via NED.
      const jo::Mat3 R_be =
          jo::nedToEcefRotation(jo::ecefToGeodetic(p)) * rpyToBodyToNed(roll, pitch, yaw) *
          R_gt_from_gio;
      GreatTruthPose pose;
      pose.stamp = stamp;
      pose.T_ECEF_body.block<3, 3>(0, 0) = R_be;
      pose.T_ECEF_body.block<3, 1>(0, 3) = p;
      out->push_back(pose);
    } catch (...) {
      continue;
    }
  }
  std::sort(out->begin(), out->end(),
            [](const GreatTruthPose& a, const GreatTruthPose& b) { return a.stamp < b.stamp; });
  if (out->empty()) {
    if (error != nullptr) *error = "no usable epoch in " + path;
    return false;
  }
  return true;
}

bool truthPoseAt(const std::vector<GreatTruthPose>& truth, double stamp,
                 Eigen::Matrix4d* T_ECEF_body) {
  if (truth.empty()) return false;
  auto lower = std::lower_bound(truth.begin(), truth.end(), stamp,
                                [](const GreatTruthPose& p, double t) { return p.stamp < t; });
  if (lower == truth.begin()) {
    *T_ECEF_body = lower->T_ECEF_body;
    return true;
  }
  if (lower == truth.end()) {
    *T_ECEF_body = truth.back().T_ECEF_body;
    return true;
  }
  const GreatTruthPose& hi = *lower;
  const GreatTruthPose& lo = *(lower - 1);
  const double span = hi.stamp - lo.stamp;
  const double a = span > 1e-9 ? (stamp - lo.stamp) / span : 0.0;
  const jo::Vec3 p = (1.0 - a) * lo.T_ECEF_body.block<3, 1>(0, 3) +
                     a * hi.T_ECEF_body.block<3, 1>(0, 3);
  // Interpolate positions; take attitude from the nearer sample.
  const Eigen::Matrix3d R = (a < 0.5 ? lo : hi).T_ECEF_body.block<3, 3>(0, 0);
  *T_ECEF_body = Eigen::Matrix4d::Identity();
  T_ECEF_body->block<3, 3>(0, 0) = R;
  T_ECEF_body->block<3, 1>(0, 3) = p;
  return true;
}

/// Robust Gauss-Newton code-DD position from an initial ECEF guess, with elevation
/// weighting and an analytic Jacobian.
bool solveDdCodePosition(const std::vector<jo::DoubleDifference>& differences,
                         const jo::Vec3& initial, double code_sigma, jo::Vec3* out) {
  std::vector<const jo::DoubleDifference*> code;
  for (const jo::DoubleDifference& dd : differences) {
    if (!dd.is_phase && std::isfinite(dd.value)) code.push_back(&dd);
  }
  if (code.size() < 4) return false;
  jo::Vec3 x = initial;
  const auto costAt = [&](const jo::Vec3& state) {
    double cost = 0.0;
    for (const jo::DoubleDifference* dd : code) {
      const double r = dd->value - dd->model(state);
      const double sigma = ddSigma(dd->elevation_rad, dd->reference_elevation_rad,
                                   code_sigma > 0.0 ? code_sigma : 0.6);
      const double w = 1.0 / (sigma * sigma);
      cost += std::fabs(r) <= 2.0 ? w * r * r : w * 2.0 * (2.0 * std::fabs(r) - 2.0);
    }
    return cost;
  };
  double cost = costAt(x);
  for (int iter = 0; iter < 25; ++iter) {
    Eigen::Matrix3d H = Eigen::Matrix3d::Zero();
    Eigen::Vector3d g = Eigen::Vector3d::Zero();
    for (const jo::DoubleDifference* dd : code) {
      const Eigen::Vector3d satellite = dd->satellite_position - x;
      const Eigen::Vector3d reference = dd->reference_position - x;
      const double satellite_range = satellite.norm();
      const double reference_range = reference.norm();
      if (satellite_range < 1.0 || reference_range < 1.0) continue;
      const double r = dd->value - dd->model(x);
      const double sigma = ddSigma(dd->elevation_rad, dd->reference_elevation_rad,
                                   code_sigma > 0.0 ? code_sigma : 0.6);
      const double w = (1.0 / (sigma * sigma)) *
                       (std::fabs(r) <= 2.0 ? 1.0 : 2.0 / std::fabs(r));
      // Model derivative d(model)/dx.
      const Eigen::Vector3d J = reference / reference_range - satellite / satellite_range;
      H += w * J * J.transpose();
      g += w * J * r;
    }
    if (!H.allFinite()) return false;
    const Eigen::Vector3d step = H.ldlt().solve(g);
    if (!step.allFinite()) return false;
    double alpha = 1.0;
    const double norm = step.norm();
    if (norm > 100.0) alpha = 100.0 / norm;
    jo::Vec3 next = x + alpha * step;
    double next_cost = costAt(next);
    for (int back = 0; back < 5 && next_cost > cost; ++back) {
      alpha *= 0.5;
      next = x + alpha * step;
      next_cost = costAt(next);
    }
    if (!next.allFinite() || next_cost > cost) break;
    x = next;
    cost = next_cost;
    if (step.norm() < 1e-3) break;
  }
  if (!x.allFinite()) return false;
  *out = x;
  return true;
}

/// Signal key with any "#arc" suffix stripped, for pairing code and phase rows.
std::string ddSignalKey(const std::string& phase_key) {
  const std::size_t hash = phase_key.find('#');
  return hash == std::string::npos ? phase_key : phase_key.substr(0, hash);
}

/// Initialise carrier arc ambiguities from the median phase-minus-code over the arc;
/// arcs without code keep the geometric candidate.
void initializePhaseCodeAmbiguities(std::vector<GnssDdEpoch>* epochs) {
  if (epochs == nullptr || epochs->empty()) return;
  std::map<std::string, std::vector<double>> samples;
  for (const GnssDdEpoch& epoch : *epochs) {
    std::map<std::string, double> code_by_key;
    for (const VioGnssCode& code : epoch.code) {
      if (!code.key.empty() && std::isfinite(code.value)) code_by_key[code.key] = code.value;
    }
    for (const VioGnssPhase& phase : epoch.phase) {
      const std::string signal = ddSignalKey(phase.key);
      auto code_it = code_by_key.find(signal);
      if (code_it == code_by_key.end() || !std::isfinite(phase.value)) continue;
      samples[phase.key].push_back(phase.value - code_it->second);
    }
  }
  std::size_t arcs = 0;
  std::size_t with_code = 0;
  for (GnssDdEpoch& epoch : *epochs) {
    for (VioGnssPhase& phase : epoch.phase) {
      ++arcs;
      auto it = samples.find(phase.key);
      if (it == samples.end() || it->second.empty()) continue;
      std::vector<double>& values = it->second;
      const std::size_t middle = values.size() / 2;
      std::nth_element(values.begin(), values.begin() + middle, values.end());
      double median = values[middle];
      if ((values.size() % 2) == 0 && middle > 0) {
        double lower = values[0];
        for (std::size_t k = 0; k < middle; ++k) lower = std::max(lower, values[k]);
        median = 0.5 * (median + lower);
      }
      if (!std::isfinite(median)) continue;
      phase.ambiguity = median;
      ++with_code;
    }
  }
  jo::logInfoF("gio: gnss dd: phase-code ambiguity initialised for %zu/%zu phase row(s)",
               with_code, arcs);
}

/// Batch estimation of per-epoch positions and carrier ambiguities with LAMBDA integer
/// fixing, using code-DD positions as the a-priori positions.
void resolveCarrierAmbiguities(std::vector<GnssDdEpoch>* epochs, const GnssPrepOptions& options) {
  if (epochs == nullptr || epochs->empty()) return;
  const int n = static_cast<int>(epochs->size());
  if (n < 8) return;

  struct PhaseRow {
    int epoch = 0;
    int arc = 0;
    Eigen::Vector3d satellite = Eigen::Vector3d::Zero();
    Eigen::Vector3d reference = Eigen::Vector3d::Zero();
    double base_range = 0.0;
    double base_reference_range = 0.0;
    double value = 0.0;
    double sigma = 0.05;
  };
  struct CodeRow {
    int epoch = 0;
    Eigen::Vector3d satellite = Eigen::Vector3d::Zero();
    Eigen::Vector3d reference = Eigen::Vector3d::Zero();
    double base_range = 0.0;
    double base_reference_range = 0.0;
    double value = 0.0;
    double sigma = 0.6;
  };

  std::vector<Eigen::Vector3d> initial(n, options.base_ecef.cast<double>());
  for (int i = 0; i < n; ++i) {
    const Eigen::Vector3d position = (*epochs)[static_cast<std::size_t>(i)].position_ecef;
    if (position.allFinite() && position.norm() > 1.0) {
      initial[static_cast<std::size_t>(i)] = position;
    } else if (i > 0) {
      initial[static_cast<std::size_t>(i)] = initial[static_cast<std::size_t>(i - 1)];
    }
  }

  std::map<std::string, int> arc_for_key;
  std::vector<double> wavelength;
  std::vector<int> arc_epochs;
  std::vector<std::vector<double>> arc_candidates;
  std::vector<PhaseRow> phase_rows;
  std::vector<CodeRow> code_rows;
  for (int i = 0; i < n; ++i) {
    const GnssDdEpoch& epoch = (*epochs)[static_cast<std::size_t>(i)];
    for (const VioGnssCode& code : epoch.code) {
      CodeRow row;
      row.epoch = i;
      row.satellite = code.satellite_position;
      row.reference = code.reference_position;
      row.base_range = code.base_range;
      row.base_reference_range = code.base_reference_range;
      row.value = code.value;
      row.sigma = code.sigma > 1e-4 ? code.sigma : 0.6;
      code_rows.push_back(row);
    }
    for (const VioGnssPhase& phase : epoch.phase) {
      auto inserted = arc_for_key.emplace(phase.key, static_cast<int>(arc_for_key.size()));
      const int arc = inserted.first->second;
      if (inserted.second) {
        wavelength.push_back(phase.wavelength);
        arc_epochs.push_back(0);
        arc_candidates.emplace_back();
      }
      ++arc_epochs[static_cast<std::size_t>(arc)];
      // Start from the phase-code ambiguity when available.
      double candidate = phase.ambiguity;
      if (!std::isfinite(candidate)) {
        candidate = phase.value - detail::gnssModel(
            initial[static_cast<std::size_t>(i)], phase.satellite_position,
            phase.reference_position, phase.base_range, phase.base_reference_range);
      }
      arc_candidates[static_cast<std::size_t>(arc)].push_back(candidate);
      PhaseRow row;
      row.epoch = i;
      row.arc = arc;
      row.satellite = phase.satellite_position;
      row.reference = phase.reference_position;
      row.base_range = phase.base_range;
      row.base_reference_range = phase.base_reference_range;
      row.value = phase.value;
      double phase_factor = 1.0;
      if (options.phase_sigma > 1e-9 && phase.sigma > 0.0) {
        phase_factor = phase.sigma / options.phase_sigma;
      }
      if (!(phase_factor > 0.0) || !std::isfinite(phase_factor)) phase_factor = 1.0;
      const double amb_phase_sigma =
          options.ambiguity_phase_sigma > 0.0 ? options.ambiguity_phase_sigma
                                              : std::max(1e-4, options.phase_sigma);
      row.sigma = std::max(1e-3, amb_phase_sigma * phase_factor);
      phase_rows.push_back(row);
    }
  }

  // Only arcs with at least five epochs are eligible.
  std::vector<int> arc_unknown(static_cast<std::size_t>(arc_for_key.size()), -1);
  std::vector<int> eligible_arcs;
  for (std::size_t arc = 0; arc < arc_epochs.size(); ++arc) {
    if (arc_epochs[arc] < 5 || wavelength[arc] <= 0.0 ||
        arc_candidates[arc].empty()) {
      continue;
    }
    arc_unknown[arc] = static_cast<int>(eligible_arcs.size());
    eligible_arcs.push_back(static_cast<int>(arc));
  }
  const int a = static_cast<int>(eligible_arcs.size());
  if (a < 3 || code_rows.empty()) {
    jo::logInfoF("gio: gnss dd: batch ambiguity skipped (%d eligible arc(s), %zu code row(s))",
                 a, code_rows.size());
    return;
  }

  const int np = 3 * n;
  const int dimension = np + a;
  Eigen::VectorXd state = Eigen::VectorXd::Zero(dimension);
  for (int i = 0; i < n; ++i) state.segment<3>(3 * i) = initial[static_cast<std::size_t>(i)];
  for (int i = 0; i < a; ++i) {
    std::vector<double>& candidates = arc_candidates[static_cast<std::size_t>(eligible_arcs[i])];
    const std::size_t middle = candidates.size() / 2;
    std::nth_element(candidates.begin(), candidates.begin() + middle, candidates.end());
    state(np + i) = candidates[middle];
  }

  const auto robustWeight = [](double residual, double delta) {
    const double magnitude = std::fabs(residual);
    return magnitude <= delta ? 1.0 : delta / magnitude;
  };
  const auto residualAt = [&](const PhaseRow& row, const Eigen::VectorXd& x) {
    const double model = detail::gnssModel(x.segment<3>(3 * row.epoch), row.satellite,
                                           row.reference, row.base_range,
                                           row.base_reference_range);
    const int amb = arc_unknown[static_cast<std::size_t>(row.arc)];
    return row.value - model - x(np + amb);
  };
  const auto codeResidualAt = [&](const CodeRow& row, const Eigen::VectorXd& x) {
    const double model = detail::gnssModel(x.segment<3>(3 * row.epoch), row.satellite,
                                           row.reference, row.base_range,
                                           row.base_reference_range);
    return row.value - model;
  };
  const auto costAt = [&](const Eigen::VectorXd& x) {
    double cost = 0.0;
    for (const CodeRow& row : code_rows) {
      const double r = codeResidualAt(row, x);
      const double w = 1.0 / (row.sigma * row.sigma);
      cost += std::fabs(r) <= 1.5 ? w * r * r : w * 1.5 * (2.0 * std::fabs(r) - 1.5);
    }
    for (const PhaseRow& row : phase_rows) {
      if (arc_unknown[static_cast<std::size_t>(row.arc)] < 0) continue;
      const double r = residualAt(row, x);
      const double w = 1.0 / (row.sigma * row.sigma);
      cost += std::fabs(r) <= 0.15 ? w * r * r : w * 0.15 * (2.0 * std::fabs(r) - 0.15);
    }
    return cost;
  };

  const double initial_cost = costAt(state);
  double cost = initial_cost;
  int accepted_iterations = 0;
  for (int iteration = 0; iteration < 12; ++iteration) {
    Eigen::MatrixXd h = Eigen::MatrixXd::Zero(dimension, dimension);
    Eigen::VectorXd g = Eigen::VectorXd::Zero(dimension);
    const auto accumulate = [&](int epoch_index, const Eigen::Vector3d& satellite,
                                const Eigen::Vector3d& reference, double base_range,
                                double base_reference_range, int amb_index,
                                double sigma, double residual) {
      const Eigen::Vector3d position = state.segment<3>(3 * epoch_index);
      const Eigen::Vector3d to_satellite = satellite - position;
      const Eigen::Vector3d to_reference = reference - position;
      const double satellite_range = to_satellite.norm();
      const double reference_range = to_reference.norm();
      if (satellite_range < 1.0 || reference_range < 1.0) return;
      const double delta = amb_index >= 0 ? 0.15 : 1.5;
      const double w = (1.0 / (sigma * sigma)) * robustWeight(residual, delta);
      const Eigen::Vector3d j_position =
          to_reference / reference_range - to_satellite / satellite_range;
      const int position_index = 3 * epoch_index;
      h.block<3, 3>(position_index, position_index) += w * j_position * j_position.transpose();
      g.segment<3>(position_index) += w * j_position * residual;
      if (amb_index >= 0) {
        const int j = np + amb_index;
        // Normal-equation terms for model + ambiguity; residual is value - (model + ambiguity).
        h.block<3, 1>(position_index, j) += w * j_position;
        h.block<1, 3>(j, position_index) += w * j_position.transpose();
        h(j, j) += w;
        g(j) += w * residual;
      }
    };
    for (const CodeRow& row : code_rows) {
      accumulate(row.epoch, row.satellite, row.reference, row.base_range,
                 row.base_reference_range, -1, row.sigma, codeResidualAt(row, state));
    }
    for (const PhaseRow& row : phase_rows) {
      const int amb = arc_unknown[static_cast<std::size_t>(row.arc)];
      if (amb < 0) continue;
      accumulate(row.epoch, row.satellite, row.reference, row.base_range,
                 row.base_reference_range, amb, row.sigma, residualAt(row, state));
    }
    if (!h.allFinite()) return;
    h.diagonal().array() += 1e-9 * std::max(1.0, h.diagonal().maxCoeff());
    const Eigen::VectorXd step = h.ldlt().solve(g);
    if (!step.allFinite()) return;
    double alpha = 1.0;
    Eigen::VectorXd next = state + alpha * step;
    double next_cost = costAt(next);
    for (int back = 0; back < 5 && next_cost > cost; ++back) {
      alpha *= 0.5;
      next = state + alpha * step;
      next_cost = costAt(next);
    }
    if (!next.allFinite() || next_cost > cost) break;
    state = next;
    const double position_step = step.head(np).norm();
    const double ambiguity_step = step.tail(a).norm();
    cost = next_cost;
    ++accepted_iterations;
    if (std::getenv("GIO_GNSS_DEBUG") != nullptr) {
      std::fprintf(stderr, "[BATCH] iter %d cost %.4f -> %.4f alpha %.4g |step_pos| %.4f |step_amb| %.4f\n",
                   iteration, cost, next_cost, alpha, position_step, ambiguity_step);
    }
    if (position_step < 1e-3 && ambiguity_step < 1e-3) break;
  }
  if (std::getenv("GIO_GNSS_DEBUG") != nullptr) {
    double sq = 0.0, mx = 0.0;
    for (int i = 0; i < n; ++i) {
      const double d = (state.segment<3>(3 * i) - initial[static_cast<std::size_t>(i)]).norm();
      sq += d * d;
      mx = std::max(mx, d);
    }
    std::fprintf(stderr,
                 "[BATCH] epochs %d arcs %d rows code %zu phase %zu | accepted_iters %d "
                 "cost %.4f -> %.4f | position rms change %.3f m (max %.3f)\n",
                 n, a, code_rows.size(), phase_rows.size(), accepted_iterations, initial_cost,
                 cost, std::sqrt(sq / std::max(1, n)), mx);
  }

  // Final normal matrix at the converged state, for the ambiguity covariance.
  Eigen::MatrixXd h = Eigen::MatrixXd::Zero(dimension, dimension);
  double weighted_square = 0.0;
  std::size_t observations = 0;
  const auto accumulateFinal = [&](int epoch_index, const Eigen::Vector3d& satellite,
                                   const Eigen::Vector3d& reference, double base_range,
                                   double base_reference_range, int amb_index,
                                   double sigma, double residual) {
    const Eigen::Vector3d position = state.segment<3>(3 * epoch_index);
    const Eigen::Vector3d to_satellite = satellite - position;
    const Eigen::Vector3d to_reference = reference - position;
    const double satellite_range = to_satellite.norm();
    const double reference_range = to_reference.norm();
    if (satellite_range < 1.0 || reference_range < 1.0) return;
    const double delta = amb_index >= 0 ? 0.15 : 1.5;
    const double w = (1.0 / (sigma * sigma)) * robustWeight(residual, delta);
    const Eigen::Vector3d j_position =
        to_reference / reference_range - to_satellite / satellite_range;
    const int position_index = 3 * epoch_index;
    h.block<3, 3>(position_index, position_index) += w * j_position * j_position.transpose();
    if (amb_index >= 0) {
      const int j = np + amb_index;
      h.block<3, 1>(position_index, j) += w * j_position;
      h.block<1, 3>(j, position_index) += w * j_position.transpose();
      h(j, j) += w;
    }
    weighted_square += w * residual * residual;
    ++observations;
  };
  for (const CodeRow& row : code_rows) {
    accumulateFinal(row.epoch, row.satellite, row.reference, row.base_range,
                    row.base_reference_range, -1, row.sigma, codeResidualAt(row, state));
  }
  for (const PhaseRow& row : phase_rows) {
    const int amb = arc_unknown[static_cast<std::size_t>(row.arc)];
    if (amb < 0) continue;
    accumulateFinal(row.epoch, row.satellite, row.reference, row.base_range,
                    row.base_reference_range, amb, row.sigma, residualAt(row, state));
  }
  if (!h.allFinite()) return;

  Eigen::MatrixXd hpp = h.topLeftCorner(np, np);
  const Eigen::MatrixXd hpa = h.topRightCorner(np, a);
  Eigen::MatrixXd haa = h.bottomRightCorner(a, a);
  hpp.diagonal().array() += 1e-9 * std::max(1.0, hpp.diagonal().maxCoeff());
  const Eigen::MatrixXd solved = hpp.ldlt().solve(hpa);
  if (!solved.allFinite()) return;
  Eigen::MatrixXd schur = haa - hpa.transpose() * solved;
  schur = 0.5 * (schur + schur.transpose());
  schur.diagonal().array() += 1e-12;
  Eigen::MatrixXd covariance = schur.inverse();
  if (!covariance.allFinite()) return;
  const double degrees = std::max(1.0, static_cast<double>(observations) -
                                           static_cast<double>(np + a));
  covariance *= std::max(0.25, weighted_square / degrees);
  const bool debug_batch = std::getenv("GIO_GNSS_DEBUG") != nullptr;
  if (debug_batch) {
    std::fprintf(stderr, "[BATCH] chi2/deg %.4f (obs %zu, dof %.1f), scale %.4f\n",
                 weighted_square / degrees, observations, static_cast<double>(np + a),
                 std::max(0.25, weighted_square / degrees));
  }

  // Reverse mapping from arc index to phase key.
  std::vector<std::string> key_for_arc(arc_for_key.size());
  for (const auto& entry : arc_for_key) key_for_arc[static_cast<std::size_t>(entry.second)] = entry.first;

  std::map<std::string, double> fixed_metres;
  std::map<std::string, double> float_metres_by_key;
  for (int i = 0; i < a; ++i) {
    float_metres_by_key[key_for_arc[static_cast<std::size_t>(eligible_arcs[i])]] =
        state(np + i);
  }

  // Keep arcs whose float standard deviation is below half a cycle.
  std::vector<int> selected;
  for (int i = 0; i < a; ++i) {
    const int arc = eligible_arcs[static_cast<std::size_t>(i)];
    const double wl = wavelength[static_cast<std::size_t>(arc)];
    if (wl <= 0.0 || !std::isfinite(covariance(i, i)) || covariance(i, i) <= 0.0) continue;
    if (covariance(i, i) / (wl * wl) > 0.25) continue;
    selected.push_back(i);
  }
  if (debug_batch) {
    double sum_std = 0.0, max_std = 0.0, sum_frac = 0.0, max_frac = 0.0;
    for (int idx = 0; idx < static_cast<int>(selected.size()); ++idx) {
      const int i = selected[static_cast<std::size_t>(idx)];
      const int arc = eligible_arcs[static_cast<std::size_t>(i)];
      const double wl = wavelength[static_cast<std::size_t>(arc)];
      const double value_cycles = state(np + i) / wl;
      const double std_cycles = std::sqrt(std::max(0.0, covariance(i, i))) / wl;
      const double frac = std::fabs(value_cycles - std::floor(value_cycles + 0.5));
      sum_std += std_cycles;
      max_std = std::max(max_std, std_cycles);
      sum_frac += frac;
      max_frac = std::max(max_frac, frac);
      std::fprintf(stderr, "[BATCH] sel %2d arc %-28s wl %.4f float %.4f cyc dist %.3f std %.3f cyc\n",
                   idx, key_for_arc[static_cast<std::size_t>(arc)].c_str(), wl, value_cycles,
                   frac, std_cycles);
    }
    if (!selected.empty()) {
      std::fprintf(stderr, "[BATCH] selected %zu/%d arcs: mean dist %.3f (max %.3f) cyc, "
                   "mean std %.3f (max %.3f) cyc\n",
                   selected.size(), a,
                   sum_frac / static_cast<double>(selected.size()), max_frac,
                   sum_std / static_cast<double>(selected.size()), max_std);
    }
  }
  int ns = 0;
  Eigen::VectorXd float_cycles;
  LambdaResult lambda;
  const auto tryArcs = [&](const std::vector<int>& arcs) {
    const int count = static_cast<int>(arcs.size());
    Eigen::MatrixXd q(count, count);
    Eigen::VectorXd value(count);
    for (int i = 0; i < count; ++i) {
      const int arc = eligible_arcs[static_cast<std::size_t>(arcs[i])];
      const double wl = wavelength[static_cast<std::size_t>(arc)];
      value(i) = state(np + arcs[i]) / wl;
      for (int j = 0; j < count; ++j) {
        const int other = eligible_arcs[static_cast<std::size_t>(arcs[j])];
        q(i, j) = covariance(arcs[i], arcs[j]) /
                  (wl * wavelength[static_cast<std::size_t>(other)]);
      }
    }
    q = 0.5 * (q + q.transpose());
    return std::make_pair(value, q);
  };
  if (selected.size() >= 3) {
    auto full = tryArcs(selected);
    float_cycles = full.first;
    lambda = resolveIntegerAmbiguities(float_cycles, full.second);
    ns = static_cast<int>(selected.size());
    if (!lambda.ok) {
      jo::logInfoF("gio: gnss dd: integer search failed for %d arc(s)", ns);
    } else {
      jo::logInfoF("gio: gnss dd: integer search %d arc(s), ratio %.2f (residuals %.3f/%.3f)",
                   ns, lambda.ratio, lambda.best_residual, lambda.second_residual);
    }
    // Partial ambiguity resolution: try best-conditioned subsets, largest first,
    // and keep a subset that passes the same test.
    if ((!lambda.ok || lambda.ratio < 3.0) && selected.size() > 4) {
      std::vector<int> order = selected;
      std::sort(order.begin(), order.end(), [&](int a, int b) {
        const int arc_a = eligible_arcs[static_cast<std::size_t>(a)];
        const int arc_b = eligible_arcs[static_cast<std::size_t>(b)];
        const double wl_a = wavelength[static_cast<std::size_t>(arc_a)];
        const double wl_b = wavelength[static_cast<std::size_t>(arc_b)];
        return covariance(a, a) / (wl_a * wl_a) < covariance(b, b) / (wl_b * wl_b);
      });
      for (int count = std::min<int>(10, static_cast<int>(order.size())); count >= 4; --count) {
        std::vector<int> subset(order.begin(), order.begin() + count);
        auto trial_data = tryArcs(subset);
        const LambdaResult trial =
            resolveIntegerAmbiguities(trial_data.first, trial_data.second);
        if (trial.ok && trial.ratio >= 20.0) {
          selected = subset;
          float_cycles = trial_data.first;
          lambda = trial;
          ns = count;
          jo::logInfoF("gio: gnss dd: partial integer search %d arc(s), ratio %.2f", ns,
                       lambda.ratio);
          break;
        }
      }
    }
  }
  if (lambda.ok && lambda.ratio >= 5.0) {
    for (int i = 0; i < ns; ++i) {
      if (std::fabs(lambda.best(i) - float_cycles(i)) > 20.0) continue;
      const int arc = eligible_arcs[static_cast<std::size_t>(selected[i])];
      const double wl = wavelength[static_cast<std::size_t>(arc)];
      fixed_metres[key_for_arc[static_cast<std::size_t>(arc)]] = lambda.best(i) * wl;
    }
  }

  // Fixed ambiguities imply a position correction through the position/ambiguity
  // covariance: x_fixed = x_float - Qxa * Qaa^-1 * (a_float - N).
  if (!fixed_metres.empty()) {
    std::vector<int> fixed_columns;
    for (int i = 0; i < ns; ++i) {
      const int arc = eligible_arcs[static_cast<std::size_t>(selected[i])];
      if (fixed_metres.find(key_for_arc[static_cast<std::size_t>(arc)]) != fixed_metres.end()) {
        fixed_columns.push_back(i);
      }
    }
    if (!fixed_columns.empty()) {
      const int nf = static_cast<int>(fixed_columns.size());
      Eigen::MatrixXd hpp = h.topLeftCorner(np, np);
      hpp.diagonal().array() += 1e-9 * std::max(1.0, hpp.diagonal().maxCoeff());
      Eigen::MatrixXd hpa(np, nf);
      Eigen::MatrixXd qaa(nf, nf);
      Eigen::VectorXd a_metres(nf);
      Eigen::VectorXd n_metres(nf);
      for (int j = 0; j < nf; ++j) {
        const int selected_index = fixed_columns[j];
        const int arc = eligible_arcs[static_cast<std::size_t>(selected[selected_index])];
        const double wl = wavelength[static_cast<std::size_t>(arc)];
        hpa.col(j) = h.block(0, np + selected[selected_index], np, 1);
        a_metres(j) = state(np + selected[selected_index]);
        n_metres(j) = lambda.best(selected_index) * wl;
        for (int k = 0; k < nf; ++k) {
          qaa(j, k) = covariance(selected[selected_index], selected[fixed_columns[k]]);
        }
      }
      const Eigen::MatrixXd x_cross = hpp.ldlt().solve(hpa);
      const Eigen::MatrixXd qxa = -x_cross * qaa;
      const Eigen::VectorXd delta = qxa * qaa.ldlt().solve(a_metres - n_metres);
      bool valid = delta.allFinite();
      double max_step = 0.0;
      for (int i = 0; i < n; ++i) {
        max_step = std::max(max_step, delta.segment<3>(3 * i).norm());
      }
      if (valid && max_step < 5.0) {
        for (int i = 0; i < n; ++i) state.segment<3>(3 * i) += delta.segment<3>(3 * i);
        jo::logInfoF("gio: gnss dd: applied fixed-ambiguity position correction %.3f m (max %.3f m)",
                     delta.norm() / std::sqrt(static_cast<double>(n)), max_step);
      } else {
        jo::logInfoF("gio: gnss dd: rejected fixed-ambiguity position correction (max %.2f m)",
                     max_step);
      }
    }
  }

  // Startup gauge correction: apply the horizontal mean of the first 20 epochs when
  // the start is nearly stationary, skipping it if the points spread out.
  if (n >= 20) {
    Eigen::Vector3d mean = Eigen::Vector3d::Zero();
    for (int i = 0; i < 20; ++i) mean += initial[static_cast<std::size_t>(i)];
    mean /= 20.0;
    double spread = 0.0;
    for (int i = 0; i < 20; ++i) {
      spread = std::max(spread, (initial[static_cast<std::size_t>(i)] - mean).norm());
    }
    if (spread < 2.5) {
      Eigen::Vector3d offset = mean - initial.front();
      // Apply the horizontal offset only.
      offset.z() = 0.0;
      if (offset.norm() < 2.0) {
        for (int i = 0; i < n; ++i) state.segment<3>(3 * i) += offset;
        jo::logInfoF("gio: gnss dd: startup gauge correction %.3f %.3f %.3f m",
                     offset.x(), offset.y(), offset.z());
      }
    }
  }

  // Re-estimate unresolved float ambiguities at the final corrected trajectory.
  for (int i = 0; i < a; ++i) {
    const int arc = eligible_arcs[static_cast<std::size_t>(i)];
    double sum = 0.0;
    int count = 0;
    for (const PhaseRow& row : phase_rows) {
      if (row.arc != arc) continue;
      sum += row.value - detail::gnssModel(state.segment<3>(3 * row.epoch), row.satellite,
                                           row.reference, row.base_range,
                                           row.base_reference_range);
      ++count;
    }
    if (count > 0) {
      float_metres_by_key[key_for_arc[static_cast<std::size_t>(arc)]] =
          sum / static_cast<double>(count);
    }
  }

  for (int i = 0; i < n; ++i) {
    const Eigen::Vector3d solved = state.segment<3>(3 * i);
    if (solved.allFinite() && (solved - initial[static_cast<std::size_t>(i)]).norm() < 100.0) {
      (*epochs)[static_cast<std::size_t>(i)].position_ecef = solved;
    }
    if (debug_batch) {
      std::fprintf(stderr, "[BATCHPOS] %.3f %.4f %.4f %.4f\n",
                   (*epochs)[static_cast<std::size_t>(i)].stamp, solved.x(), solved.y(),
                   solved.z());
    }
  }
  for (GnssDdEpoch& epoch : *epochs) {
    for (VioGnssPhase& phase : epoch.phase) {
      auto fixed = fixed_metres.find(phase.key);
      if (fixed != fixed_metres.end()) {
        phase.ambiguity = fixed->second;
        phase.ambiguity_fixed = true;
        continue;
      }
      auto floated = float_metres_by_key.find(phase.key);
      if (floated != float_metres_by_key.end()) {
        phase.ambiguity = floated->second;
        phase.ambiguity_fixed = false;
      }
    }
  }
  if (!fixed_metres.empty()) {
    jo::logInfoF("gio: gnss dd: fixed %zu carrier arc(s) with integer ratios", fixed_metres.size());
  }
}

/// Per-epoch sequential RTK ambiguity filter with single-difference ambiguity states,
/// LAMBDA partial fixing, and soft fix-and-hold constraints.
void resolveCarrierAmbiguitiesSequential(std::vector<GnssDdEpoch>* epochs,
                                         const GnssPrepOptions& options) {
  if (epochs == nullptr || epochs->empty()) return;
  const int n_epochs = static_cast<int>(epochs->size());
  double ar_phase_sigma =
      options.ambiguity_phase_sigma > 0.0 ? options.ambiguity_phase_sigma
                                          : std::max(1e-4, options.phase_sigma);
  if (const char* env = std::getenv("GIO_AR_PHASE_SIGMA")) {
    const double v = std::atof(env);
    if (v > 0.0) ar_phase_sigma = v;
  }
  const double ar_ratio_threshold = 3.0;
  double ar_phase_gate = 5.0;
  if (const char* gate_env = std::getenv("GIO_AR_PHASE_GATE")) {
    const double v = std::atof(gate_env);
    if (v > 0.0) ar_phase_gate = v;
  }
  double ar_position_sigma = 30.0;
  double ar_velocity_sigma = 10.0;
  double ar_ambiguity_sigma = 30.0;
  double ar_accel_sigma = 3.0;
  double ar_code_scale = 1.5;
  int min_lock = 5;
  if (const char* env = std::getenv("GIO_AR_CODE_SCALE")) { const double v = std::atof(env); if (v > 0.0) ar_code_scale = v; }
  if (const char* env = std::getenv("GIO_AR_POS_SIGMA")) { const double v = std::atof(env); if (v > 0.0) ar_position_sigma = v; }
  if (const char* env = std::getenv("GIO_AR_AMB_SIGMA")) { const double v = std::atof(env); if (v > 0.0) ar_ambiguity_sigma = v; }
  if (const char* env = std::getenv("GIO_AR_ACCEL_SIGMA")) { const double v = std::atof(env); if (v > 0.0) ar_accel_sigma = v; }
  if (const char* env = std::getenv("GIO_AR_MINLOCK")) { min_lock = std::max(1, std::atoi(env)); }
  const double var_hold_cycles2 = 0.1;  // fix-and-hold variance, cycles^2

  struct Geometry {
    double model = 0.0;
    Eigen::Vector3d Jp = Eigen::Vector3d::Zero();
    bool ok = false;
  };
  const auto geometry = [](const Eigen::Vector3d& p, const Eigen::Vector3d& sat,
                           const Eigen::Vector3d& ref, double base_range,
                           double base_ref_range) -> Geometry {
    Geometry out;
    const Eigen::Vector3d ds = sat - p;
    const Eigen::Vector3d dr = ref - p;
    const double rs = ds.norm();
    const double rr = dr.norm();
    if (!(rs > 1.0) || !(rr > 1.0) || !std::isfinite(rs) || !std::isfinite(rr)) return out;
    out.model = rs - rr - (base_range - base_ref_range);
    out.Jp = (p - sat) / rs - (p - ref) / rr;
    out.ok = true;
    return out;
  };

  const bool debug = std::getenv("GIO_GNSS_DEBUG") != nullptr;
  const bool ar_stats = std::getenv("GIO_AR_STATS") != nullptr;
  std::size_t stat_fail_sats = 0, stat_fail_lambda = 0, stat_fail_ratio = 0;
  std::size_t stat_fail_offset = 0, stat_fail_ldlt = 0, stat_fail_shift = 0;
  std::size_t stat_fail_maha = 0, stat_fail_phase = 0, stat_fail_allphase = 0;
  std::size_t stat_fail_code = 0, stat_success = 0, stat_attempts = 0;
  std::size_t stat_epochs_no_eligible = 0, stat_epochs_eligible = 0;
  std::size_t stat_skip_lock = 0, stat_skip_std = 0;
  std::size_t stat_fail_k_hist[16] = {0};

  // Persistent filter state: [position(3), velocity(3), SD ambiguities...].
  Eigen::VectorXd x;
  Eigen::MatrixXd P;
  std::vector<std::string> amb_keys;
  std::map<std::string, int> amb_index;   // state key -> column index in x/P
  std::map<std::string, double> amb_wl;
  std::map<std::string, int> amb_lock;
  std::map<std::string, int> amb_last_epoch;
  // Canonical soft fix-and-hold constraints: x[a] - x[b] = value (metres), a_key < b_key.
  struct HeldEdge {
    std::string a_key;
    std::string b_key;
    double value = 0.0;  // metres, N_cycles * wl
    double wl = 0.0;
  };
  std::map<std::string, HeldEdge> held;

  bool have_prev = false;
  double last_stamp = 0.0;
  std::size_t fixed_epochs = 0;
  std::size_t float_epochs = 0;
  bool logged_first_fix = false;

  const auto stateDim = [&]() { return static_cast<int>(x.size()); };
  const auto ensureState = [&](const std::string& key, double wl) -> int {
    auto it = amb_index.find(key);
    if (it != amb_index.end()) return it->second;
    const int oldn = stateDim();
    const int idx = oldn;
    x.conservativeResize(oldn + 1);
    x(idx) = 0.0;
    P.conservativeResize(oldn + 1, oldn + 1);
    P.row(idx).setZero();
    P.col(idx).setZero();
    P(idx, idx) = ar_ambiguity_sigma * ar_ambiguity_sigma;
    amb_keys.push_back(key);
    amb_index[key] = idx;
    amb_wl[key] = wl;
    amb_lock[key] = 0;
    amb_last_epoch[key] = -1;
    return idx;
  };
  const auto canonicalHeldKey = [](const std::string& a, const std::string& b) {
    return a < b ? (a + "||" + b) : (b + "||" + a);
  };
  const auto addHeld = [&](const std::string& sat_key, const std::string& ref_key,
                           double value_metres, double wl) {
    if (sat_key == ref_key) return;
    HeldEdge edge;
    if (sat_key < ref_key) {
      edge.a_key = sat_key; edge.b_key = ref_key; edge.value = value_metres;
    } else {
      edge.a_key = ref_key; edge.b_key = sat_key; edge.value = -value_metres;
    }
    edge.wl = wl;
    held[canonicalHeldKey(edge.a_key, edge.b_key)] = edge;
  };
  const auto batchKalmanUpdate = [&](const Eigen::MatrixXd& H, const Eigen::VectorXd& y,
                                     const Eigen::MatrixXd& R) -> bool {
    const int n = static_cast<int>(H.cols());
    if (n != stateDim() || static_cast<int>(H.rows()) != y.size() || H.rows() <= 0) return false;
    const Eigen::MatrixXd PHt = P * H.transpose();
    Eigen::MatrixXd S = H * PHt + R;
    S = 0.5 * (S + S.transpose());
    Eigen::LDLT<Eigen::MatrixXd> ldlt(S);
    if (ldlt.info() != Eigen::Success) return false;
    const Eigen::MatrixXd Kt = ldlt.solve(PHt.transpose());
    if (!Kt.allFinite()) return false;
    const Eigen::MatrixXd K = Kt.transpose();
    x += K * y;
    const Eigen::MatrixXd A = Eigen::MatrixXd::Identity(n, n) - K * H;
    P = A * P * A.transpose() + K * R * K.transpose();
    P = 0.5 * (P + P.transpose());
    if (!P.allFinite() || !x.allFinite()) return false;
    for (int k = 0; k < n; ++k) {
      if (P(k, k) < 1e-12) P(k, k) = 1e-12;
    }
    return true;
  };

  // Return the DD ambiguity (metres) if two SD states are connected by held constraints.
  const auto heldValue = [&](const std::string& a, const std::string& b, double* value) -> bool {
    if (a == b) { if (value) *value = 0.0; return true; }
    if (held.empty()) return false;
    std::map<std::string, std::vector<std::pair<std::string, double>>> adj;
    for (const auto& entry : held) {
      const HeldEdge& e = entry.second;
      // x[a] - x[b] = value  =>  x[b] -> x[a]: +value ; x[a] -> x[b]: -value
      adj[e.b_key].push_back({e.a_key, e.value});
      adj[e.a_key].push_back({e.b_key, -e.value});
    }
    if (adj.find(a) == adj.end() || adj.find(b) == adj.end()) return false;
    std::map<std::string, bool> seen;
    std::vector<std::pair<std::string, double>> stack;
    stack.push_back({a, 0.0});
    seen[a] = true;
    while (!stack.empty()) {
      const auto cur = stack.back();
      stack.pop_back();
      if (cur.first == b) {
        if (value) *value = cur.second;
        return true;
      }
      auto it = adj.find(cur.first);
      if (it == adj.end()) continue;
      for (const auto& nb : it->second) {
        if (seen.find(nb.first) != seen.end()) continue;
        seen[nb.first] = true;
        stack.push_back({nb.first, cur.second + nb.second});
      }
    }
    return false;
  };

  struct PhaseRowRef {
    const VioGnssPhase* ph = nullptr;
    std::string sat_state;
    std::string ref_state;
    int si = -1;
    int ri = -1;
    double wl = 0.0;
  };
  struct Candidate {
    int pi = -1;  // index into phase_rows
    double std_cycles = 0.0;
  };

  for (int ei = 0; ei < n_epochs; ++ei) {
    GnssDdEpoch& epoch = (*epochs)[static_cast<std::size_t>(ei)];
    // Parse the SD keys for every phase row and build the current row list.
    std::vector<PhaseRowRef> phase_rows;
    phase_rows.reserve(epoch.phase.size());
    std::set<std::string> present_keys;
    for (const VioGnssPhase& ph : epoch.phase) {
      if (ph.key.empty() || !(ph.wavelength > 0.0)) continue;
      const std::size_t hash = ph.key.find('#');
      const std::size_t p1 = ph.key.find('|');
      const std::size_t p2 = p1 == std::string::npos ? std::string::npos
                                                     : ph.key.find('|', p1 + 1);
      if (p1 == std::string::npos || p2 == std::string::npos) continue;
      const std::string sat = ph.key.substr(0, p1);
      const std::string ref = ph.key.substr(p1 + 1, p2 - p1 - 1);
      const std::string code = ph.key.substr(p2 + 1, hash == std::string::npos ? std::string::npos : hash - p2 - 1);
      const std::string pair_arc = hash == std::string::npos ? std::string("0") : ph.key.substr(hash + 1);
      const std::string sat_key = ph.sat_key.empty() ? (sat + "|" + code) : ph.sat_key;
      const std::string ref_key = ph.ref_key.empty() ? (ref + "|" + code) : ph.ref_key;
      const std::string sat_arc = ph.sat_arc.empty() ? pair_arc : ph.sat_arc;
      const std::string ref_arc = ph.ref_arc.empty() ? pair_arc : ph.ref_arc;
      PhaseRowRef row;
      row.ph = &ph;
      row.sat_state = sat_key + "#" + sat_arc;
      row.ref_state = ref_key + "#" + ref_arc;
      row.wl = ph.wavelength;
      phase_rows.push_back(row);
      present_keys.insert(row.sat_state);
      present_keys.insert(row.ref_state);
    }
    if (phase_rows.empty() && epoch.code.empty()) continue;

    bool reset = !have_prev;
    double dt = 0.0;
    if (have_prev) {
      dt = epoch.stamp - last_stamp;
      if (dt <= 1e-6 || dt > 5.0) reset = true;
    }
    if (reset) {
      amb_keys.clear();
      amb_index.clear();
      amb_wl.clear();
      amb_lock.clear();
      amb_last_epoch.clear();
      held.clear();
      x = Eigen::VectorXd::Zero(6);
      P = Eigen::MatrixXd::Zero(6, 6);
      x.head<3>() = epoch.position_ecef;
      P.block<3, 3>(0, 0) = Eigen::Matrix3d::Identity() * (ar_position_sigma * ar_position_sigma);
      P.block<3, 3>(3, 3) = Eigen::Matrix3d::Identity() * (ar_velocity_sigma * ar_velocity_sigma);
    } else {
      const int oldn = stateDim();
      Eigen::MatrixXd F = Eigen::MatrixXd::Identity(oldn, oldn);
      F.block<3, 3>(0, 3) = Eigen::Matrix3d::Identity() * dt;
      const double sa2 = ar_accel_sigma * ar_accel_sigma;
      Eigen::MatrixXd Q = Eigen::MatrixXd::Zero(oldn, oldn);
      Q.block<3, 3>(0, 0) = Eigen::Matrix3d::Identity() * (sa2 * dt * dt * dt * dt / 4.0);
      Q.block<3, 3>(0, 3) = Eigen::Matrix3d::Identity() * (sa2 * dt * dt * dt / 2.0);
      Q.block<3, 3>(3, 0) = Q.block<3, 3>(0, 3);
      Q.block<3, 3>(3, 3) = Eigen::Matrix3d::Identity() * (sa2 * dt * dt);
      for (std::size_t j = 0; j < amb_keys.size(); ++j) {
        Q(6 + static_cast<int>(j), 6 + static_cast<int>(j)) += 1e-8 * dt;
      }
      x.head<3>() += x.segment<3>(3) * dt;
      P = F * P * F.transpose() + Q;
      P = 0.5 * (P + P.transpose());
    }

    // Drop states of superseded arcs and their held edges.
    {
      std::map<std::string, std::string> current_by_base;
      for (const std::string& key : present_keys) {
        const std::size_t hash = key.find('#');
        const std::string base = hash == std::string::npos ? key : key.substr(0, hash);
        current_by_base[base] = key;
      }
      std::vector<bool> keep(amb_keys.size(), true);
      bool any_drop = false;
      for (std::size_t j = 0; j < amb_keys.size(); ++j) {
        if (present_keys.count(amb_keys[j]) != 0) continue;
        const std::size_t hash = amb_keys[j].find('#');
        const std::string base = hash == std::string::npos ? amb_keys[j] : amb_keys[j].substr(0, hash);
        auto it = current_by_base.find(base);
        if (it != current_by_base.end() && it->second != amb_keys[j]) {
          keep[j] = false;
          any_drop = true;
        }
      }
      if (any_drop) {
        const int oldn = stateDim();
        std::vector<int> old_cols;
        std::vector<std::string> new_keys;
        std::map<std::string, int> new_index;
        for (int k = 0; k < 6; ++k) old_cols.push_back(k);
        for (std::size_t j = 0; j < amb_keys.size(); ++j) {
          if (!keep[j]) continue;
          const int col = 6 + static_cast<int>(old_cols.size()) - 6;
          new_keys.push_back(amb_keys[j]);
          new_index[amb_keys[j]] = col;
          old_cols.push_back(6 + static_cast<int>(j));
        }
        const int newn = static_cast<int>(old_cols.size());
        Eigen::VectorXd nx(newn);
        Eigen::MatrixXd nP(newn, newn);
        for (int a = 0; a < newn; ++a) {
          nx(a) = x(old_cols[static_cast<std::size_t>(a)]);
          for (int b = 0; b < newn; ++b) {
            nP(a, b) = P(old_cols[static_cast<std::size_t>(a)], old_cols[static_cast<std::size_t>(b)]);
          }
        }
        for (auto it = held.begin(); it != held.end();) {
          if (new_index.find(it->second.a_key) == new_index.end() ||
              new_index.find(it->second.b_key) == new_index.end()) {
            it = held.erase(it);
          } else {
            ++it;
          }
        }
        x = nx;
        P = nP;
        amb_keys = new_keys;
        amb_index = new_index;
        (void)oldn;
      }
    }

    // Ensure SD states exist and initialise new arcs relative to a known peer.
    for (PhaseRowRef& row : phase_rows) {
      const bool has_s = amb_index.find(row.sat_state) != amb_index.end();
      const bool has_r = amb_index.find(row.ref_state) != amb_index.end();
      const double cand = std::isfinite(row.ph->ambiguity) ? row.ph->ambiguity : 0.0;
      const int si = ensureState(row.sat_state, row.wl);
      const int ri = ensureState(row.ref_state, row.wl);
      if (!has_s && !has_r) {
        x(si) = cand;
        x(ri) = 0.0;
      } else if (!has_s && has_r) {
        x(si) = x(ri) + cand;
      } else if (has_s && !has_r) {
        x(ri) = x(si) - cand;
      }
      row.si = si;
      row.ri = ri;
    }
    // Update the persistent SD observation locks.
    for (const std::string& key : present_keys) {
      auto lit = amb_lock.find(key);
      if (lit == amb_lock.end()) continue;
      if (amb_last_epoch[key] == ei - 1) {
        lit->second += 1;
      } else {
        lit->second = 1;
      }
      amb_last_epoch[key] = ei;
    }
    // Refresh phase-row state indices after ensureState.
    for (PhaseRowRef& row : phase_rows) {
      row.si = amb_index[row.sat_state];
      row.ri = amb_index[row.ref_state];
    }

    // Elevation helpers and correlated DD update.
    const auto sinElevation = [&](const Eigen::Vector3d& sat_pos, const Eigen::Vector3d& p) {
      const Eigen::Vector3d d = sat_pos - p;
      const double r = d.norm();
      if (!(r > 1.0)) return 0.2;
      const jo::Geodetic geo = jo::ecefToGeodetic(p);
      const jo::Vec3 ned = jo::ecefToNedRotation(geo) * d;
      return std::max(0.1, -ned.z() / r);
    };
    const auto sdVariance = [](double sin_el, double zenith_sigma) {
      return 2.0 * zenith_sigma * zenith_sigma * (1.0 + 1.0 / (sin_el * sin_el));
    };
    const int n = stateDim();
    // Code groups: system|reference|code.  Reference elevation factor is shared within the group.
    std::map<std::string, std::vector<const VioGnssCode*>> code_groups;
    for (const VioGnssCode& code : epoch.code) {
      const std::size_t b1 = code.key.find('|');
      const std::size_t b2 = b1 == std::string::npos ? std::string::npos : code.key.find('|', b1 + 1);
      if (b1 == std::string::npos || b2 == std::string::npos) continue;
      code_groups[code.key.substr(0, 1) + "|" + code.key.substr(b1 + 1)].push_back(&code);
    }
    for (const auto& entry : code_groups) {
      const auto& rows = entry.second;
      const double zenith = ar_code_scale * std::max(0.2, options.code_sigma);
      Eigen::VectorXd y = Eigen::VectorXd::Zero(static_cast<int>(rows.size()));
      Eigen::MatrixXd H = Eigen::MatrixXd::Zero(static_cast<int>(rows.size()), n);
      Eigen::VectorXd var_sat = Eigen::VectorXd::Zero(static_cast<int>(rows.size()));
      double var_ref = 0.0;
      int used = 0;
      for (const VioGnssCode* code : rows) {
        const Geometry g = geometry(x.head<3>(), code->satellite_position, code->reference_position,
                                    code->base_range, code->base_reference_range);
        if (!g.ok) continue;
        const double residual = code->value - g.model;
        if (!std::isfinite(residual) || std::fabs(residual) > 30.0) continue;
        y(used) = residual;
        H.block<1, 3>(used, 0) = g.Jp.transpose();
        var_sat(used) = sdVariance(sinElevation(code->satellite_position, x.head<3>()), zenith);
        var_ref = std::max(var_ref, sdVariance(sinElevation(code->reference_position, x.head<3>()), zenith));
        ++used;
      }
      if (used <= 0) continue;
      y.conservativeResize(used);
      H.conservativeResize(used, n);
      var_sat.conservativeResize(used);
      Eigen::MatrixXd R = Eigen::MatrixXd::Constant(used, used, var_ref);
      for (int i = 0; i < used; ++i) R(i, i) += var_sat(i);
      batchKalmanUpdate(H, y, R);
    }
    // Phase groups: system|code|reference.  Each DD row couples two SD ambiguity states.
    std::map<std::string, std::vector<int>> phase_groups;
    for (int pi = 0; pi < static_cast<int>(phase_rows.size()); ++pi) {
      const VioGnssPhase& ph = *phase_rows[static_cast<std::size_t>(pi)].ph;
      const std::size_t b1 = ph.key.find('|');
      const std::size_t b2 = b1 == std::string::npos ? std::string::npos : ph.key.find('|', b1 + 1);
      const std::size_t hash = ph.key.find('#');
      if (b1 == std::string::npos || b2 == std::string::npos) continue;
      const std::string code = ph.key.substr(b2 + 1, hash == std::string::npos ? std::string::npos : hash - b2 - 1);
      const std::string group = ph.key.substr(0, 1) + "|" + code + "|" + ph.key.substr(b1 + 1, b2 - b1 - 1);
      phase_groups[group].push_back(pi);
    }
    for (const auto& entry : phase_groups) {
      const auto& idxs = entry.second;
      Eigen::VectorXd y = Eigen::VectorXd::Zero(static_cast<int>(idxs.size()));
      Eigen::MatrixXd H = Eigen::MatrixXd::Zero(static_cast<int>(idxs.size()), n);
      Eigen::VectorXd var_sat = Eigen::VectorXd::Zero(static_cast<int>(idxs.size()));
      double var_ref = 0.0;
      int used = 0;
      for (int pi : idxs) {
        const PhaseRowRef& row = phase_rows[static_cast<std::size_t>(pi)];
        const VioGnssPhase& ph = *row.ph;
        const Geometry g = geometry(x.head<3>(), ph.satellite_position, ph.reference_position,
                                    ph.base_range, ph.base_reference_range);
        if (!g.ok) continue;
        double residual = ph.value - g.model - (x(row.si) - x(row.ri));
        const double max_var = std::max(P(row.si, row.si), P(row.ri, row.ri));
        const double gate = max_var > 0.5 * ar_ambiguity_sigma * ar_ambiguity_sigma
                                ? std::max(50.0, ar_phase_gate)
                                : ar_phase_gate;
        if (!std::isfinite(residual) || std::fabs(residual) > gate) continue;
        y(used) = residual;
        H.block<1, 3>(used, 0) = g.Jp.transpose();
        H(used, row.si) += 1.0;
        H(used, row.ri) -= 1.0;
        var_sat(used) = sdVariance(sinElevation(ph.satellite_position, x.head<3>()), ar_phase_sigma);
        var_ref = std::max(var_ref, sdVariance(sinElevation(ph.reference_position, x.head<3>()), ar_phase_sigma));
        ++used;
      }
      if (used <= 0) continue;
      y.conservativeResize(used);
      H.conservativeResize(used, n);
      var_sat.conservativeResize(used);
      Eigen::MatrixXd R = Eigen::MatrixXd::Constant(used, used, var_ref);
      for (int i = 0; i < used; ++i) R(i, i) += var_sat(i);
      batchKalmanUpdate(H, y, R);
    }

    // Apply soft fix-and-hold constraints.
    if (!held.empty()) {
      struct ActiveEdge { int a = -1; int b = -1; double value = 0.0; double wl = 0.0; };
      std::vector<ActiveEdge> active;
      for (auto it = held.begin(); it != held.end();) {
        auto ia = amb_index.find(it->second.a_key);
        auto ib = amb_index.find(it->second.b_key);
        if (ia == amb_index.end() || ib == amb_index.end()) {
          it = held.erase(it);
          continue;
        }
        ActiveEdge ae;
        ae.a = ia->second; ae.b = ib->second; ae.value = it->second.value; ae.wl = it->second.wl;
        // Release the constraint if its residual is far outside its uncertainty.
        const double dd_var = P(ae.a, ae.a) + P(ae.b, ae.b) - 2.0 * P(ae.a, ae.b);
        const double innov = ae.value - (x(ae.a) - x(ae.b));
        if (std::fabs(innov) > 0.8 && dd_var < 0.01) {
          it = held.erase(it);
          continue;
        }
        active.push_back(ae);
        ++it;
      }
      if (!active.empty()) {
        const int k = static_cast<int>(active.size());
        Eigen::MatrixXd Hh = Eigen::MatrixXd::Zero(k, n);
        Eigen::VectorXd yh = Eigen::VectorXd::Zero(k);
        Eigen::MatrixXd Rh = Eigen::MatrixXd::Zero(k, k);
        for (int i = 0; i < k; ++i) {
          const ActiveEdge& e = active[static_cast<std::size_t>(i)];
          yh(i) = e.value - (x(e.a) - x(e.b));
          Hh(i, e.a) = 1.0;
          Hh(i, e.b) = -1.0;
          Rh(i, i) = std::max(1e-5, var_hold_cycles2 * e.wl * e.wl);
        }
        batchKalmanUpdate(Hh, yh, Rh);
      }
    }

    // Ambiguity resolution over current DD pairs not already connected by held constraints.
    std::vector<Candidate> eligible;
    const auto collectEligible = [&]() {
      std::vector<Candidate> out;
      std::set<std::pair<int, int>> seen_pairs;
      for (int pi = 0; pi < static_cast<int>(phase_rows.size()); ++pi) {
        const PhaseRowRef& row = phase_rows[static_cast<std::size_t>(pi)];
        const std::pair<int, int> sp = {row.si, row.ri};
        if (!seen_pairs.insert(sp).second) continue;
        if (heldValue(row.sat_state, row.ref_state, nullptr)) continue;
        const int ls = amb_lock[row.sat_state];
        const int lr = amb_lock[row.ref_state];
        if (std::min(ls, lr) < min_lock) { if (ar_stats) ++stat_skip_lock; continue; }
        const double dd_var = P(row.si, row.si) + P(row.ri, row.ri) - 2.0 * P(row.si, row.ri);
        if (!(dd_var > 0.0) || !std::isfinite(dd_var)) { if (ar_stats) ++stat_skip_std; continue; }
        const double std_cycles = std::sqrt(dd_var) / row.wl;
        if (std_cycles > 5.0) { if (ar_stats) ++stat_skip_std; continue; }
        Candidate c;
        c.pi = pi;
        c.std_cycles = std_cycles;
        out.push_back(c);
      }
      std::sort(out.begin(), out.end(), [](const Candidate& a, const Candidate& b) {
        return a.std_cycles < b.std_cycles;
      });
      return out;
    };

    const auto tryFixSubset = [&](const std::vector<Candidate>& subset) -> bool {
      const int k = static_cast<int>(subset.size());
      if (k < 1) return false;
      if (ar_stats) {
        ++stat_attempts;
        ++stat_fail_k_hist[std::min(k, 15)];
      }
      std::set<std::string> sats;
      for (const Candidate& c : subset) {
        const PhaseRowRef& row = phase_rows[static_cast<std::size_t>(c.pi)];
        // Require at least four non-reference satellites for a partial fix.
        const std::size_t bar = row.sat_state.find('|');
        sats.insert(bar == std::string::npos ? row.sat_state : row.sat_state.substr(0, bar));
      }
      if (sats.size() < 4) { if (ar_stats) ++stat_fail_sats; return false; }
      Eigen::MatrixXd Hfix = Eigen::MatrixXd::Zero(k, n);
      Eigen::VectorXd ac = Eigen::VectorXd::Zero(k);
      Eigen::VectorXd wl = Eigen::VectorXd::Zero(k);
      for (int i = 0; i < k; ++i) {
        const PhaseRowRef& row = phase_rows[static_cast<std::size_t>(subset[static_cast<std::size_t>(i)].pi)];
        Hfix(i, row.si) = 1.0;
        Hfix(i, row.ri) = -1.0;
        wl(i) = row.wl;
        ac(i) = (x(row.si) - x(row.ri)) / row.wl;
      }
      const Eigen::MatrixXd HP = Hfix * P;
      Eigen::MatrixXd Qc = Eigen::MatrixXd::Zero(k, k);
      for (int i = 0; i < k; ++i) {
        for (int j = 0; j < k; ++j) {
          const double qij = (HP.row(i).dot(Hfix.row(j).transpose())) / (wl(i) * wl(j));
          Qc(i, j) = qij;
        }
      }
      Qc = 0.5 * (Qc + Qc.transpose());
      for (int i = 0; i < k; ++i) {
        if (!(Qc(i, i) > 1e-8) || !std::isfinite(Qc(i, i))) return false;
      }
      const LambdaResult lambda = resolveIntegerAmbiguities(ac, Qc);
      if (!lambda.ok) { if (ar_stats) ++stat_fail_lambda; return false; }
      if (lambda.ratio < ar_ratio_threshold) {
        if (ar_stats) ++stat_fail_ratio;

        return false;
      }
      double max_cycle_offset = 0.0;
      for (int i = 0; i < k; ++i) {
        if (!std::isfinite(lambda.best(i))) { if (ar_stats) ++stat_fail_offset; return false; }
        max_cycle_offset = std::max(max_cycle_offset, std::fabs(lambda.best(i) - ac(i)));
      }
      if (max_cycle_offset > 1.0) { if (ar_stats) ++stat_fail_offset; return false; }
      Eigen::VectorXd n_metres = Eigen::VectorXd::Zero(k);
      for (int i = 0; i < k; ++i) n_metres(i) = lambda.best(i) * wl(i);
      const Eigen::VectorXd delta = Hfix * x - n_metres;
      const Eigen::MatrixXd Qaa = Hfix * P * Hfix.transpose();
      const Eigen::MatrixXd Pxa = P * Hfix.transpose();
      Eigen::LDLT<Eigen::MatrixXd> ldlt(Qaa);
      if (ldlt.info() != Eigen::Success) { if (ar_stats) ++stat_fail_ldlt; return false; }
      const Eigen::VectorXd dx = -Pxa * ldlt.solve(delta);
      if (!dx.allFinite()) { if (ar_stats) ++stat_fail_ldlt; return false; }
      const Eigen::VectorXd x_try = x + dx;
      Eigen::MatrixXd P_try = P - Pxa * ldlt.solve(Pxa.transpose());
      if (!P_try.allFinite()) return false;
      P_try = 0.5 * (P_try + P_try.transpose());
      const double position_shift = (x_try.head<3>() - x.head<3>()).norm();
      if (!(position_shift < 0.5)) { if (ar_stats) ++stat_fail_shift; return false; }
      double pos_maha = 0.0;
      const Eigen::Matrix3d Ppp = P.block<3, 3>(0, 0);
      if (Ppp.determinant() > 1e-18) {
        const Eigen::Vector3d dp = x_try.head<3>() - x.head<3>();
        pos_maha = std::sqrt(std::max(0.0, dp.transpose().dot(Ppp.inverse() * dp)));
      }
      if (!(pos_maha < 3.0)) { if (ar_stats) ++stat_fail_maha; return false; }
      // Residual validation over fixed phases, all phases, and code.
      double phase_sq = 0.0;
      int phase_n = 0;
      double all_phase_sq = 0.0;
      int all_phase_n = 0;
      std::map<int, int> fixed_row_map;
      for (int i = 0; i < k; ++i) fixed_row_map[subset[static_cast<std::size_t>(i)].pi] = i;
      for (int pi = 0; pi < static_cast<int>(phase_rows.size()); ++pi) {
        const PhaseRowRef& row = phase_rows[static_cast<std::size_t>(pi)];
        const VioGnssPhase& ph = *row.ph;
        const Geometry g = geometry(x_try.head<3>(), ph.satellite_position, ph.reference_position,
                                    ph.base_range, ph.base_reference_range);
        if (!g.ok) continue;
        double amb_value = 0.0;
        auto fit = fixed_row_map.find(pi);
        if (fit != fixed_row_map.end()) amb_value = n_metres(fit->second);
        else amb_value = x_try(row.si) - x_try(row.ri);
        const double r = ph.value - g.model - amb_value;
        all_phase_sq += r * r;
        ++all_phase_n;
        if (fit != fixed_row_map.end()) {
          phase_sq += r * r;
          ++phase_n;
        }
      }
      const double phase_rms = phase_n > 0 ? std::sqrt(phase_sq / phase_n) : 0.0;
      const double all_phase_rms = all_phase_n > 0 ? std::sqrt(all_phase_sq / all_phase_n) : 0.0;
      if (phase_n > 0 && phase_rms > 0.04) { if (ar_stats) ++stat_fail_phase; return false; }
      if (all_phase_n > 0 && all_phase_rms > 0.06) { if (ar_stats) ++stat_fail_allphase; return false; }
      double code_sq = 0.0;
      int code_n = 0;
      for (const VioGnssCode& code : epoch.code) {
        const Geometry g = geometry(x_try.head<3>(), code.satellite_position, code.reference_position,
                                    code.base_range, code.base_reference_range);
        if (!g.ok) continue;
        const double r = code.value - g.model;
        code_sq += r * r;
        ++code_n;
      }
      const double code_rms = code_n > 0 ? std::sqrt(code_sq / code_n) : 0.0;
      if (code_n > 0 && code_rms > 0.8) { if (ar_stats) ++stat_fail_code; return false; }
      if (ar_stats) ++stat_success;
      x = x_try;
      P = P_try;
      for (int i = 0; i < k; ++i) {
        const PhaseRowRef& row = phase_rows[static_cast<std::size_t>(subset[static_cast<std::size_t>(i)].pi)];
        addHeld(row.sat_state, row.ref_state, n_metres(i), row.wl);
      }
      return true;
    };


    eligible = collectEligible();
    if (ar_stats) {
      if (eligible.empty()) ++stat_epochs_no_eligible; else ++stat_epochs_eligible;
    }
    for (int round = 0; round < 4; ++round) {
      eligible = collectEligible();
      if (eligible.empty()) break;
      bool fixed_round = false;
      if (tryFixSubset(eligible)) fixed_round = true;
      if (!fixed_round) {
        // Try each constellation+frequency group independently, then whole constellations,
        // so a biased frequency does not block others.
        std::map<std::string, std::vector<Candidate>> by_freq;
        std::map<char, std::vector<Candidate>> by_sys;
        for (const Candidate& c : eligible) {
          const PhaseRowRef& row = phase_rows[static_cast<std::size_t>(c.pi)];
          const char sys = row.sat_state.empty() ? '?' : row.sat_state[0];
          by_sys[sys].push_back(c);
          const std::size_t bar = row.sat_state.find('|');
          const std::size_t hash = row.sat_state.find('#');
          std::string code = bar == std::string::npos ? "?" :
              row.sat_state.substr(bar + 1, hash == std::string::npos ? std::string::npos : hash - bar - 1);
          by_freq[std::string(1, sys) + "|" + code].push_back(c);
        }
        std::vector<std::vector<Candidate>> groups;
        for (auto& kv : by_freq) {
          if (kv.second.size() >= 3) groups.push_back(kv.second);
        }
        std::sort(groups.begin(), groups.end(),
                  [](const std::vector<Candidate>& a, const std::vector<Candidate>& b) {
                    return a.size() > b.size();
                  });
        for (const auto& g : groups) {
          if (tryFixSubset(g)) { fixed_round = true; break; }
        }
        if (!fixed_round) {
          groups.clear();
          for (auto& kv : by_sys) {
            if (kv.second.size() >= 3) groups.push_back(kv.second);
          }
          std::sort(groups.begin(), groups.end(),
                    [](const std::vector<Candidate>& a, const std::vector<Candidate>& b) {
                      return a.size() > b.size();
                    });
          for (const auto& g : groups) {
            if (tryFixSubset(g)) { fixed_round = true; break; }
          }
        }
      }
      if (!fixed_round) {
        // Prefix fallback sorted by ambiguity std, dropping the largest-std pair first.
        const int max_count = static_cast<int>(eligible.size());
        for (int count = max_count - 1; count >= 4; --count) {
          std::vector<Candidate> subset(eligible.begin(), eligible.begin() + count);
          if (tryFixSubset(subset)) { fixed_round = true; break; }
        }
      }
      if (!fixed_round) break;
    }

    // Publish per-row ambiguities, sigmas, and fixed flags.
    std::size_t fixed_rows = 0;
    for (const PhaseRowRef& row : phase_rows) {
      VioGnssPhase& ph = *const_cast<VioGnssPhase*>(row.ph);
      double held_val = 0.0;
      const bool fixed = heldValue(row.sat_state, row.ref_state, &held_val);
      if (fixed) {
        ph.ambiguity = held_val;
        ph.ambiguity_fixed = true;
        ph.ambiguity_sigma = 0.001;
        ++fixed_rows;
      } else {
        ph.ambiguity = x(row.si) - x(row.ri);
        ph.ambiguity_fixed = false;
        const double var = P(row.si, row.si) + P(row.ri, row.ri) - 2.0 * P(row.si, row.ri);
        ph.ambiguity_sigma = std::sqrt(std::max(1e-10, var));
      }
    }
    epoch.position_ecef = x.head<3>();
    std::set<std::string> fixed_sats;
    for (const PhaseRowRef& row : phase_rows) {
      double v = 0.0;
      if (!heldValue(row.sat_state, row.ref_state, &v)) continue;
      for (const std::string* key : {&row.sat_state, &row.ref_state}) {
        const std::size_t bar = key->find('|');
        fixed_sats.insert(bar == std::string::npos ? *key : key->substr(0, bar));
      }
    }
    const bool fixed_epoch = fixed_sats.size() >= 4;
    if (fixed_epoch) ++fixed_epochs; else ++float_epochs;
    if (fixed_epoch && !logged_first_fix) {
      logged_first_fix = true;
      jo::logInfoF("gio: gnss dd: sequential AR first fixed epoch %.3f (%zu sat(s), %zu held arc(s))",
                   epoch.stamp, fixed_sats.size(), held.size());
    }
    if (debug) {
      std::fprintf(stderr, "[RTKEPOCH] %.3f fixed_epoch %d fixed_sats %zu held_arcs %zu eligible %zu\n",
                   epoch.stamp, fixed_epoch ? 1 : 0, fixed_sats.size(), held.size(), eligible.size());
      std::fprintf(stderr, "[SEQPOS] %.3f %.4f %.4f %.4f %d\n", epoch.stamp,
                   epoch.position_ecef.x(), epoch.position_ecef.y(), epoch.position_ecef.z(),
                   fixed_epoch ? 1 : 0);
    }

    // Prune stale SD states and held constraints referencing them.
    {
      std::vector<int> keep_idx;
      for (int k = 0; k < 3; ++k) keep_idx.push_back(k);
      for (int k = 3; k < 6; ++k) keep_idx.push_back(k);
      for (std::size_t j = 0; j < amb_keys.size(); ++j) {
        const std::string& key = amb_keys[j];
        auto last_it = amb_last_epoch.find(key);
        const int last = last_it == amb_last_epoch.end() ? -1000000 : last_it->second;
        if (present_keys.count(key) != 0 || ei - last <= 30) {
          keep_idx.push_back(6 + static_cast<int>(j));
        }
      }
      if (static_cast<int>(keep_idx.size()) < stateDim()) {
        const int newn = static_cast<int>(keep_idx.size());
        Eigen::VectorXd nx(newn);
        Eigen::MatrixXd nP(newn, newn);
        for (int a = 0; a < newn; ++a) {
          nx(a) = x(keep_idx[static_cast<std::size_t>(a)]);
          for (int b = 0; b < newn; ++b) {
            nP(a, b) = P(keep_idx[static_cast<std::size_t>(a)], keep_idx[static_cast<std::size_t>(b)]);
          }
        }
        std::vector<std::string> new_keys;
        std::map<std::string, int> new_index;
        for (std::size_t j = 0; j < amb_keys.size(); ++j) {
          auto last_it = amb_last_epoch.find(amb_keys[j]);
          const int last = last_it == amb_last_epoch.end() ? -1000000 : last_it->second;
          if (present_keys.count(amb_keys[j]) != 0 || ei - last <= 30) {
            const int newcol = 6 + static_cast<int>(new_keys.size());
            new_keys.push_back(amb_keys[j]);
            new_index[amb_keys[j]] = newcol;
          }
        }
        for (auto it = held.begin(); it != held.end();) {
          if (new_index.find(it->second.a_key) == new_index.end() ||
              new_index.find(it->second.b_key) == new_index.end()) {
            it = held.erase(it);
          } else {
            ++it;
          }
        }
        x = nx;
        P = nP;
        amb_keys = new_keys;
        amb_index = new_index;
      }
    }

    last_stamp = epoch.stamp;
    have_prev = true;
  }

  if (ar_stats) {
    std::string hist;
    for (int i = 1; i <= 15; ++i) {
      if (stat_fail_k_hist[i]) hist += " k" + std::to_string(i) + "=" + std::to_string(stat_fail_k_hist[i]);
    }
    jo::logInfoF("gio: gnss dd: AR stats epochs eligible %zu no-eligible %zu skip_lock %zu skip_std %zu; "
                 "attempts %zu success %zu fails sats %zu lambda %zu ratio %zu offset %zu ldlt %zu "
                 "shift %zu maha %zu phase %zu allphase %zu code %zu;%s",
                 stat_epochs_eligible, stat_epochs_no_eligible, stat_skip_lock, stat_skip_std,
                 stat_attempts, stat_success, stat_fail_sats, stat_fail_lambda, stat_fail_ratio,
                 stat_fail_offset, stat_fail_ldlt, stat_fail_shift, stat_fail_maha,
                 stat_fail_phase, stat_fail_allphase, stat_fail_code, hist.c_str());
  }
  jo::logInfoF("gio: gnss dd: sequential AR fixed %zu/%d epoch(s) (%.1f%%), %zu float epoch(s), "
               "%zu held arc(s)",
               fixed_epochs, n_epochs,
               n_epochs > 0 ? 100.0 * static_cast<double>(fixed_epochs) / n_epochs : 0.0,
               float_epochs, held.size());
}

static void readIonoCoefficients(const std::string& nav_path, double alpha[4],
                                 double beta[4]) {
  for (int i = 0; i < 4; ++i) {
    alpha[i] = 0.0;
    beta[i] = 0.0;
  }
  std::ifstream in(nav_path);
  if (!in) return;
  std::string line;
  while (std::getline(in, line)) {
    if (line.find("END OF HEADER") != std::string::npos) break;
    if (line.find("IONOSPHERIC CORR") == std::string::npos) continue;
    std::istringstream fields(line.substr(0, 60));
    std::string type;
    fields >> type;
    double* target = nullptr;
    if (type == "GPSA") target = alpha;
    else if (type == "GPSB") target = beta;
    if (target == nullptr) continue;
    for (int i = 0; i < 4; ++i) fields >> target[i];
  }
}

static bool parseAntennaDeltaHen(const std::string& text, double* h, double* e, double* n) {
  std::istringstream fields(text);
  return static_cast<bool>(fields >> *h >> *e >> *n);
}

static Eigen::Vector3d effectiveBasePosition(const Eigen::Vector3d& base_ecef,
                                             const jo::RinexHeader& base_header,
                                             bool apply_delta, double sign = 1.0) {
  if (!apply_delta || base_header.antenna_delta_hen.empty()) return base_ecef;
  double h = 0.0, e = 0.0, n = 0.0;
  if (!parseAntennaDeltaHen(base_header.antenna_delta_hen, &h, &e, &n)) return base_ecef;
  if (std::fabs(h) + std::fabs(e) + std::fabs(n) < 1e-9) return base_ecef;
  const jo::Geodetic geodetic = jo::ecefToGeodetic(base_ecef.cast<double>());
  const jo::Mat3 R_enu = jo::enuToEcefRotation(geodetic);
  const jo::Vec3 enu(sign * e, sign * n, sign * h);
  return base_ecef + R_enu * enu;
}

bool prepareGnssDd(const GnssPrepOptions& options, std::vector<GnssDdEpoch>* out,
                   std::string* error) {
  out->clear();
  jo::RinexHeader rover_header;
  jo::RinexStats rover_stats;
  std::vector<jo::GnssEpoch> rover;
  if (!jo::RinexReader::read(options.rover_obs, 0, &rover_header, &rover, &rover_stats,
                             error)) {
    return false;
  }
  jo::RinexHeader base_header;
  jo::RinexStats base_stats;
  std::vector<jo::GnssEpoch> base;
  if (!jo::RinexReader::read(options.base_obs, 0, &base_header, &base, &base_stats, error)) {
    return false;
  }
  std::vector<jo::BroadcastEphemeris> ephemerides;
  jo::RinexNavStats nav_stats;
  if (!jo::RinexNavReader::read(options.nav, 0, &ephemerides, &nav_stats, error)) {
    return false;
  }
  jo::logInfoF("gio: gnss dd: RINEX phase shifts base %zu rover %zu", base_header.phase_shift.size(), rover_header.phase_shift.size());
  if (std::getenv("GIO_GNSS_DEBUG") != nullptr) {
    for (const auto& e : base_header.phase_shift) {
      if (!e.first.empty() && e.first[0] == 'E') std::fprintf(stderr, "[PSHIFT] base %s %.3f ", e.first.c_str(), e.second);
    }
    for (const auto& e : rover_header.phase_shift) {
      if (!e.first.empty() && e.first[0] == 'E') std::fprintf(stderr, "[PSHIFT] rover %s %.3f ", e.first.c_str(), e.second);
    }
  }
  if (base.empty()) {
    if (error != nullptr) *error = "base has no epochs";
    return false;
  }
  if (rover.empty()) {
    if (error != nullptr) *error = "rover has no epochs";
    return false;
  }

  std::vector<jo::GnssEpoch> window;
  const double start = options.start > 0.0 ? options.start : rover.front().time;
  const double end = options.end > 0.0 ? options.end : rover.back().time;
  for (const jo::GnssEpoch& epoch : rover) {
    if (epoch.time >= start - 1e-6 && epoch.time <= end + 1e-6) {
      window.push_back(epoch);
    }
  }
  if (window.empty()) {
    if (error != nullptr) *error = "no rover epoch in the requested window";
    return false;
  }

  bool apply_base_delta = options.apply_base_antenna_delta;
  double base_delta_sign = 1.0;
  if (const char* ant_env = std::getenv("GIO_BASE_ANT_SIGN")) {
    const double v = std::atof(ant_env);
    if (v != 0.0) {
      apply_base_delta = true;
      base_delta_sign = v;
    }
  }
  if (std::getenv("GIO_DISABLE_BASE_ANT") != nullptr) apply_base_delta = false;
  const Eigen::Vector3d base_ecef =
      effectiveBasePosition(options.base_ecef, base_header, apply_base_delta, base_delta_sign);
  if ((base_ecef - options.base_ecef).norm() > 1e-6) {
    jo::logInfoF("gio: gnss dd: base antenna delta applied, effective base %.4f %.4f %.4f",
                 base_ecef.x(), base_ecef.y(), base_ecef.z());
  }

  std::vector<BaseCorrections> corrections;
  corrections.reserve(base.size());
  for (const jo::GnssEpoch& epoch : base) {
    corrections.push_back(correctionsFor(epoch, base_ecef.cast<double>(), ephemerides));
  }

  jo::DoubleDifferenceOptions dd_options;
  dd_options.systems = options.systems;
  if (const char* env_sys = std::getenv("GIO_GNSS_SYSTEMS")) {
    if (env_sys[0] != 0) dd_options.systems = env_sys;
  }
  dd_options.min_elevation_deg = options.min_elevation_deg;
  dd_options.min_reference_elevation_deg = options.min_elevation_deg;
  if (const char* env_el = std::getenv("GIO_MIN_EL")) {
    const double v = std::atof(env_el);
    if (v > 0.0) {
      dd_options.min_elevation_deg = v;
      dd_options.min_reference_elevation_deg = v;
    }
  }
  dd_options.apply_ionosphere =
      options.apply_ionosphere && std::getenv("GIO_DISABLE_IONO") == nullptr;
  dd_options.apply_troposphere =
      options.apply_troposphere && std::getenv("GIO_DISABLE_TROPO") == nullptr;
  readIonoCoefficients(options.nav, dd_options.iono_alpha, dd_options.iono_beta);
  jo::logInfoF("gio: gnss dd: systems %s, elevation mask %.1f deg, iono %s, tropo %s",
               options.systems.c_str(), options.min_elevation_deg,
               options.apply_ionosphere ? "klobuchar" : "off",
               options.apply_troposphere ? "saastamoinen" : "off");

  std::map<std::string, double> ambiguity_by_key;
  std::map<std::string, int> phase_arc_by_key;
  std::map<std::string, int> sd_arc_by_key;
  std::map<std::string, double> last_phase_value;
  std::map<std::string, double> last_phase_stamp;
  std::map<std::string, std::uint8_t> last_dd_lli;
  std::map<std::string, double> last_gf_value;
  std::map<std::string, double> last_gf_stamp;
  std::map<std::string, double> last_obs_phase_stamp;
  std::map<std::string, std::uint8_t> last_obs_phase_lli;
  std::size_t code_count = 0;
  std::size_t phase_count = 0;
  std::size_t phase_resets = 0;
  std::size_t code_rejected = 0;
  // Residual accumulators for code and phase at the prepared DD antenna.
  double code_sq = 0.0, code_max = 0.0, phase_sq = 0.0, phase_max = 0.0;
  std::size_t truth_code = 0, truth_phase = 0;
  jo::Vec3 antenna_guess = base_ecef.cast<double>();
  jo::Vec3 last_dd_position = antenna_guess;
  jo::Vec3 last_dd_velocity = jo::Vec3::Zero();
  double last_dd_stamp = -1.0e9;
  bool have_dd = false;
  std::size_t code_dd_solutions = 0;
  std::size_t spp_seeds = 0;
  std::size_t spp_fallbacks = 0;
  std::size_t phase_doppler_rows = 0;
  for (const jo::GnssEpoch& rover_epoch : window) {
    // Per-satellite/signal carrier arc tracking, independent of the reference satellite.
    for (const jo::GnssObs& obs : rover_epoch.observations) {
      if (!obs.has_carrier_phase || obs.satellite.size() != 3) continue;
      const std::string key = obs.satellite + "|" + obs.observation_code;
      sd_arc_by_key.emplace(key, 0);
      bool obs_slip = false;
      auto prev_t = last_obs_phase_stamp.find(key);
      if (prev_t != last_obs_phase_stamp.end()) {
        const double dt_obs = rover_epoch.time - prev_t->second;
        if (dt_obs > 1.5) obs_slip = true;
        auto prev_lli = last_obs_phase_lli.find(key);
        const bool lli_rising =
            (obs.lli & 1u) != 0 &&
            (prev_lli == last_obs_phase_lli.end() || (prev_lli->second & 1u) == 0);
        if (lli_rising) obs_slip = true;
        if (obs_slip) ++sd_arc_by_key[key];
      }
      last_obs_phase_stamp[key] = rover_epoch.time;
      last_obs_phase_lli[key] = obs.lli;
    }
    const jo::GnssEpoch base_epoch = baseAt(base, corrections, ephemerides,
                                            base_ecef.cast<double>(),
                                            rover_epoch.time, rover_epoch);
    // Propagate the primary code-DD position with its velocity; SPP is only a
    // bootstrap/fallback.
    if (have_dd) {
      const double dt = rover_epoch.time - last_dd_stamp;
      antenna_guess = dt > 0.0 && dt < 30.0
                          ? last_dd_position + last_dd_velocity * dt
                          : last_dd_position;
    }
    std::vector<jo::DoubleDifference> differences = jo::formDoubleDifferences(
        rover_epoch.time, rover_epoch.observations, base_epoch.observations, antenna_guess,
        base_ecef.cast<double>(), ephemerides, dd_options);
    jo::Vec3 dd_position;
    bool code_dd_ok = solveDdCodePosition(differences, antenna_guess, options.code_sigma,
                                          &dd_position) &&
                      (dd_position - antenna_guess).norm() < 500.0;
    if (code_dd_ok) {
      antenna_guess = dd_position;
      differences = jo::formDoubleDifferences(
          rover_epoch.time, rover_epoch.observations, base_epoch.observations, antenna_guess,
          base_ecef.cast<double>(), ephemerides, dd_options);
      ++code_dd_solutions;
    } else {
      // Use SPP to obtain a new seed, then retry the DD solver.
      jo::Vec3 spp_position;
          if (solveSppPosition(rover_epoch, ephemerides,
                           antenna_guess.allFinite() ? antenna_guess
                                                     : base_ecef.cast<double>(),
                           &spp_position)) {
        antenna_guess = spp_position;
        ++spp_seeds;
        if (out->empty()) {
          jo::logInfoF("gio: gnss dd: first SPP %.3f %.3f %.3f", spp_position.x(),
                       spp_position.y(), spp_position.z());
        }
        differences = jo::formDoubleDifferences(
            rover_epoch.time, rover_epoch.observations, base_epoch.observations, antenna_guess,
            base_ecef.cast<double>(), ephemerides, dd_options);
        code_dd_ok = solveDdCodePosition(differences, antenna_guess, options.code_sigma,
                                         &dd_position) &&
                     (dd_position - antenna_guess).norm() < 500.0;
        if (code_dd_ok) {
          antenna_guess = dd_position;
          differences = jo::formDoubleDifferences(
              rover_epoch.time, rover_epoch.observations, base_epoch.observations, antenna_guess,
              base_ecef.cast<double>(), ephemerides, dd_options);
          ++code_dd_solutions;
        } else {
          ++spp_fallbacks;
        }
      }
    }
    if (code_dd_ok) {
      if (out->empty()) {
        int code_count = 0;
        for (const jo::DoubleDifference& dd : differences) if (!dd.is_phase) ++code_count;
        jo::logInfoF("gio: gnss dd: first code-DD %.3f %.3f %.3f from %d row(s)",
                     dd_position.x(), dd_position.y(), dd_position.z(), code_count);
      }
      const double dt = rover_epoch.time - last_dd_stamp;
      if (have_dd && dt > 1.0e-3 && dt < 30.0) {
        const jo::Vec3 velocity = (dd_position - last_dd_position) / dt;
        last_dd_velocity = velocity.norm() < 50.0 ? velocity : jo::Vec3::Zero();
      } else {
        last_dd_velocity = jo::Vec3::Zero();
      }
      last_dd_position = dd_position;
      last_dd_stamp = rover_epoch.time;
      have_dd = true;
    } else {
      // Mark the DD state stale so the next epoch re-solves.
      have_dd = false;
    }
    const jo::Vec3 antenna = antenna_guess;
    GnssDdEpoch prepared;
    prepared.stamp = rover_epoch.time;
    prepared.position_ecef = antenna;
    double epoch_code_sq = 0.0, epoch_code_max = 0.0;
    double epoch_phase_sq = 0.0, epoch_phase_max = 0.0;
    std::size_t epoch_code_n = 0, epoch_phase_n = 0;
    std::map<std::string, double> code_by_signal;
    for (const jo::DoubleDifference& dd : differences) {
      if (!dd.is_phase) {
        code_by_signal[dd.satellite + "|" + dd.reference + "|" + dd.observation_code] =
            dd.value;
      }
    }
    // Geometry-free DD phase slip detector: compare value(f1) - value(f2) across epochs
    // for satellite/reference pairs with two or more frequencies.
    std::set<std::string> gf_slip_pairs;
    std::set<std::string> gf_slip_keys;
    double gf_slip_threshold = options.geometry_free_slip_threshold;
    if (const char* env = std::getenv("GIO_GF_SLIP")) {
      const double v = std::atof(env);
      if (v >= 0.0) gf_slip_threshold = v;
    }
    if (gf_slip_threshold > 0.0) {
      std::map<std::string, std::vector<const jo::DoubleDifference*>> by_pair;
      for (const jo::DoubleDifference& dd : differences) {
        if (!dd.is_phase) continue;
        by_pair[dd.satellite + "|" + dd.reference].push_back(&dd);
      }
      for (const auto& entry : by_pair) {
        const auto& rows = entry.second;
        if (rows.size() < 2) continue;
        const jo::DoubleDifference* low = rows[0];
        const jo::DoubleDifference* high = rows[0];
        for (const jo::DoubleDifference* row : rows) {
          if (row->wavelength < low->wavelength) low = row;
          if (row->wavelength > high->wavelength) high = row;
        }
        if (low == high || low->wavelength <= 0.0 || high->wavelength <= 0.0) continue;
        // Key geometry-free values by the exact signal pair.
        const std::string gf_pair_key = entry.first + "|" +
            low->observation_code + "|" + high->observation_code;
        const double gf = low->value - high->value;
        auto prev = last_gf_value.find(gf_pair_key);
        auto prev_stamp = last_gf_stamp.find(gf_pair_key);
        if (prev != last_gf_value.end() && prev_stamp != last_gf_stamp.end()) {
          const double dt = rover_epoch.time - prev_stamp->second;
          if (dt > 1.0e-6 && dt < 2.0 &&
              std::fabs(gf - prev->second) > gf_slip_threshold) {
            gf_slip_pairs.insert(entry.first);
            gf_slip_keys.insert(entry.first + "|" + low->observation_code);
            gf_slip_keys.insert(entry.first + "|" + high->observation_code);
          }
        }
        last_gf_value[gf_pair_key] = gf;
        last_gf_stamp[gf_pair_key] = rover_epoch.time;
      }
    }
    for (const jo::DoubleDifference& dd : differences) {
      if (dd.is_phase) {
        const std::string key =
            dd.satellite + "|" + dd.reference + "|" + dd.observation_code;
        const std::size_t sep1 = key.find('|');
        const std::size_t sep2 = sep1 == std::string::npos ? std::string::npos
                                                           : key.find('|', sep1 + 1);
        std::string sat_key, ref_key;
        if (sep1 != std::string::npos && sep2 != std::string::npos) {
          const std::string sat = key.substr(0, sep1);
          const std::string ref = key.substr(sep1 + 1, sep2 - sep1 - 1);
          const std::string code = key.substr(sep2 + 1);
          sat_key = sat + "|" + code;
          ref_key = ref + "|" + code;
        }
        if (!sat_key.empty()) {
          sd_arc_by_key.emplace(sat_key, 0);
          sd_arc_by_key.emplace(ref_key, 0);
        }
        auto code_it = code_by_signal.find(key);
        const double candidate =
            code_it != code_by_signal.end() ? dd.value - code_it->second
                                            : dd.value - dd.model(antenna);
        if (dd.has_doppler) ++phase_doppler_rows;
        auto it = ambiguity_by_key.find(key);
        bool slip = false;
        const auto last_value_it = last_phase_value.find(key);
        const auto last_stamp_it = last_phase_stamp.find(key);
        // Detect only the rising edge of the loss-of-lock flag.
        const auto prev_lli_it = last_dd_lli.find(key);
        const bool lli_rising =
            (dd.lli & 1u) != 0 &&
            (prev_lli_it == last_dd_lli.end() || (prev_lli_it->second & 1u) == 0);
        if (it != ambiguity_by_key.end() && lli_rising) {
          slip = true;
        }
        if (it != ambiguity_by_key.end() &&
            gf_slip_keys.count(dd.satellite + "|" + dd.reference + "|" + dd.observation_code) != 0) {
          slip = true;
        }
        if (it != ambiguity_by_key.end() && last_stamp_it != last_phase_stamp.end() &&
            rover_epoch.time - last_stamp_it->second > 1.5) {
          // A tracking gap of more than one epoch starts a new carrier arc.
          slip = true;
        }
        if (it != ambiguity_by_key.end() && !slip) {
          // Doppler slip test: compare the phase increment with -Doppler * dt.
          if (!slip && dd.has_doppler && last_value_it != last_phase_value.end() &&
              last_stamp_it != last_phase_stamp.end()) {
            const double dt = rover_epoch.time - last_stamp_it->second;
            if (dt > 1.0e-6 && dt < 2.0) {
              const double expected_change =
                  -dd.doppler * dt * std::max(1e-9, dd.wavelength);
              const double actual_change = dd.value - last_value_it->second;
              if (std::fabs(actual_change - expected_change) > options.phase_slip_threshold) {
                slip = true;
              }
            }
          }
        }
        const bool debug_arc = std::getenv("GIO_GNSS_DEBUG") != nullptr;
        if (it == ambiguity_by_key.end()) {
          it = ambiguity_by_key.emplace(key, candidate).first;
          phase_arc_by_key.emplace(key, 0);
          if (debug_arc) {
            std::fprintf(stderr, "[DDARC] %.3f new %s cand %.3f\n", rover_epoch.time, key.c_str(),
                         candidate);
          }
        } else if (slip) {
          // Loss of lock or slip: replace the ambiguity and start a new arc.
          it->second = candidate;
          ++phase_arc_by_key[key];
          // Advance only the non-reference satellite's SD arc.
          if (!sat_key.empty()) {
            ++sd_arc_by_key[sat_key];
          }
          ++phase_resets;
          if (debug_arc) {
            std::fprintf(stderr, "[DDARC] %.3f slip %s arc %d cand %.3f\n", rover_epoch.time,
                         key.c_str(), phase_arc_by_key[key], candidate);
          }
        }
        const double truth_residual = dd.value - dd.model(antenna) - it->second;
        phase_sq += truth_residual * truth_residual;
        phase_max = std::max(phase_max, std::fabs(truth_residual));
        ++truth_phase;
        epoch_phase_sq += truth_residual * truth_residual;
        epoch_phase_max = std::max(epoch_phase_max, std::fabs(truth_residual));
        ++epoch_phase_n;
        VioGnssPhase phase;
        phase.satellite_position = dd.satellite_position;
        phase.reference_position = dd.reference_position;
        phase.base_range = dd.base_range;
        phase.base_reference_range = dd.base_reference_range;
        phase.value = dd.value;
        phase.wavelength = dd.wavelength;
        phase.doppler = dd.doppler;
        phase.has_doppler = dd.has_doppler;
        phase.lli = dd.lli;
        phase.ambiguity = it->second;
        phase.key = key + "#" + std::to_string(phase_arc_by_key[key]);
        phase.sat_key = sat_key;
        phase.ref_key = ref_key;
        if (!sat_key.empty()) {
          phase.sat_arc = std::to_string(sd_arc_by_key[sat_key]);
          phase.ref_arc = std::to_string(sd_arc_by_key[ref_key]);
        }
        phase.sigma = ddSigma(dd.elevation_rad, dd.reference_elevation_rad,
                              options.phase_sigma);
        last_phase_value[key] = dd.value;
        last_phase_stamp[key] = rover_epoch.time;
        last_dd_lli[key] = dd.lli;
        if (std::getenv("GIO_DUMP_PHASE") != nullptr && rover_epoch.time == 180589.0 &&
            phase.key.find("E04|") == 0) {
          std::fprintf(stderr, "[PHASEVAL] %s %.6f ", phase.key.c_str(), phase.value);
        }
        prepared.phase.push_back(phase);
        ++phase_count;
      } else {
        const double truth_residual = dd.value - dd.model(antenna);
        if (options.code_outlier_threshold > 0.0 &&
            std::fabs(truth_residual) > options.code_outlier_threshold) {
          ++code_rejected;
          continue;
        }
        code_sq += truth_residual * truth_residual;
        code_max = std::max(code_max, std::fabs(truth_residual));
        ++truth_code;
        epoch_code_sq += truth_residual * truth_residual;
        epoch_code_max = std::max(epoch_code_max, std::fabs(truth_residual));
        ++epoch_code_n;
        VioGnssCode code;
        code.satellite_position = dd.satellite_position;
        code.reference_position = dd.reference_position;
        code.base_range = dd.base_range;
        code.base_reference_range = dd.base_reference_range;
        code.value = dd.value;
        code.sigma = ddSigma(dd.elevation_rad, dd.reference_elevation_rad,
                             options.code_sigma);
        code.key = dd.satellite + "|" + dd.reference + "|" + dd.observation_code;
        prepared.code.push_back(code);
        ++code_count;
      }
    }
    if (epoch_code_n + epoch_phase_n > 0) {
      const double code_rms = epoch_code_n ? std::sqrt(epoch_code_sq / epoch_code_n) : 0.0;
      const double phase_rms = epoch_phase_n ? std::sqrt(epoch_phase_sq / epoch_phase_n) : 0.0;
      if (code_rms > 1.5 || phase_rms > 0.05) {
        jo::logInfoF("gio: gnss dd: epoch %.3f: code rms %.2f m (max %.2f, %zu), "
                     "phase rms %.4f m (max %.4f, %zu) at DD position",
                     rover_epoch.time, code_rms, epoch_code_max, epoch_code_n, phase_rms,
                     epoch_phase_max, epoch_phase_n);
      }
    }
    if (std::getenv("GIO_DUMP_DD") != nullptr) {
      static std::ofstream dump("build_dev/dd_dump.txt");
      if (dump.good()) {
        dump << std::setprecision(12);
        for (const VioGnssPhase& ph : prepared.phase) {
          dump << "P " << prepared.stamp << " " << ph.key << " " << ph.value << " "
               << ph.wavelength << " " << ph.ambiguity << " " << ph.sigma << " "
               << ph.satellite_position.x() << " " << ph.satellite_position.y() << " "
               << ph.satellite_position.z() << " " << ph.reference_position.x() << " "
               << ph.reference_position.y() << " " << ph.reference_position.z() << " "
               << ph.base_range << " " << ph.base_reference_range << " " << (ph.ambiguity_fixed ? 1 : 0) << std::endl;
        }
        for (const VioGnssCode& co : prepared.code) {
          dump << "C " << prepared.stamp << " " << co.key << " " << co.value << " "
               << co.sigma << " " << co.satellite_position.x() << " "
               << co.satellite_position.y() << " " << co.satellite_position.z() << " "
               << co.reference_position.x() << " " << co.reference_position.y() << " "
               << co.reference_position.z() << " " << co.base_range << " "
               << co.base_reference_range << std::endl;
        }
      }
    }
    if (!prepared.code.empty() || !prepared.phase.empty()) {
      prepared.code_count = static_cast<int>(prepared.code.size());
      prepared.phase_count = static_cast<int>(prepared.phase.size());
      if (!out->empty()) {
        prepared.gap_before = std::max(0.0, prepared.stamp - out->back().stamp);
      }
      out->push_back(std::move(prepared));
    }
  }
  jo::logInfoF("gio: gnss dd: %zu epoch(s), %zu pseudorange, %zu carrier, %zu ambiguity key(s), "
               "%zu phase arc reset(s), %zu code outlier(s) rejected",
               out->size(), code_count, phase_count, ambiguity_by_key.size(), phase_resets,
               code_rejected);
  jo::logInfoF("gio: gnss dd: %zu code-DD solution(s), %zu SPP seed(s), %zu SPP fallback(s), "
               "%zu phase row(s) with Doppler", code_dd_solutions, spp_seeds, spp_fallbacks,
               phase_doppler_rows);
  jo::logInfoF("gio: gnss dd: at DD position, code rms %.2f m (max %.2f), phase rms %.4f m (max %.4f)",
               truth_code ? std::sqrt(code_sq / truth_code) : 0.0, code_max,
               truth_phase ? std::sqrt(phase_sq / truth_phase) : 0.0, phase_max);
  if (out->empty()) {
    if (error != nullptr) *error = "no double difference formed";
    return false;
  }
  initializePhaseCodeAmbiguities(out);
  GnssPrepOptions batch_options = options;
  batch_options.base_ecef = base_ecef;
  if (std::getenv("GIO_BATCH_ONLY") != nullptr) {
    resolveCarrierAmbiguities(out, batch_options);
  } else {
  resolveCarrierAmbiguitiesSequential(out, options);
  if (std::getenv("GIO_HYBRID_BATCH") != nullptr) {
    std::vector<GnssDdEpoch> batch_epochs = *out;
    resolveCarrierAmbiguities(&batch_epochs, batch_options);
    for (std::size_t ei = 0; ei < out->size() && ei < batch_epochs.size(); ++ei) {
      GnssDdEpoch& eo = (*out)[ei];
      const GnssDdEpoch& eb = batch_epochs[ei];
      bool seq_fixed = false;
      for (const VioGnssPhase& ph : eo.phase) {
        if (ph.ambiguity_fixed) { seq_fixed = true; break; }
      }
      if (!seq_fixed) eo.position_ecef = eb.position_ecef;
      std::map<std::string, const VioGnssPhase*> batch_phase;
      for (const VioGnssPhase& ph : eb.phase) batch_phase[ph.key] = &ph;
      for (VioGnssPhase& ph : eo.phase) {
        auto bit = batch_phase.find(ph.key);
        if (bit == batch_phase.end() || bit->second == nullptr) continue;
        if (!ph.ambiguity_fixed) {
          ph.ambiguity = bit->second->ambiguity;
          ph.ambiguity_fixed = bit->second->ambiguity_fixed;
          ph.ambiguity_sigma = 0.1 * std::max(1e-3, ph.wavelength);
        }
      }
    }
  }
  }
  if (!out->empty()) {
    const Eigen::Vector3d& first = out->front().position_ecef;
    jo::logInfoF("gio: gnss dd: first truth-free position %.3f %.3f %.3f",
                 first.x(), first.y(), first.z());
  }
  return true;
}

}  // namespace gio
