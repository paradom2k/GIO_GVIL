// Core value types shared across JO_GVINS.
// Frames: b body RFU, n navigation ENU, e ECEF, c camera OpenCV.
#pragma once

#include <Eigen/Core>
#include <Eigen/Geometry>

#include <cstdint>
#include <string>
#include <vector>

namespace jo {

using Vec3 = Eigen::Vector3d;
using Vec2 = Eigen::Vector2d;
using Mat3 = Eigen::Matrix3d;
using Quat = Eigen::Quaterniond;

/// Geodetic coordinate, WGS84.  Angles in radians, height in metres.
struct Geodetic {
  double lat = 0.0;
  double lon = 0.0;
  double height = 0.0;
};

/// Inertial measurement sample in the body frame.
/// Gyro and accel are increments when `is_increment` is set, else rates.
struct ImuSample {
  double time = 0.0;  ///< GPS seconds of week
  Vec3 gyro = Vec3::Zero();
  Vec3 accel = Vec3::Zero();
  bool is_increment = false;
  std::uint8_t flags = 0;
};

/// Which GNSS observation types a record carries.
enum class ObsType : std::uint8_t {
  kPseudorange = 1u << 0,
  kCarrierPhase = 1u << 1,
  kDoppler = 1u << 2,
  kSignalStrength = 1u << 3,
};

/// One satellite's observations for one epoch, one signal band.
struct GnssObs {
  std::string satellite;  ///< e.g. "G05", "C21", "E11"
  std::string band;       ///< e.g. "L1", "L2", "L5"
  /// RINEX observation code suffix, e.g. "1C" or "2I".
  std::string observation_code;
  double pseudorange = 0.0;
  double carrier_phase = 0.0;
  double doppler = 0.0;
  double signal_strength = 0.0;
  std::uint8_t lli = 0;  ///< loss-of-lock indicator from RINEX
  bool has_pseudorange = false;
  bool has_carrier_phase = false;
  bool has_doppler = false;
};

/// All observations of one receiver at one epoch.
struct GnssEpoch {
  double time = 0.0;  ///< GPS seconds of week
  std::vector<GnssObs> observations;
};

/// A camera frame; metadata plus the compressed payload.
struct ImageFrame {
  double time = 0.0;  ///< sensor header stamp, in the bag clock domain
  std::uint32_t sequence = 0;
  std::string frame_id;
  std::string encoding;
  int width = 0;
  int height = 0;
  /// Bytes per row when `raw_raster` is set.
  int step = 0;
  /// `payload` is a raw raster when set.
  bool raw_raster = false;
  std::vector<std::uint8_t> payload;  ///< JPEG bytes, or the raster when `raw_raster`
};

/// Position, velocity and attitude of the body in the earth frame.
/// `q_eb` rotates a vector from body to ECEF.
struct NavState {
  double time = 0.0;
  Vec3 p_ecef = Vec3::Zero();
  Vec3 v_ecef = Vec3::Zero();
  Quat q_eb = Quat::Identity();
  Vec3 accel_bias = Vec3::Zero();
  Vec3 gyro_bias = Vec3::Zero();
};

/// Geodetic navigation state.
struct NavStateGeodetic {
  double time = 0.0;
  Geodetic position;
  Vec3 v_enu = Vec3::Zero();
  Vec3 rpy = Vec3::Zero();  ///< roll, pitch, yaw (rad), yaw about -Up
};

/// Horizontal and vertical protection levels, metres.
struct ProtectionLevel {
  double horizontal = 0.0;
  double vertical = 0.0;
  bool valid = false;
};

/// Integrity verdict produced alongside every navigation solution.
enum class IntegrityStatus : std::uint8_t {
  kNominal = 0,
  kAlert = 1,
  kUnavailable = 2,
};

/// One trajectory sample.
struct TrajectoryPoint {
  double time = 0.0;
  Vec3 p_ecef = Vec3::Zero();
  /// Position in the local ENU frame.
  Vec3 p_enu = Vec3::Zero();
  Vec3 v_enu = Vec3::Zero();
  Vec3 rpy = Vec3::Zero();
  int num_satellites = 0;
  int ambiguity_state = 0;  ///< 0 float, 1 fixed, 2 single, 3 none
  IntegrityStatus integrity = IntegrityStatus::kUnavailable;
  double protection_horizontal = 0.0;
  double protection_vertical = 0.0;
};

}  // namespace jo
