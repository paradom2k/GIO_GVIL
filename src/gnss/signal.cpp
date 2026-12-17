#include "gnss/signal.h"

#include <cmath>

namespace jo {
namespace {

constexpr double kSpeedOfLight = 299792458.0;

// Nominal carrier frequencies, hertz.
constexpr double kGpsL1 = 1575.42e6;
constexpr double kGpsL2 = 1227.60e6;
constexpr double kGpsL5 = 1176.45e6;

constexpr double kGalE1 = 1575.42e6;
constexpr double kGalE5a = 1176.45e6;
constexpr double kGalE5b = 1207.14e6;
constexpr double kGalE6 = 1278.75e6;
constexpr double kGalE5AltBoc = 1191.795e6;

constexpr double kBdsB1I = 1561.098e6;
constexpr double kBdsB1C = 1575.42e6;
constexpr double kBdsB2a = 1176.45e6;
constexpr double kBdsB2b = 1207.14e6;
constexpr double kBdsB3I = 1268.52e6;
constexpr double kBdsB2apb = 1191.795e6;

}  // namespace

double signalFrequencyHz(char system, const std::string& observation_code) {
  // Accept both "1C" and "C1C" observation codes.
  if (observation_code.size() < 2) {
    return 0.0;
  }
  const char slot = observation_code[observation_code.size() - 2];
  const char attribute = observation_code[observation_code.size() - 1];
  if (slot < '0' || slot > '9') {
    return 0.0;
  }

  switch (system) {
    case 'G':
    case 'J':
      switch (slot) {
        case '1':
          return kGpsL1;
        case '2':
          return kGpsL2;
        case '5':
          return kGpsL5;
        default:
          return 0.0;
      }
    case 'E':
      switch (slot) {
        case '1':
          return kGalE1;
        case '5':
          return kGalE5a;
        case '6':
          return kGalE6;
        case '7':
          return kGalE5b;
        case '8':
          return kGalE5AltBoc;
        default:
          return 0.0;
      }
    case 'C':
      switch (slot) {
        case '1':
          // Slot 1 is B1C, or B1I for attribute I in RINEX 3.02.
          return attribute == 'I' ? kBdsB1I : kBdsB1C;
        case '2':
          return kBdsB1I;
        case '5':
          return kBdsB2a;
        case '6':
          return kBdsB3I;
        case '7':
          return kBdsB2b;
        case '8':
          return kBdsB2apb;
        default:
          return 0.0;
      }
    default:
      return 0.0;
  }
}

double signalWavelengthMeters(char system, const std::string& observation_code) {
  const double frequency = signalFrequencyHz(system, observation_code);
  if (frequency <= 0.0) {
    return 0.0;
  }
  return kSpeedOfLight / frequency;
}

}  // namespace jo
