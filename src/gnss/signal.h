#pragma once

#include <string>

namespace jo {

/// Carrier frequency in hertz for a RINEX 3 observation code such as "1C" or "C1C".
/// Returns 0.0 for unknown codes; GLONASS is not supported.
double signalFrequencyHz(char system, const std::string& observation_code);

/// Wavelength in metres for the same code, or 0.0 when unknown.
double signalWavelengthMeters(char system, const std::string& observation_code);

}  // namespace jo
