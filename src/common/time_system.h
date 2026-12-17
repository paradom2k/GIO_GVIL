#pragma once

#include <cstdint>
#include <string>

namespace jo {

/// GPS time as a week number plus seconds of week.  `sow` may exceed
/// 604800 or be negative; `normalized()` folds it back.
struct GpsTime {
  int week = 0;
  double sow = 0.0;

  /// Total time in seconds for direct comparison.
  double toSeconds() const { return static_cast<double>(week) * 604800.0 + sow; }

  static GpsTime fromSeconds(double seconds) {
    GpsTime t;
    t.week = static_cast<int>(seconds / 604800.0);
    t.sow = seconds - static_cast<double>(t.week) * 604800.0;
    return t;
  }

  GpsTime normalized() const { return fromSeconds(toSeconds()); }
};

/// Difference in seconds, `lhs - rhs`.
double secondsBetween(const GpsTime& lhs, const GpsTime& rhs);

/// Civil calendar fields to GPS time.  No leap-second correction is applied.
/// Returns false for an invalid date.
bool civilToGpsTime(int year, int month, int day, int hour, int minute,
                    double second, GpsTime* out);

/// Convert civil calendar fields to seconds of week.
double civilToSecondsOfWeek(int year, int month, int day, int hour, int minute,
                            double second);

/// GPS-to-UTC offset in seconds.
double gpsToUtcOffsetSeconds();

/// Julian date from GPS time, used when reading ephemeris and SP3 records.
double julianDate(const GpsTime& time);

/// Abbreviated representation such as "2323:374841.000".
std::string formatGpsTime(const GpsTime& time);

/// Local time (UTC+8), formatted as "YYYY-MM-DD HH:MM:SS.sss".
std::string formatLocalTime(const GpsTime& time);

/// Parse a `YYYY-MM-DD-HH-MM-SS` prefix into GPS time.  Returns false on mismatch.
bool parseDatasetFileStamp(const std::string& name, GpsTime* out);

}  // namespace jo
