// Windows/POSIX compatibility shims.
// Provides usleep, math constants, COMPILEDWITHC11 and include ordering.
#pragma once

#if defined(_WIN32)

#ifndef WIN32_LEAN_AND_MEAN
#define WIN32_LEAN_AND_MEAN
#endif

#define NOMINMAX 1
// Prevent glog conflicts with windows.h ERROR macro.
#define GLOG_NO_ABBREVIATED_SEVERITIES 1
#include <winsock2.h>
#include <windows.h>

#include <cmath>
#include <cstdarg>
#include <cstdio>
#include <cstdlib>
#include <cstring>

#define COMPILEDWITHC11 1

#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif
#ifndef M_PI_2
#define M_PI_2 1.57079632679489661923
#endif
#ifndef M_PI_4
#define M_PI_4 0.78539816339744830962
#endif

/// Windows implementation of usleep using Sleep.
inline int usleep(unsigned int microseconds) {
  if (microseconds >= 1000u) {
    Sleep(microseconds / 1000u);
  } else if (microseconds > 0u) {
    Sleep(1u);
  }
  return 0;
}

/// Windows implementation of vasprintf.
inline int vasprintf(char** out, const char* format, va_list args) {
  va_list copy;
  va_copy(copy, args);
  const int needed = _vscprintf(format, copy);
  va_end(copy);
  if (needed < 0) {
    return -1;
  }
  char* buffer = static_cast<char*>(std::malloc(static_cast<std::size_t>(needed) + 1));
  if (buffer == nullptr) {
    return -1;
  }
  const int written = vsnprintf(buffer, static_cast<std::size_t>(needed) + 1, format, args);
  *out = buffer;
  return written;
}

#endif  // _WIN32
