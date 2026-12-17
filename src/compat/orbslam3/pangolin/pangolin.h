// Minimal Pangolin stand-in providing OpenGlMatrix and OpenGL scalar types.
#pragma once

#include <cstddef>

typedef unsigned char GLubyte;
typedef unsigned int GLuint;
typedef int GLint;
typedef float GLfloat;
typedef double GLdouble;
typedef unsigned int GLenum;
typedef unsigned int GLbitfield;
typedef void GLvoid;

namespace pangolin {

/// Column-major 4x4 OpenGL matrix.
struct OpenGlMatrix {
  OpenGlMatrix() {
    for (int i = 0; i < 16; ++i) {
      m[i] = 0.0f;
    }
    m[0] = m[5] = m[10] = m[15] = 1.0f;
  }

  static OpenGlMatrix Identity() { return OpenGlMatrix(); }

  void SetIdentity() {
    for (int i = 0; i < 16; ++i) {
      m[i] = 0.0f;
    }
    m[0] = m[5] = m[10] = m[15] = 1.0f;
  }

  float* operator[](int row) { return &m[row * 4]; }
  const float* operator[](int row) const { return &m[row * 4]; }

  float m[16];
};

}  // namespace pangolin
