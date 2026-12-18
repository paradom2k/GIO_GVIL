// gio_ui: windowed UI for running a configuration.
// Draws configuration, trajectory, camera frame and log on a worker thread.

#include "gio_conf.h"
#include "gio_files.h"
#include "gio_run.h"
#include "gio_sensors.h"
#include "common/geodesy.h"

#include "ORBextractor.h"


#include <memory>

#include <GLFW/glfw3.h>

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <cstdlib>
#include <mutex>
#include <string>
#include <thread>
#include <unordered_map>
#include <unordered_set>
#include <vector>

namespace {

// 5x7 bitmap font table for printable ASCII glyphs.
static const unsigned char kFontBytes[768] = {
    0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x10, 0x10, 0x10, 0x10, 0x00, 0x10, 0x00, 0x00,
    0x28, 0x28, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x28, 0x7c, 0x28, 0x28, 0x7c, 0x28, 0x00, 0x00,
    0x10, 0x3c, 0x50, 0x38, 0x14, 0x78, 0x10, 0x00, 0x64, 0x68, 0x10, 0x20, 0x2c, 0x4c, 0x00, 0x00,
    0x30, 0x48, 0x50, 0x20, 0x54, 0x48, 0x34, 0x00, 0x10, 0x10, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
    0x08, 0x10, 0x20, 0x20, 0x20, 0x10, 0x08, 0x00, 0x20, 0x10, 0x08, 0x08, 0x08, 0x10, 0x20, 0x00,
    0x00, 0x28, 0x10, 0x7c, 0x10, 0x28, 0x00, 0x00, 0x00, 0x10, 0x10, 0x7c, 0x10, 0x10, 0x00, 0x00,
    0x00, 0x00, 0x00, 0x00, 0x00, 0x10, 0x20, 0x00, 0x00, 0x00, 0x00, 0x7c, 0x00, 0x00, 0x00, 0x00,
    0x00, 0x00, 0x00, 0x00, 0x00, 0x10, 0x00, 0x00, 0x04, 0x08, 0x10, 0x20, 0x40, 0x00, 0x00, 0x00,
    0x38, 0x44, 0x4c, 0x54, 0x64, 0x44, 0x38, 0x00, 0x10, 0x30, 0x10, 0x10, 0x10, 0x10, 0x38, 0x00,
    0x38, 0x44, 0x04, 0x18, 0x20, 0x40, 0x7c, 0x00, 0x7c, 0x08, 0x10, 0x18, 0x04, 0x44, 0x38, 0x00,
    0x08, 0x18, 0x28, 0x48, 0x7c, 0x08, 0x08, 0x00, 0x7c, 0x40, 0x78, 0x04, 0x04, 0x44, 0x38, 0x00,
    0x18, 0x20, 0x40, 0x78, 0x44, 0x44, 0x38, 0x00, 0x7c, 0x04, 0x08, 0x10, 0x20, 0x20, 0x20, 0x00,
    0x38, 0x44, 0x44, 0x38, 0x44, 0x44, 0x38, 0x00, 0x38, 0x44, 0x44, 0x3c, 0x04, 0x08, 0x30, 0x00,
    0x00, 0x10, 0x00, 0x00, 0x00, 0x10, 0x00, 0x00, 0x00, 0x10, 0x00, 0x00, 0x00, 0x10, 0x20, 0x00,
    0x08, 0x10, 0x20, 0x40, 0x20, 0x10, 0x08, 0x00, 0x00, 0x00, 0x7c, 0x00, 0x7c, 0x00, 0x00, 0x00,
    0x20, 0x10, 0x08, 0x04, 0x08, 0x10, 0x20, 0x00, 0x38, 0x44, 0x04, 0x18, 0x10, 0x00, 0x10, 0x00,
    0x38, 0x44, 0x5c, 0x54, 0x5c, 0x40, 0x38, 0x00, 0x10, 0x28, 0x44, 0x44, 0x7c, 0x44, 0x44, 0x00,
    0x78, 0x44, 0x44, 0x78, 0x44, 0x44, 0x78, 0x00, 0x38, 0x44, 0x40, 0x40, 0x40, 0x44, 0x38, 0x00,
    0x70, 0x48, 0x44, 0x44, 0x44, 0x48, 0x70, 0x00, 0x7c, 0x40, 0x40, 0x78, 0x40, 0x40, 0x7c, 0x00,
    0x7c, 0x40, 0x40, 0x78, 0x40, 0x40, 0x40, 0x00, 0x38, 0x44, 0x40, 0x5c, 0x44, 0x44, 0x3c, 0x00,
    0x44, 0x44, 0x44, 0x7c, 0x44, 0x44, 0x44, 0x00, 0x38, 0x10, 0x10, 0x10, 0x10, 0x10, 0x38, 0x00,
    0x1c, 0x08, 0x08, 0x08, 0x08, 0x48, 0x30, 0x00, 0x44, 0x48, 0x50, 0x60, 0x50, 0x48, 0x44, 0x00,
    0x40, 0x40, 0x40, 0x40, 0x40, 0x40, 0x7c, 0x00, 0x44, 0x6c, 0x54, 0x54, 0x44, 0x44, 0x44, 0x00,
    0x44, 0x44, 0x64, 0x54, 0x4c, 0x44, 0x44, 0x00, 0x38, 0x44, 0x44, 0x44, 0x44, 0x44, 0x38, 0x00,
    0x78, 0x44, 0x44, 0x78, 0x40, 0x40, 0x40, 0x00, 0x38, 0x44, 0x44, 0x44, 0x54, 0x48, 0x34, 0x00,
    0x78, 0x44, 0x44, 0x78, 0x50, 0x48, 0x44, 0x00, 0x3c, 0x40, 0x40, 0x38, 0x04, 0x04, 0x78, 0x00,
    0x7c, 0x10, 0x10, 0x10, 0x10, 0x10, 0x10, 0x00, 0x44, 0x44, 0x44, 0x44, 0x44, 0x44, 0x38, 0x00,
    0x44, 0x44, 0x44, 0x44, 0x44, 0x28, 0x10, 0x00, 0x44, 0x44, 0x44, 0x54, 0x54, 0x6c, 0x44, 0x00,
    0x44, 0x44, 0x28, 0x10, 0x28, 0x44, 0x44, 0x00, 0x44, 0x44, 0x28, 0x10, 0x10, 0x10, 0x10, 0x00,
    0x7c, 0x04, 0x08, 0x10, 0x20, 0x40, 0x7c, 0x00, 0x38, 0x20, 0x20, 0x20, 0x20, 0x20, 0x38, 0x00,
    0x40, 0x20, 0x10, 0x08, 0x04, 0x00, 0x00, 0x00, 0x38, 0x08, 0x08, 0x08, 0x08, 0x08, 0x38, 0x00,
    0x10, 0x28, 0x44, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x7c, 0x00,
    0x20, 0x10, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x38, 0x04, 0x3c, 0x44, 0x3c, 0x00,
    0x40, 0x40, 0x78, 0x44, 0x44, 0x44, 0x78, 0x00, 0x00, 0x00, 0x3c, 0x40, 0x40, 0x40, 0x3c, 0x00,
    0x04, 0x04, 0x3c, 0x44, 0x44, 0x44, 0x3c, 0x00, 0x00, 0x00, 0x38, 0x44, 0x7c, 0x40, 0x3c, 0x00,
    0x18, 0x24, 0x20, 0x78, 0x20, 0x20, 0x20, 0x00, 0x00, 0x00, 0x3c, 0x44, 0x44, 0x3c, 0x04, 0x38,
    0x40, 0x40, 0x78, 0x44, 0x44, 0x44, 0x44, 0x00, 0x10, 0x00, 0x30, 0x10, 0x10, 0x10, 0x38, 0x00,
    0x08, 0x00, 0x18, 0x08, 0x08, 0x08, 0x48, 0x30, 0x40, 0x40, 0x48, 0x50, 0x60, 0x50, 0x48, 0x00,
    0x30, 0x10, 0x10, 0x10, 0x10, 0x10, 0x38, 0x00, 0x00, 0x00, 0x68, 0x54, 0x54, 0x54, 0x44, 0x00,
    0x00, 0x00, 0x78, 0x44, 0x44, 0x44, 0x44, 0x00, 0x00, 0x00, 0x38, 0x44, 0x44, 0x44, 0x38, 0x00,
    0x00, 0x00, 0x78, 0x44, 0x44, 0x78, 0x40, 0x40, 0x00, 0x00, 0x3c, 0x44, 0x44, 0x3c, 0x04, 0x04,
    0x00, 0x00, 0x58, 0x64, 0x40, 0x40, 0x40, 0x00, 0x00, 0x00, 0x3c, 0x40, 0x38, 0x04, 0x78, 0x00,
    0x20, 0x20, 0x78, 0x20, 0x20, 0x24, 0x18, 0x00, 0x00, 0x00, 0x44, 0x44, 0x44, 0x4c, 0x34, 0x00,
    0x00, 0x00, 0x44, 0x44, 0x44, 0x28, 0x10, 0x00, 0x00, 0x00, 0x44, 0x54, 0x54, 0x54, 0x28, 0x00,
    0x00, 0x00, 0x44, 0x28, 0x10, 0x28, 0x44, 0x00, 0x00, 0x00, 0x44, 0x44, 0x44, 0x3c, 0x04, 0x38,
    0x00, 0x00, 0x7c, 0x08, 0x10, 0x20, 0x7c, 0x00, 0x18, 0x20, 0x20, 0x60, 0x20, 0x20, 0x18, 0x00,
    0x10, 0x10, 0x10, 0x10, 0x10, 0x10, 0x10, 0x00, 0x30, 0x08, 0x08, 0x0c, 0x08, 0x08, 0x30, 0x00,
    0x00, 0x00, 0x00, 0x34, 0x48, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
};

const std::uint8_t* const kGlyphs = kFontBytes;

constexpr int kGlyphW = 5;
constexpr int kGlyphH = 8;
constexpr int kGlyphAdvance = 5 + 1;   // glyph width plus one blank column
constexpr int kFirstChar = 32;
constexpr int kLastChar = 126;

// Glyph atlas: one textured quad per character.
constexpr int kAtlasCols = 16;
constexpr int kAtlasRows = 6;
constexpr int kAtlasCellW = 8;  // 5 px glyph + transparent margin
constexpr int kAtlasCellH = 8;
constexpr int kAtlasW = kAtlasCols * kAtlasCellW;
constexpr int kAtlasH = kAtlasRows * kAtlasCellH;

GLuint g_font_texture = 0;

void ensureFontTexture() {
  if (g_font_texture != 0) {
    return;
  }
  std::vector<unsigned char> pixels(static_cast<std::size_t>(kAtlasW) * kAtlasH * 4, 0);
  for (int code = kFirstChar; code <= kLastChar; ++code) {
    const int idx = code - kFirstChar;
    const int cx = (idx % kAtlasCols) * kAtlasCellW;
    const int cy = (idx / kAtlasCols) * kAtlasCellH;
    const std::uint8_t* rows = &kGlyphs[idx * kGlyphH];
    for (int row = 0; row < kGlyphH; ++row) {
      for (int col = 0; col < kGlyphW; ++col) {
        if ((rows[row] >> (6 - col)) & 1) {
          const std::size_t o = (static_cast<std::size_t>(cy + row) * kAtlasW + (cx + col)) * 4;
          pixels[o + 0] = 255;
          pixels[o + 1] = 255;
          pixels[o + 2] = 255;
          pixels[o + 3] = 255;
        }
      }
    }
  }
  glGenTextures(1, &g_font_texture);
  glBindTexture(GL_TEXTURE_2D, g_font_texture);
  glPixelStorei(GL_UNPACK_ALIGNMENT, 1);
  glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, GL_NEAREST);
  glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MAG_FILTER, GL_NEAREST);
  glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_S, GL_CLAMP);
  glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_T, GL_CLAMP);
  glTexImage2D(GL_TEXTURE_2D, 0, GL_RGBA, kAtlasW, kAtlasH, 0, GL_RGBA, GL_UNSIGNED_BYTE,
               pixels.data());
  glBindTexture(GL_TEXTURE_2D, 0);
}

void drawText(float x, float y, const std::string& text, float scale, float r, float g, float b) {
  if (text.empty()) {
    return;
  }
  ensureFontTexture();
  glEnable(GL_BLEND);
  glBlendFunc(GL_SRC_ALPHA, GL_ONE_MINUS_SRC_ALPHA);
  glEnable(GL_TEXTURE_2D);
  glBindTexture(GL_TEXTURE_2D, g_font_texture);
  glColor4f(r, g, b, 1.0f);
  glBegin(GL_QUADS);
  float pen = x;
  for (char ch : text) {
    const int code = static_cast<unsigned char>(ch);
    if (code >= kFirstChar && code <= kLastChar) {
      const int idx = code - kFirstChar;
      const int cx = (idx % kAtlasCols) * kAtlasCellW;
      const int cy = (idx / kAtlasCols) * kAtlasCellH;
      const float u0 = static_cast<float>(cx) / kAtlasW;
      const float v0 = static_cast<float>(cy) / kAtlasH;
      const float u1 = static_cast<float>(cx + kGlyphW) / kAtlasW;
      const float v1 = static_cast<float>(cy + kGlyphH) / kAtlasH;
      const float px = pen;
      const float py = y;
      glTexCoord2f(u0, v0); glVertex2f(px, py);
      glTexCoord2f(u1, v0); glVertex2f(px + kGlyphW * scale, py);
      glTexCoord2f(u1, v1); glVertex2f(px + kGlyphW * scale, py + kGlyphH * scale);
      glTexCoord2f(u0, v1); glVertex2f(px, py + kGlyphH * scale);
    }
    pen += kGlyphAdvance * scale;
  }
  glEnd();
  glBindTexture(GL_TEXTURE_2D, 0);
  glDisable(GL_TEXTURE_2D);
  glDisable(GL_BLEND);
  glColor3f(1.0f, 1.0f, 1.0f);
}

float textWidth(const std::string& text, float scale) {
  return static_cast<float>(text.size()) * kGlyphAdvance * scale;
}

void fillRect(float x, float y, float w, float h, float r, float g, float b, float a = 1.0f) {
  glColor4f(r, g, b, a);
  glBegin(GL_QUADS);
  glVertex2f(x, y);
  glVertex2f(x + w, y);
  glVertex2f(x + w, y + h);
  glVertex2f(x, y + h);
  glEnd();
}

void strokeRect(float x, float y, float w, float h, float r, float g, float b) {
  glColor3f(r, g, b);
  glBegin(GL_LINE_LOOP);
  glVertex2f(x + 0.5f, y + 0.5f);
  glVertex2f(x + w - 0.5f, y + 0.5f);
  glVertex2f(x + w - 0.5f, y + h - 0.5f);
  glVertex2f(x + 0.5f, y + h - 0.5f);
  glEnd();
}

// ---- shared state ----
struct Shared {
  std::mutex mutex;
    /// Poses as x,y,z triples in the world frame.
  std::vector<float> trajectory;
  std::vector<float> final_xy;
    /// Convert GNSS ECEF poses to local ENU using the first pose as origin.
  bool enu_valid = false;
  Eigen::Vector3d enu_origin = Eigen::Vector3d::Zero();
  Eigen::Matrix3d ecef_to_enu = Eigen::Matrix3d::Identity();
  std::vector<unsigned char> frame;///< current left frame, 8-bit grayscale
  cv::Mat frame_mat;               ///< refcounted frame from the runner
  int frame_w = 0;
  int frame_h = 0;
  std::uint64_t frame_serial = 0;  ///< frame change counter; texture upload skipped when unchanged
  std::vector<float> keypoints;    ///< x,y keypoint pairs for the displayed frame
  std::vector<unsigned char> frame_right;
  cv::Mat frame_right_mat;
  int frame_w_right = 0;
  int frame_h_right = 0;
  std::uint64_t frame_right_serial = 0;
  std::vector<float> keypoints_right;
    /// Run generation counter; resets image state between runs.
  std::uint64_t run_generation = 0;
    /// Dense LiDAR local cloud: x,y,z triples and intensity.
  std::vector<float> cloud_xyz;
  std::vector<float> cloud_intensity;
    /// Accumulated LiDAR map, one point per metre cell.
  /// Drawing reads an immutable snapshot.
  std::shared_ptr<const std::vector<float> > map_xyz;
  std::shared_ptr<const std::vector<float> > map_intensity;
  std::vector<float> map_build_xyz;      ///< worker-only until a snapshot is taken
  std::vector<float> map_build_intensity;
  std::unordered_map<std::uint64_t, std::size_t> map_keys;
  double map_cell = 0.25;
  std::size_t cloud_generation_seen = 0;
  std::size_t map_snapshots = 0;
  float pose_qw = 1.0f, pose_qx = 0.0f, pose_qy = 0.0f, pose_qz = 0.0f;
  std::size_t frame_index = 0;
  std::size_t frame_count = 0;
  double stamp = 0.0;
  std::atomic<bool> running{false};
  std::atomic<bool> finished{false};
    /// Stop requested by STOP; polled once per frame.
  std::atomic<bool> stop_requested{false};
  std::string status;
  gio::RunResult result;
};

Shared g_shared;
std::thread g_worker;
std::unique_ptr<ORB_SLAM3::ORBextractor> g_extractor;
gio::Conf g_conf;
std::vector<std::string> g_confs;
int g_selected = 0;

/// Reset the GNSS display frame and map conversion origin.
void resetTrajectoryFrame() {
  g_shared.enu_valid = false;
}

/// Append one pose, converting GNSS ECEF poses to ENU.
void appendTrajectoryPoint(std::vector<float>* out, double x, double y, double z) {
  if (!gio::isGnssMode(g_conf.mode)) {
    out->push_back(static_cast<float>(x));
    out->push_back(static_cast<float>(y));
    out->push_back(static_cast<float>(z));
    return;
  }
  const Eigen::Vector3d ecef(x, y, z);
  if (!ecef.allFinite()) {
    return;
  }
  if (!g_shared.enu_valid) {
    g_shared.enu_origin = ecef;
    const jo::Geodetic origin = jo::ecefToGeodetic(ecef);
    g_shared.ecef_to_enu = jo::ecefToEnuRotation(origin);
    g_shared.enu_valid = true;
  }
  const Eigen::Vector3d enu = g_shared.ecef_to_enu * (ecef - g_shared.enu_origin);
  out->push_back(static_cast<float>(enu.x()));
  out->push_back(static_cast<float>(enu.y()));
  out->push_back(static_cast<float>(enu.z()));
}
bool g_show_trajectory = true;
bool g_show_map = true;
bool g_show_left = true;
bool g_show_right = true;
bool g_mouse_was_down = false;
/// Right image column width (px); negative follows the image aspect.
float g_image_col_override = -1.0f;
bool g_splitter_dragging = false;
/// Configuration panel width (px); negative means default.
float g_panel_width_override = -1.0f;
bool g_panel_splitter_dragging = false;
std::string g_log_tail;

// ---- the worker ----
void progressCallback(const gio::ProgressInfo& info, void* user) {
  Shared* shared = static_cast<Shared*>(user);
  std::lock_guard<std::mutex> lock(shared->mutex);
  shared->frame_index = info.frame;
  shared->frame_count = info.frames;
  shared->stamp = info.stamp;
  if (info.tracked) {
        // Store all three axes; GNSS poses are converted from ECEF to ENU.
    appendTrajectoryPoint(&shared->trajectory, info.x, info.y, info.z);
  }
  if (info.gray != nullptr && info.width > 0 && info.height > 0) {
    if (!info.gray_mat.empty()) {
            // Keep the Mat header without copying pixels.
      shared->frame_mat = info.gray_mat;
      shared->frame.clear();
    } else {
      const std::size_t bytes = static_cast<std::size_t>(info.width) * info.height;
      shared->frame.assign(info.gray, info.gray + bytes);
      shared->frame_mat.release();
    }
    shared->frame_w = info.width;
    shared->frame_h = info.height;
    ++shared->frame_serial;
        // Use the tracker's own keypoints from the progress info.
    shared->keypoints.clear();
    if (info.keypoints_xy != nullptr && info.keypoint_count > 0) {
      shared->keypoints.assign(info.keypoints_xy, info.keypoints_xy + info.keypoint_count * 2);
    }
  }
  if (info.gray_right != nullptr && info.width_right > 0 && info.height_right > 0) {
    if (!info.gray_right_mat.empty()) {
      shared->frame_right_mat = info.gray_right_mat;
      shared->frame_right.clear();
    } else {
      const std::size_t bytes = static_cast<std::size_t>(info.width_right) * info.height_right;
      shared->frame_right.assign(info.gray_right, info.gray_right + bytes);
      shared->frame_right_mat.release();
    }
    shared->frame_w_right = info.width_right;
    shared->frame_h_right = info.height_right;
    ++shared->frame_right_serial;
    shared->keypoints_right.clear();
    if (info.keypoints_right_xy != nullptr && info.keypoint_right_count > 0) {
      shared->keypoints_right.assign(info.keypoints_right_xy,
                                     info.keypoints_right_xy + info.keypoint_right_count * 2);
    }
  }
  if (info.cloud_xyz != nullptr && info.cloud_count > 0) {
        // Convert GNSS ECEF cloud points to the trajectory's local ENU frame.
    const float* cloud = info.cloud_xyz;
    std::vector<float> cloud_enu;
    if (gio::isGnssMode(g_conf.mode) && g_shared.enu_valid) {
      cloud_enu.resize(info.cloud_count * 3);
      for (std::size_t i = 0; i < info.cloud_count; ++i) {
        const Eigen::Vector3d ecef(info.cloud_xyz[i * 3], info.cloud_xyz[i * 3 + 1],
                                   info.cloud_xyz[i * 3 + 2]);
        const Eigen::Vector3d enu = g_shared.ecef_to_enu * (ecef - g_shared.enu_origin);
        cloud_enu[i * 3] = static_cast<float>(enu.x());
        cloud_enu[i * 3 + 1] = static_cast<float>(enu.y());
        cloud_enu[i * 3 + 2] = static_cast<float>(enu.z());
      }
      cloud = cloud_enu.data();
    }
    shared->cloud_xyz.assign(cloud, cloud + info.cloud_count * 3);
    shared->cloud_intensity.assign(info.cloud_intensity, info.cloud_intensity + info.cloud_count);
    if (info.cloud_generation != shared->cloud_generation_seen) {
      shared->cloud_generation_seen = info.cloud_generation;
            // Accumulate map points on an adaptive grid, capped.
      const std::size_t kMapPointCap = 4000000;
      const std::size_t before = shared->map_build_intensity.size();
      for (int attempt = 0; attempt < 4 && shared->map_build_intensity.size() >= kMapPointCap; ++attempt) {
        shared->map_cell *= 2.0;
        shared->map_keys.clear();
        std::vector<float> merged_xyz;
        std::vector<float> merged_intensity;
        merged_xyz.reserve(shared->map_build_intensity.size() / 2 + 1);
        merged_intensity.reserve(shared->map_build_intensity.size() / 2 + 1);
        shared->map_keys.reserve(shared->map_build_intensity.size() / 2 + 1);
        for (std::size_t i = 0; i < shared->map_build_intensity.size(); ++i) {
          const float px = shared->map_build_xyz[i * 3];
          const float py = shared->map_build_xyz[i * 3 + 1];
          const float pz = shared->map_build_xyz[i * 3 + 2];
          const long long ix = static_cast<long long>(std::floor(px / shared->map_cell));
          const long long iy = static_cast<long long>(std::floor(py / shared->map_cell));
          const long long iz = static_cast<long long>(std::floor(pz / shared->map_cell));
          const std::uint64_t key =
              (static_cast<std::uint64_t>(ix * 73856093LL) ^
               static_cast<std::uint64_t>(iy * 19349663LL) ^
               static_cast<std::uint64_t>(iz * 83492791LL));
          if (shared->map_keys.emplace(key, merged_intensity.size()).second) {
            merged_xyz.push_back(px);
            merged_xyz.push_back(py);
            merged_xyz.push_back(pz);
            merged_intensity.push_back(shared->map_build_intensity[i]);
          }
        }
        shared->map_build_xyz.swap(merged_xyz);
        shared->map_build_intensity.swap(merged_intensity);
      }
      for (std::size_t i = 0; i < info.cloud_count && shared->map_build_intensity.size() < kMapPointCap; ++i) {
        const float px = cloud[i * 3];
        const float py = cloud[i * 3 + 1];
        const float pz = cloud[i * 3 + 2];
                // Hash grid key for coordinates; avoids 21-bit packing overflow.
        const long long ix = static_cast<long long>(std::floor(px / shared->map_cell));
        const long long iy = static_cast<long long>(std::floor(py / shared->map_cell));
        const long long iz = static_cast<long long>(std::floor(pz / shared->map_cell));
        const std::uint64_t key =
            (static_cast<std::uint64_t>(ix * 73856093LL) ^
             static_cast<std::uint64_t>(iy * 19349663LL) ^
             static_cast<std::uint64_t>(iz * 83492791LL));
        auto found = shared->map_keys.find(key);
        if (found == shared->map_keys.end()) {
          const std::size_t index = shared->map_build_intensity.size();
          shared->map_keys.emplace(key, index);
          shared->map_build_xyz.push_back(px);
          shared->map_build_xyz.push_back(py);
          shared->map_build_xyz.push_back(pz);
          shared->map_build_intensity.push_back(info.cloud_intensity[i]);
        } else if (info.cloud_intensity[i] > shared->map_build_intensity[found->second]) {
                    // Keep the strongest return per 1 m cell.
          shared->map_build_xyz[found->second * 3] = px;
          shared->map_build_xyz[found->second * 3 + 1] = py;
          shared->map_build_xyz[found->second * 3 + 2] = pz;
          shared->map_build_intensity[found->second] = info.cloud_intensity[i];
        }
      }
            // Publish the map snapshot every fifth rebuild.
      const std::size_t snapshot_before = shared->map_snapshots;
      if (++shared->map_snapshots % 2 == 0 || before == 0) {
        shared->map_xyz = std::make_shared<const std::vector<float> >(shared->map_build_xyz);
        shared->map_intensity = std::make_shared<const std::vector<float> >(shared->map_build_intensity);
      }
      if (snapshot_before % 20 == 0) {
        std::printf("[map] epoch %.1f gen %zu cloud %zu map %zu snapshots %zu\n",
                    info.stamp, info.cloud_generation, info.cloud_count,
                    shared->map_build_intensity.size(), shared->map_snapshots);
        std::fflush(stdout);
      }
    }
  }
}

void workerMain(gio::Conf conf, std::string repo_root) {
  g_shared.finished = false;
  {
        // Clear image state at the start of each run.
    std::lock_guard<std::mutex> lock(g_shared.mutex);
    g_shared.frame.clear();
    g_shared.frame_mat.release();
    g_shared.frame_w = 0;
    g_shared.frame_h = 0;
    g_shared.frame_serial = 0;
    g_shared.keypoints.clear();
    g_shared.frame_right.clear();
    g_shared.frame_right_mat.release();
    g_shared.frame_w_right = 0;
    g_shared.frame_h_right = 0;
    g_shared.frame_right_serial = 0;
    g_shared.keypoints_right.clear();
    g_shared.frame_index = 0;
    g_shared.frame_count = 0;
    g_shared.stamp = 0.0;
    ++g_shared.run_generation;
  }
  const gio::RunResult result =
      gio::runConf(conf, repo_root, progressCallback, &g_shared, &g_shared.stop_requested);
  std::lock_guard<std::mutex> lock(g_shared.mutex);
  g_shared.result = result;
  g_shared.status = result.cancelled ? "stopped" : (result.ok ? "finished" : ("failed: " + result.error));
  {
    const double frames = static_cast<double>(std::max<std::size_t>(1, result.frames));
    std::printf("[I] ui timing: wall %.1f s (%.1f ms/frame), track %.1f s, io wait %.1f s (%.1f ms/frame), "
                "decode %.1f s%s, progress callback %.2f s (%.2f ms/frame)\n",
                result.wall_seconds, result.wall_seconds * 1000.0 / frames, result.seconds_track,
                result.seconds_io_wait, result.seconds_io_wait * 1000.0 / frames,
                result.seconds_decode, result.prefetched ? " (prefetched)" : "", result.seconds_progress,
                result.seconds_progress * 1000.0 / frames);
    std::fflush(stdout);
  }
    // Draw the finished trajectory from the written file.
  g_shared.final_xy.clear();
  resetTrajectoryFrame();
  std::vector<std::string> lines;
  std::string error;
  if (gio::readLines(result.solution_path, &lines, &error)) {
    for (const std::string& line : lines) {
      double t = 0.0, x = 0.0, y = 0.0, z = 0.0;
      if (std::sscanf(line.c_str(), "%lf %lf %lf %lf", &t, &x, &y, &z) == 4) {
        appendTrajectoryPoint(&g_shared.final_xy, x, y, z);
      }
    }
  }
  {
    const std::size_t count = g_shared.map_build_xyz.size() / 3;
    if (count > 0) {
      float lo[3] = {g_shared.map_build_xyz[0], g_shared.map_build_xyz[1], g_shared.map_build_xyz[2]};
      float hi[3] = {lo[0], lo[1], lo[2]};
      for (std::size_t i = 1; i < count; ++i) {
        for (int a = 0; a < 3; ++a) {
          const float v = g_shared.map_build_xyz[i * 3 + static_cast<std::size_t>(a)];
          if (v < lo[a]) lo[a] = v;
          if (v > hi[a]) hi[a] = v;
        }
      }
      std::printf("[map] final UI map %zu points, extent x %.1f..%.1f y %.1f..%.1f z %.1f..%.1f\n",
                  count, lo[0], hi[0], lo[1], hi[1], lo[2], hi[2]);
      g_shared.map_xyz = std::make_shared<const std::vector<float> >(g_shared.map_build_xyz);
      g_shared.map_intensity = std::make_shared<const std::vector<float> >(g_shared.map_build_intensity);
    }
  }
  g_shared.running = false;
  g_shared.finished = true;
}

// ---- conf discovery ----
std::string repoRoot() {
  std::string root = gio::repoRootFrom(gio::executablePath());
  return root;
}

void scanConfs(const std::string& root) {
  g_confs.clear();
  std::vector<std::string> files;
  std::string error;
  if (gio::listFiles(root + "/conf", &files, &error)) {
    for (const std::string& file : files) {
      if (file.size() > 5 && file.compare(file.size() - 5, 5, ".conf") == 0) {
        g_confs.push_back(file);
      }
    }
  }
}

// ---- the panels ----
/// Panel layout and redraw-rate limit.
void paceUiFrame() {
  static double last = 0.0;
  constexpr double kTarget = 1.0 / 30.0;
  const double now = glfwGetTime();
  if (last > 0.0 && now - last < kTarget) {
    std::this_thread::sleep_for(std::chrono::duration<double>(kTarget - (now - last)));
  }
  last = glfwGetTime();
}

/// Panel geometry shared by drawing and hit testing.
struct Layout {
  float panel = 300.0f;
  float list_top = 32.0f;   ///< y of the first configuration row, inside the panel
    // Panel width is adjustable by dragging its right divider.
  static constexpr float kPanelMin = 220.0f;
  static constexpr float kPanelMax = 560.0f;
  float row = 22.0f;        ///< height of one configuration row
  float button_h = 30.0f;   ///< height of the RUN / STOP / RELOAD buttons
  float run_y = 0.0f;       ///< y of the buttons, from the row count
  float run_w = 0.0f;       ///< width of one button
  float stop_x = 0.0f;      ///< left edge of STOP
  float reload_x = 0.0f;    ///< left edge of RELOAD
  float image_w = 560.0f;
  float view_y = 0.0f;      ///< y of the VIEW checkbox block

  void compute(std::size_t conf_count) {
    run_y = list_top + row * static_cast<float>(conf_count) + 8.0f;
        // Three across: two 6 px margins and two 6 px gaps.
    run_w = (panel - 24.0f) / 3.0f;
    stop_x = 6.0f + run_w + 6.0f;
    reload_x = stop_x + run_w + 6.0f;
        // buttons + gap + info lines, then the VIEW block.
    view_y = run_y + button_h + 12.0f + 6.0f * 14.0f + 10.0f;
  }
    /// The configuration row under `my`, or -1.
  int rowAt(double my) const {
    if (my < static_cast<double>(list_top) - 3.0) {
      return -1;
    }
    const int index = static_cast<int>((my - (static_cast<double>(list_top) - 3.0)) /
                                       static_cast<double>(row));
    return (index >= 0 && index < static_cast<int>(g_confs.size())) ? index : -1;
  }
    /// True when (mx, my) is inside the RUN button.
  bool onRun(double mx, double my) const {
    return mx >= 6.0 && mx < 6.0 + run_w && my >= run_y && my < run_y + button_h;
  }
    /// True when (mx, my) is inside STOP.
  bool onStop(double mx, double my) const {
    return mx >= stop_x && mx < stop_x + run_w && my >= run_y && my < run_y + button_h;
  }
    /// True when (mx, my) is inside RELOAD.
  bool onReload(double mx, double my) const {
    return mx >= reload_x && mx < reload_x + run_w && my >= run_y && my < run_y + button_h;
  }
};

/// Apply panel width and recompute row/button geometry.
void applyPanelWidth(Layout* layout, int window_width) {
  const float max_width = std::max(Layout::kPanelMin,
                                   std::min(Layout::kPanelMax, static_cast<float>(window_width) * 0.5f));
  if (g_panel_width_override > 0.0f) {
    layout->panel = std::min(std::max(g_panel_width_override, Layout::kPanelMin), max_width);
  } else {
    layout->panel = 300.0f;
  }
  layout->compute(g_confs.size());
}

/// Pick the vertical world axis from pose spans and the previous choice.
int pickVerticalAxis(const float span[3], int previous) {
  int up = 0;
  if (span[1] < span[up]) up = 1;
  if (span[2] < span[up]) up = 2;
  if (previous < 0) return up;
  if (previous == up) return up;
  const float largest = std::max(span[0], std::max(span[1], span[2]));
  if (largest <= 5.0f) return previous;      // too little motion for the spans to mean anything yet
  float second = largest;
  for (int a = 0; a < 3; ++a) {
    if (a != up && span[a] < second) second = span[a];
  }
  return (second > 1.0f && span[up] < 0.35f * second) ? up : previous;
}

// Map colour used under the trajectory.
void intensityColor(float v, float* r, float* g, float* b);
void beginClip(float x, float y, float w, float h);
void endClip();

void drawTrajectory(float x, float y, float w, float h, const Shared& view) {
    // Dark background colours for the map and trajectory panels.
  fillRect(x, y, w, h, 0.09f, 0.10f, 0.13f);
  strokeRect(x, y, w, h, 0.26f, 0.29f, 0.34f);

  const std::vector<float>& path = view.final_xy.empty() ? view.trajectory : view.final_xy;
  if (path.size() < 9) {
    drawText(x + 10, y + 8, "TRAJECTORY  ground plane, metres", 1.4f, 0.75f, 0.80f, 0.86f);
    drawText(x + 10, y + 30, "no pose yet", 1.6f, 0.55f, 0.58f, 0.62f);
    return;
  }

    // Ground-plane axes are chosen from pose spans at draw time.
  float lo[3] = {path[0], path[1], path[2]};
  float hi[3] = {path[0], path[1], path[2]};
  for (std::size_t i = 0; i + 2 < path.size(); i += 3) {
    for (int a = 0; a < 3; ++a) {
      lo[a] = std::min(lo[a], path[i + a]);
      hi[a] = std::max(hi[a], path[i + a]);
    }
  }
  const float span[3] = {hi[0] - lo[0], hi[1] - lo[1], hi[2] - lo[2]};

    // Hysteresis state for the ground-plane axis choice (-1 = unset).
  static int chosen_up = -1;
  const bool gnss_enu = gio::isGnssMode(g_conf.mode);
  if (gnss_enu) {
        // GNSS poses are local ENU; ground plane is x-y.
    chosen_up = 2;
  } else {
    chosen_up = pickVerticalAxis(span, chosen_up);
  }
  const int up = chosen_up;
  const int a0 = (up == 0) ? 1 : 0;
  const int a1 = (up == 2) ? 1 : 2;
  const char name0 = "xyz"[a0], name1 = "xyz"[a1], nameup = "xyz"[up];

  char header[160];
  if (gnss_enu) {
    std::snprintf(header, sizeof(header),
                  "TRAJECTORY  ground plane, ENU metres  (x=east, y=north)");
  } else {
    std::snprintf(header, sizeof(header),
                  "TRAJECTORY  ground plane, metres  (world %c-%c; %c is the small axis)", name0,
                  name1, nameup);
  }
  drawText(x + 10, y + 8, header, 1.4f, 0.75f, 0.80f, 0.86f);

  const float minx = lo[a0], maxx = hi[a0], miny = lo[a1], maxy = hi[a1];
  const float margin = 28.0f;
  const float spanx = std::max(1.0f, maxx - minx);
  const float spany = std::max(1.0f, maxy - miny);
  const float scale = std::min((w - 2 * margin) / spanx, (h - 2 * margin - 24) / spany);
  const float ox = x + w * 0.5f - 0.5f * (minx + maxx) * scale;
    // Screen y grows downward, so flip for a north-up view.
  const float oy = y + 24 + (h - 24) * 0.5f + 0.5f * (miny + maxy) * scale;
  const auto map_x = [&](float v) { return ox + v * scale; };
  const auto map_y = [&](float v) { return oy - v * scale; };

    // Draw the accumulated LiDAR map and local cloud top-down under the path.
  const bool have_map = view.map_xyz && !view.map_xyz->empty() && view.map_intensity &&
                        view.map_intensity->size() == view.map_xyz->size() / 3;
  if (g_show_map && (have_map || !view.cloud_xyz.empty())) {
    beginClip(x, y + 20.0f, w, h - 20.0f);
    glPointSize(1.35f);
    glBegin(GL_POINTS);
        /// Map intensity colour ramp.
    if (have_map) {
      const std::vector<float>& map = *view.map_xyz;
      const std::vector<float>& tint = *view.map_intensity;
      const std::size_t stride = std::max<std::size_t>(1, tint.size() / 300000);
      for (std::size_t i = 0; i < tint.size(); i += stride) {
        float v = tint[i] / 70.0f;
        if (v < 0.0f) v = 0.0f;
        if (v > 1.0f) v = 1.0f;
        glColor3f(0.20f + 0.68f * v, 0.30f + 0.66f * v, 0.42f + 0.58f * v);
        glVertex2f(map_x(map[i * 3 + a0]), map_y(map[i * 3 + a1]));
      }
    }
        // Use the accumulated map when present; local cloud is the fallback.
    if (!have_map) {
      glPointSize(1.1f);
      for (std::size_t i = 0; i < view.cloud_intensity.size(); ++i) {
        float v = view.cloud_intensity[i] / 70.0f;
        if (v < 0.0f) v = 0.0f;
        if (v > 1.0f) v = 1.0f;
        glColor3f(0.20f + 0.68f * v, 0.30f + 0.66f * v, 0.42f + 0.58f * v);
        glVertex2f(map_x(view.cloud_xyz[i * 3 + a0]), map_y(view.cloud_xyz[i * 3 + a1]));
      }
    }
    glEnd();
    glPointSize(1.0f);
    endClip();
  }

  if (g_show_trajectory) {
    // Draw path decimated to at most 1200 segments.
  const std::size_t path_points = path.size() / 3;
  const std::size_t path_stride = std::max<std::size_t>(1, path_points / 1200);
  const auto path_vertex = [&](std::size_t k) {
    glVertex2f(map_x(path[k * 3 + a0]), map_y(path[k * 3 + a1]));
  };
  glColor3f(0.02f, 0.02f, 0.03f);
  glLineWidth(3.8f);
  glBegin(GL_LINE_STRIP);
  for (std::size_t k = 0; k < path_points; k += path_stride) {
    path_vertex(k);
  }
  if ((path_points - 1) % path_stride != 0) {
    path_vertex(path_points - 1);
  }
  glEnd();
  glColor3f(1.0f, 0.72f, 0.16f);
  glLineWidth(1.8f);
  glBegin(GL_LINE_STRIP);
  for (std::size_t k = 0; k < path_points; k += path_stride) {
    path_vertex(k);
  }
  if ((path_points - 1) % path_stride != 0) {
    path_vertex(path_points - 1);
  }
  glEnd();
  glLineWidth(1.0f);
    // Mark the trajectory start point.
  glColor3f(0.30f, 1.0f, 0.55f);
  glPointSize(7.5f);
  glBegin(GL_POINTS);
  glVertex2f(map_x(path[a0]), map_y(path[a1]));
  glEnd();
  glPointSize(1.0f);
  }  // g_show_trajectory
  char buffer[192];
  std::snprintf(buffer, sizeof(buffer),
                "span %.1f m %c, %.1f m %c   %zu pose(s)   %.2f px/m",
                maxx - minx, name0, maxy - miny, name1, path.size() / 3, scale);
  drawText(x + 10, y + h - 18, buffer, 1.4f, 0.62f, 0.68f, 0.75f);

    // Draw a labelled scale bar in metres.
  {
    const double target_px = 120.0;
    double metres = target_px / scale;
    const double decade = std::pow(10.0, std::floor(std::log10(metres)));
    metres = std::max(1.0, std::floor(metres / decade) * decade);
    const float bar_px = static_cast<float>(metres * scale);
    const float bx = x + w - 24.0f - bar_px;
    const float by = y + h - 40.0f;
    glColor3f(0.62f, 0.68f, 0.75f);
    glBegin(GL_LINES);
    glVertex2f(bx, by); glVertex2f(bx + bar_px, by);
    glVertex2f(bx, by - 5.0f); glVertex2f(bx, by + 5.0f);
    glVertex2f(bx + bar_px, by - 5.0f); glVertex2f(bx + bar_px, by + 5.0f);
    glEnd();
    std::snprintf(buffer, sizeof(buffer), "%.0f m", metres);
    drawText(bx + bar_px * 0.5f - textWidth(buffer, 1.4f) * 0.5f, by - 20.0f, buffer, 1.4f, 0.62f,
             0.68f, 0.75f);
  }
}

void drawFrame(float x, float y, float w, float h, const Shared& view, bool right) {
  fillRect(x, y, w, h, 0.09f, 0.10f, 0.13f);
  strokeRect(x, y, w, h, 0.26f, 0.29f, 0.34f);
  const cv::Mat* mat = right ? &view.frame_right_mat : &view.frame_mat;
  const std::vector<unsigned char>* fallback = right ? &view.frame_right : &view.frame;
  const int stored_w = right ? view.frame_w_right : view.frame_w;
  const int stored_h = right ? view.frame_h_right : view.frame_h;
  const std::uint64_t serial = right ? view.frame_right_serial : view.frame_serial;
  const std::vector<float>& kps = right ? view.keypoints_right : view.keypoints;
  char buffer[192];
  std::snprintf(buffer, sizeof(buffer), "CURRENT FRAME (%s)   %zu / %zu   t %.3f   %zu feature(s)",
                right ? "RIGHT" : "LEFT", view.frame_index + 1, view.frame_count, view.stamp,
                kps.size() / 2);
  drawText(x + 10, y + 8, buffer, 1.5f, 0.75f, 0.80f, 0.86f);
  const bool use_mat = !mat->empty();
  if (!use_mat && fallback->empty()) {
    drawText(x + 10, y + 30, right ? "no right frame yet" : "no left frame yet", 1.6f, 0.55f, 0.58f,
             0.62f);
    return;
  }
  const int frame_w = use_mat ? mat->cols : stored_w;
  const int frame_h = use_mat ? mat->rows : stored_h;
  const unsigned char* frame_pixels = use_mat ? mat->data : fallback->data();
  const float top = y + 28.0f;
  const float avail_w = w - 20.0f;
  const float avail_h = h - 40.0f;
  const float scale = std::min(avail_w / static_cast<float>(frame_w),
                               avail_h / static_cast<float>(frame_h));
  const float iw = frame_w * scale;
  const float ih = frame_h * scale;
  const float ix = x + (w - iw) * 0.5f;
  const float iy = top;

    // Upload the image as a nearest-filtered texture.
  struct CameraTexture {
    GLuint texture = 0;
    std::uint64_t serial = ~0ull;
    std::uint64_t generation = ~0ull;
    int width = 0;
    int height = 0;
  };
  static CameraTexture left_texture;
  static CameraTexture right_texture;
  CameraTexture& tex = right ? right_texture : left_texture;
  if (tex.texture == 0) {
    glGenTextures(1, &tex.texture);
  }
  glBindTexture(GL_TEXTURE_2D, tex.texture);
  if (serial != tex.serial || view.run_generation != tex.generation || frame_w != tex.width ||
      frame_h != tex.height) {
    glPixelStorei(GL_UNPACK_ALIGNMENT, 1);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, GL_NEAREST);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MAG_FILTER, GL_NEAREST);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_S, GL_CLAMP);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_T, GL_CLAMP);
    glTexImage2D(GL_TEXTURE_2D, 0, GL_LUMINANCE, frame_w, frame_h, 0, GL_LUMINANCE,
                 GL_UNSIGNED_BYTE, frame_pixels);
    tex.serial = serial;
    tex.generation = view.run_generation;
    tex.width = frame_w;
    tex.height = frame_h;
  }
  glEnable(GL_TEXTURE_2D);
  glColor3f(1.0f, 1.0f, 1.0f);
  glBegin(GL_QUADS);
  glTexCoord2f(0.0f, 0.0f); glVertex2f(ix, iy);
  glTexCoord2f(1.0f, 0.0f); glVertex2f(ix + iw, iy);
  glTexCoord2f(1.0f, 1.0f); glVertex2f(ix + iw, iy + ih);
  glTexCoord2f(0.0f, 1.0f); glVertex2f(ix, iy + ih);
  glEnd();
  glDisable(GL_TEXTURE_2D);

  glColor3f(0.20f, 1.0f, 0.45f);
  glLineWidth(1.0f);
  constexpr float kCross = 2.5f;
    // Draw a representative subset of camera keypoints.
  constexpr std::size_t kMaxOverlay = 300;
  const std::size_t kp_count = kps.size() / 2;
  const std::size_t stride = kp_count > kMaxOverlay ? (kp_count + kMaxOverlay - 1) / kMaxOverlay : 1;
  glBegin(GL_LINES);
  for (std::size_t i = 0; i + 1 < kps.size(); i += 2 * stride) {
    const float px = ix + kps[i] * scale;
    const float py = iy + kps[i + 1] * scale;
    glVertex2f(px - kCross, py - kCross);
    glVertex2f(px + kCross, py + kCross);
    glVertex2f(px - kCross, py + kCross);
    glVertex2f(px + kCross, py - kCross);
  }
  glEnd();
}

// ---- the LiDAR map ----
int g_window_height = 0;

/// Clip drawing to a panel rectangle.
void beginClip(float x, float y, float w, float h) {
  glEnable(GL_SCISSOR_TEST);
  glScissor(static_cast<GLint>(x), static_cast<GLint>(static_cast<float>(g_window_height) - (y + h)),
            static_cast<GLsizei>(std::max(0.0f, w)), static_cast<GLsizei>(std::max(0.0f, h)));
}

void endClip() { glDisable(GL_SCISSOR_TEST); }

/// Map intensity to colour using six ramp stops.
void intensityColor(float v, float* r, float* g, float* b) {
  struct Stop {
    float t, r, g, b;
  };
  static const Stop kStops[] = {
      {0.00f, 0.04f, 0.22f, 0.05f},  // dark green: the darkest returns
      {0.18f, 0.12f, 0.65f, 0.10f},  // vegetation
      {0.34f, 0.70f, 0.62f, 0.06f},  // grass / low returns
      {0.55f, 1.00f, 0.42f, 0.05f},  // asphalt / road surface
      {0.80f, 0.94f, 0.90f, 0.86f},  // buildings, metal
      {1.00f, 1.00f, 0.06f, 0.85f},  // retroreflective signs, plates
  };
  const int n = static_cast<int>(sizeof(kStops) / sizeof(kStops[0]));
  if (v <= kStops[0].t) {
    *r = kStops[0].r; *g = kStops[0].g; *b = kStops[0].b;
    return;
  }
  for (int i = 1; i < n; ++i) {
    if (v <= kStops[i].t) {
      const float u = (v - kStops[i - 1].t) / (kStops[i].t - kStops[i - 1].t);
      *r = kStops[i - 1].r + u * (kStops[i].r - kStops[i - 1].r);
      *g = kStops[i - 1].g + u * (kStops[i].g - kStops[i - 1].g);
      *b = kStops[i - 1].b + u * (kStops[i].b - kStops[i - 1].b);
      return;
    }
  }
  *r = kStops[n - 1].r; *g = kStops[n - 1].g; *b = kStops[n - 1].b;
}

void drawCheckbox(float x, float y, const char* label, bool checked) {
  fillRect(x, y, 12.0f, 12.0f, 0.16f, 0.18f, 0.22f);
  strokeRect(x, y, 12.0f, 12.0f, 0.45f, 0.50f, 0.58f);
  if (checked) {
    fillRect(x + 3.0f, y + 3.0f, 6.0f, 6.0f, 0.30f, 0.90f, 0.55f);
  }
  drawText(x + 20.0f, y, label, 1.4f, checked ? 0.85f : 0.55f, checked ? 0.90f : 0.58f,
           checked ? 0.94f : 0.62f);
}

int viewCheckboxAt(const Layout& layout, double mx, double my) {
  if (mx < 6.0 || mx > static_cast<double>(layout.panel) - 6.0) {
    return -1;
  }
  for (int i = 0; i < 4; ++i) {
    const double row_y = static_cast<double>(layout.view_y) + 18.0 + i * 18.0;
    if (my >= row_y - 2.0 && my < row_y + 16.0) {
      return i;
    }
  }
  return -1;
}

bool handleViewCheckbox(const Layout& layout, double mx, double my) {
  const int i = viewCheckboxAt(layout, mx, my);
  if (i < 0) {
    return false;
  }
  bool* flags[4] = {&g_show_trajectory, &g_show_map, &g_show_left, &g_show_right};
  *flags[i] = !*flags[i];
  return true;
}

void drawPanelStatic(float x, float y, float w, float h, const Layout& layout) {
  fillRect(x, y, w, h, 0.12f, 0.13f, 0.17f);
  strokeRect(x, y, w, h, 0.26f, 0.29f, 0.34f);
  drawText(x + 12, y + 10, "CONFIGURATION", 1.6f, 0.75f, 0.80f, 0.86f);

  float cursor = y + layout.list_top;
  for (std::size_t i = 0; i < g_confs.size(); ++i) {
    const bool selected = (static_cast<int>(i) == g_selected);
    if (selected) {
      fillRect(x + 6, cursor - 3, w - 12, 20, 0.20f, 0.34f, 0.52f);
    }
    std::string name = g_confs[i];
    const std::size_t slash = name.find_last_of("/\\");
    if (slash != std::string::npos) {
      name = name.substr(slash + 1);
    }
    drawText(x + 14, cursor + 2, name, 1.6f, selected ? 1.0f : 0.72f, selected ? 1.0f : 0.76f,
             selected ? 1.0f : 0.82f);
    cursor += layout.row;
  }
}

void drawPanelLive(float x, float y, float w, float h, const Layout& layout, const Shared& view) {
  float cursor = y + layout.run_y;
  const bool busy = view.running.load();
  fillRect(x + 6, cursor, layout.run_w, layout.button_h,
           busy ? 0.22f : 0.16f, busy ? 0.26f : 0.48f, busy ? 0.28f : 0.30f);
  drawText(x + 18, cursor + 10, "RUN", 2.0f, busy ? 0.5f : 0.95f, busy ? 0.5f : 0.98f,
           busy ? 0.5f : 0.95f);
  fillRect(x + layout.stop_x, cursor, layout.run_w, layout.button_h,
           busy ? 0.52f : 0.20f, busy ? 0.20f : 0.22f, busy ? 0.22f : 0.26f);
  drawText(x + layout.stop_x + 12, cursor + 10, "STOP", 1.8f, busy ? 1.0f : 0.45f,
           busy ? 0.72f : 0.48f, busy ? 0.68f : 0.52f);
  fillRect(x + layout.reload_x, cursor, layout.run_w, layout.button_h, 0.22f, 0.24f, 0.28f);
  drawText(x + layout.reload_x + 12, cursor + 10, "RELOAD", 1.6f, 0.85f, 0.88f, 0.92f);
  cursor += layout.button_h + 12.0f;

  char buffer[256];
  std::snprintf(buffer, sizeof(buffer), "mode      %s", gio::modeName(g_conf.mode));
  drawText(x + 12, cursor, buffer, 1.5f, 0.72f, 0.76f, 0.82f);
  cursor += 14.0f;
  const bool gnss_run = gio::isGnssMode(g_conf.mode);
  const bool lidar_run = gio::isLidarMode(g_conf.mode);
  std::snprintf(buffer, sizeof(buffer), "input     %s",
                gnss_run ? "none" : (lidar_run ? "LiDAR" : "images"));
  drawText(x + 12, cursor, buffer, 1.5f, 0.72f, 0.76f, 0.82f);
  cursor += 14.0f;
  const bool inertial =
      gio::isInertialMode(g_conf.mode) && g_conf.imu_source != gio::ImuSource::kNone;
  std::snprintf(buffer, sizeof(buffer), "inertial  %s",
                inertial ? (g_conf.imu_source == gio::ImuSource::kBag ? "bag" : "file") : "none");
  drawText(x + 12, cursor, buffer, 1.5f, 0.72f, 0.76f, 0.82f);
  cursor += 14.0f;
  const std::size_t shown_frame =
      std::min(view.frame_count, view.frame_index + (busy ? 1u : 0u));
  std::snprintf(buffer, sizeof(buffer), "frames    %zu / %zu", shown_frame, view.frame_count);
  drawText(x + 12, cursor, buffer, 1.5f, 0.72f, 0.76f, 0.82f);
  cursor += 14.0f;
  const std::size_t shown_poses =
      std::max(view.final_xy.size() / 3, view.trajectory.size() / 3);
  std::snprintf(buffer, sizeof(buffer), "poses     %zu", shown_poses);
  drawText(x + 12, cursor, buffer, 1.5f, 0.72f, 0.76f, 0.82f);
  cursor += 14.0f;
  std::snprintf(buffer, sizeof(buffer), "solution  sol/%s.txt", "");
  drawText(x + 12, cursor, buffer, 1.4f, 0.55f, 0.58f, 0.62f);

  const float vy = y + layout.view_y;
  drawText(x + 12, vy, "VIEW", 1.4f, 0.55f, 0.58f, 0.62f);
  drawCheckbox(x + 12, vy + 18.0f, "TRAJECTORY", g_show_trajectory);
  drawCheckbox(x + 12, vy + 36.0f, "LIDAR MAP", g_show_map);
  if (!gnss_run) {
    drawCheckbox(x + 12, vy + 54.0f, "LEFT CAMERA", g_show_left);
    drawCheckbox(x + 12, vy + 72.0f, "RIGHT CAMERA", g_show_right);
  }
}

// Cache the static configuration panel in a texture.
GLuint g_panel_texture = 0;
int g_panel_tex_w = 0;
int g_panel_tex_h = 0;
bool g_panel_cache_valid = false;
int g_panel_cache_selected = -1;
std::size_t g_panel_cache_confs = 0;
int g_panel_cache_height = 0;
int g_panel_cache_width = 0;

void copyPanelTexture(int w, int h) {
  if (w <= 0 || h <= 0) {
    return;
  }
  if (g_panel_texture == 0) {
    glGenTextures(1, &g_panel_texture);
  }
  glBindTexture(GL_TEXTURE_2D, g_panel_texture);
  glPixelStorei(GL_UNPACK_ALIGNMENT, 1);
  glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, GL_NEAREST);
  glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MAG_FILTER, GL_NEAREST);
  glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_S, GL_CLAMP);
  glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_T, GL_CLAMP);
  if (w != g_panel_tex_w || h != g_panel_tex_h) {
    glCopyTexImage2D(GL_TEXTURE_2D, 0, GL_RGB, 0, 0, w, h, 0);
    g_panel_tex_w = w;
    g_panel_tex_h = h;
  } else {
    glCopyTexSubImage2D(GL_TEXTURE_2D, 0, 0, 0, 0, 0, w, h);
  }
  glBindTexture(GL_TEXTURE_2D, 0);
}

void drawPanelCached(float w, float h) {
  if (g_panel_texture == 0 || !g_panel_cache_valid) {
    return;
  }
  glEnable(GL_TEXTURE_2D);
  glBindTexture(GL_TEXTURE_2D, g_panel_texture);
  glColor3f(1.0f, 1.0f, 1.0f);
    // Flip v for the top-left-origin ortho projection.
  glBegin(GL_QUADS);
  glTexCoord2f(0.0f, 1.0f); glVertex2f(0.0f, 0.0f);
  glTexCoord2f(1.0f, 1.0f); glVertex2f(w, 0.0f);
  glTexCoord2f(1.0f, 0.0f); glVertex2f(w, h);
  glTexCoord2f(0.0f, 0.0f); glVertex2f(0.0f, h);
  glEnd();
  glBindTexture(GL_TEXTURE_2D, 0);
  glDisable(GL_TEXTURE_2D);
}

}  // namespace

int main(int argc, char** argv) {
#ifdef _WIN32
    // Configure the LLVM OpenMP runtime for passive workers.
  _putenv_s("OMP_WAIT_POLICY", "PASSIVE");
  _putenv_s("KMP_BLOCKTIME", "0");
#endif
  const std::string root = gio::repoRootFrom(gio::executablePath());
  scanConfs(root);
  if (g_confs.empty()) {
    std::fprintf(stderr, "[E] no .conf files under %s/conf\n", root.c_str());
    return 1;
  }
  {
    std::string error;
    if (!gio::loadConf(g_confs[0], &g_conf, &error)) {
      std::fprintf(stderr, "[E] %s: %s\n", g_confs[0].c_str(), error.c_str());
      return 1;
    }
  }

    // `--snapshot`: render for N seconds and save the framebuffer as PPM.
  std::string snapshot_conf;
  std::string snapshot_out;
  double snapshot_seconds = 0.0;
  for (int i = 1; i < argc; ++i) {
    if (std::strcmp(argv[i], "--snapshot") == 0 && i + 1 < argc) {
      snapshot_conf = argv[++i];
    } else if (std::strcmp(argv[i], "--seconds") == 0 && i + 1 < argc) {
      snapshot_seconds = std::atof(argv[++i]);
    } else if (std::strcmp(argv[i], "--out") == 0 && i + 1 < argc) {
      snapshot_out = argv[++i];
    }
  }
  const bool snapshot = !snapshot_conf.empty();
  if (snapshot) {
    std::string error;
    if (!gio::loadConf(snapshot_conf, &g_conf, &error)) {
      std::fprintf(stderr, "[E] %s: %s\n", snapshot_conf.c_str(), error.c_str());
      return 1;
    }
    if (snapshot_out.empty()) {
      snapshot_out = "snapshot.ppm";
    }
    if (snapshot_seconds <= 0.0) {
      snapshot_seconds = 20.0;
    }
        // Snapshot runs use the same end stamp for mapping and estimation.
    g_conf.duration = snapshot_seconds;
    const auto base = [](const std::string& path) {
      const std::size_t slash = path.find_last_of("/\\");
      return slash == std::string::npos ? path : path.substr(slash + 1);
    };
    const std::string wanted = base(snapshot_conf);
    for (std::size_t i = 0; i < g_confs.size(); ++i) {
      if (base(g_confs[i]) == wanted) {
        g_selected = static_cast<int>(i);
      }
    }
  }

    // `--self-test`: click each control at its centre and print results.
  for (int i = 1; i < argc; ++i) {
    if (std::strcmp(argv[i], "--self-test") != 0) {
      continue;
    }
    Layout layout;
        // Window width used by the self-test.
    applyPanelWidth(&layout, 1440);
    std::printf("self-test: %zu configuration(s), panel %.0f px wide\n", g_confs.size(), layout.panel);
    std::printf("  list rows      y %.1f .. %.1f, row height %.1f\n", layout.list_top,
                layout.list_top + layout.row * static_cast<float>(g_confs.size()), layout.row);
    std::printf("  RUN button     x %.1f .. %.1f   y %.1f .. %.1f\n", 6.0, 6.0 + layout.run_w,
                layout.run_y, layout.run_y + layout.button_h);
    std::printf("  STOP button    x %.1f .. %.1f   y %.1f .. %.1f\n", layout.stop_x,
                layout.stop_x + layout.run_w, layout.run_y, layout.run_y + layout.button_h);
    std::printf("  RELOAD button  x %.1f .. %.1f   y %.1f .. %.1f\n", layout.reload_x,
                layout.reload_x + layout.run_w, layout.run_y, layout.run_y + layout.button_h);
    int failures = 0;
    for (std::size_t i = 0; i < g_confs.size(); ++i) {
      const double centre_y = layout.list_top + layout.row * static_cast<double>(i) + layout.row * 0.5;
      const int hit = layout.rowAt(centre_y);
      const bool ok = hit == static_cast<int>(i);
      if (!ok) {
        ++failures;
      }
      std::printf("  %s row %zu at its centre y %.1f selects row %d\n", ok ? "PASS" : "FAIL", i, centre_y,
                  hit);
    }
    {
      const double cx = 6.0 + layout.run_w * 0.5;
      const double cy = layout.run_y + layout.button_h * 0.5;
      const bool ok = layout.onRun(cx, cy) && !layout.onReload(cx, cy) && layout.rowAt(cy) < 0;
      if (!ok) {
        ++failures;
      }
      std::printf("  %s RUN centre (%.1f, %.1f) hits RUN and nothing else\n", ok ? "PASS" : "FAIL", cx,
                  cy);
    }
    {
      const double cx = layout.stop_x + layout.run_w * 0.5;
      const double cy = layout.run_y + layout.button_h * 0.5;
      const bool ok = layout.onStop(cx, cy) && !layout.onRun(cx, cy) && !layout.onReload(cx, cy) &&
                      layout.rowAt(cy) < 0;
      if (!ok) {
        ++failures;
      }
      std::printf("  %s STOP centre (%.1f, %.1f) hits STOP and nothing else\n", ok ? "PASS" : "FAIL", cx,
                  cy);
    }
    {
      const double cx = layout.reload_x + layout.run_w * 0.5;
      const double cy = layout.run_y + layout.button_h * 0.5;
      const bool ok = layout.onReload(cx, cy) && !layout.onRun(cx, cy) && !layout.onStop(cx, cy) &&
                      layout.rowAt(cy) < 0;
      if (!ok) {
        ++failures;
      }
      std::printf("  %s RELOAD centre (%.1f, %.1f) hits RELOAD and nothing else\n", ok ? "PASS" : "FAIL",
                  cx, cy);
    }
        // Point meant to hit nothing.
    {
      const bool ok = !layout.onRun(layout.panel - 2.0, layout.run_y + 1.0);
      if (!ok) {
        ++failures;
      }
      std::printf("  %s the panel's right edge is not a button\n", ok ? "PASS" : "FAIL");
    }
        // Test the ground-plane choice with sample span triples.
    {
      const float visual[3] = {497.73f, 25.80f, 354.69f};      // stereo: y is the smallest span
      const float inertial[3] = {489.80f, 351.23f, 4.26f};     // stereo-inertial: z is the smallest span
      const int up_visual = pickVerticalAxis(visual, -1);
      const int up_inertial = pickVerticalAxis(inertial, -1);
      const bool ok = (up_visual == 1) && (up_inertial == 2);
      if (!ok) {
        ++failures;
      }
      std::printf("  %s ground plane: visual map picks %c (want y), inertial map picks %c (want z)\n",
                  ok ? "PASS" : "FAIL", "xyz"[up_visual], "xyz"[up_inertial]);
    }
        // Test that noise does not revise the axis choice.
    {
      const float noise[3] = {3.0f, 3.1f, 2.9f};
      const bool ok = pickVerticalAxis(noise, 1) == 1;
      if (!ok) {
        ++failures;
      }
      std::printf("  %s ground plane: an undecided span keeps the previous choice\n", ok ? "PASS" : "FAIL");
    }
    std::printf("self-test: %d failure(s)\n", failures);
    return failures == 0 ? 0 : 1;
  }

    // `--run-test`: run a configuration through the worker thread without a window.
  for (int i = 1; i < argc; ++i) {
    if (std::strcmp(argv[i], "--run-test") != 0) {
      continue;
    }
    std::string conf_path;
    double seconds = 3.0;
    double stop_after = 0.0;
    for (int k = i + 1; k < argc; ++k) {
      if (std::strcmp(argv[k], "--duration") == 0 && k + 1 < argc) {
        seconds = std::atof(argv[++k]);
      } else if (std::strcmp(argv[k], "--stop-after") == 0 && k + 1 < argc) {
        stop_after = std::atof(argv[++k]);
      } else if (conf_path.empty()) {
        conf_path = argv[k];
      }
    }
    if (conf_path.empty()) {
      std::fprintf(stderr, "[E] --run-test needs a configuration file\n");
      return 2;
    }
    gio::Conf conf;
    std::string error;
    if (!gio::loadConf(conf_path, &conf, &error)) {
      std::fprintf(stderr, "[E] %s: %s\n", conf_path.c_str(), error.c_str());
      return 2;
    }
    conf.duration = seconds;
        // Load global configuration before the headless progress callback runs.
    g_conf = conf;
    std::printf("run-test: %s (%s) for %.1f s\n", conf_path.c_str(), gio::modeName(conf.mode), seconds);
    std::printf("run-test: building the ORB extractor (%d features, %.2f scale, %d levels)\n",
                conf.features, static_cast<double>(conf.scale_factor), conf.levels);
    std::fflush(stdout);
    g_extractor.reset(new ORB_SLAM3::ORBextractor(conf.features, conf.scale_factor, conf.levels,
                                                 conf.ini_th_fast, conf.min_th_fast));
    std::printf("run-test: extracting features from one frame before anything else runs\n");
    std::fflush(stdout);
    {
            // Run the extractor on the configuration's first image.
      std::vector<gio::FrameRef> frames;
      std::string frame_error;
      if (gio::collectFrames(conf, &frames, &frame_error) && !frames.empty()) {
        cv::Mat image;
        if (gio::readFrame(conf, frames.front(), &image, &frame_error)) {
          std::vector<cv::KeyPoint> keypoints;
          cv::Mat descriptors;
                    // Two elements required: ORBextractor indexes both lapping-area entries.
      std::vector<int> lapping = {0, 0};
          (*g_extractor)(image, cv::Mat(), keypoints, descriptors, lapping);
          std::printf("run-test: %zu keypoint(s) from %dx%d\n", keypoints.size(), image.cols,
                      image.rows);
        } else {
          std::printf("run-test: cannot read the first frame: %s\n", frame_error.c_str());
        }
      } else {
        std::printf("run-test: cannot list frames: %s\n", frame_error.c_str());
      }
      std::fflush(stdout);
    }
    std::printf("run-test: running through the worker and the progress callback\n");
    std::fflush(stdout);
    g_shared.running = true;
    g_shared.stop_requested = false;
        // `--stop-after`: raise the stop flag from another thread.
    std::thread stopper;
    if (stop_after > 0.0) {
      std::printf("run-test: STOP will be raised after %.1f s\n", stop_after);
      std::fflush(stdout);
      stopper = std::thread([stop_after]() {
        std::this_thread::sleep_for(std::chrono::duration<double>(stop_after));
        g_shared.stop_requested = true;
      });
    }
    workerMain(conf, root);
    if (stopper.joinable()) {
      stopper.join();
    }
    std::printf("run-test: finished, %zu pose(s), %zu frame(s) shown%s\n",
                g_shared.result.poses, g_shared.frame_index + 1,
                g_shared.result.cancelled ? " (stopped on request)" : "");
    std::printf("run-test: %s\n", g_shared.status.c_str());
    return g_shared.result.ok ? 0 : 1;
  }

  if (glfwInit() != GLFW_TRUE) {
    std::fprintf(stderr, "[E] glfwInit failed\n");
    return 1;
  }
  if (snapshot) {
    glfwWindowHint(GLFW_VISIBLE, GLFW_FALSE);
  }
  GLFWwindow* window = glfwCreateWindow(1440, 900, "GIO_GVIL -- visual, inertial and LiDAR odometry", nullptr, nullptr);
  if (window == nullptr) {
    std::fprintf(stderr, "[E] cannot create the window\n");
    glfwTerminate();
    return 1;
  }
  glfwMakeContextCurrent(window);
  glfwSwapInterval(1);
  std::printf("[I] GL_VERSION %s\n", reinterpret_cast<const char*>(glGetString(GL_VERSION)));

  double snapshot_start = 0.0;
  bool snapshot_run_started = false;
  bool snapshot_written = false;
  if (snapshot) {
    {
      std::lock_guard<std::mutex> lock(g_shared.mutex);
      g_shared.trajectory.clear();
      g_shared.final_xy.clear();
      resetTrajectoryFrame();
      g_shared.frame.clear();
      g_shared.keypoints.clear();
      g_shared.cloud_xyz.clear();
      g_shared.cloud_intensity.clear();
      g_shared.map_xyz.reset();
      g_shared.map_intensity.reset();
      g_shared.map_build_xyz.clear();
      g_shared.map_build_intensity.clear();
      g_shared.map_keys.clear();
      g_shared.map_cell = 0.25;
      g_shared.cloud_generation_seen = 0;
      g_shared.map_snapshots = 0;
      g_shared.frame_index = 0;
      g_shared.frame_count = 0;
      g_shared.status = "running";
    }
    g_extractor.reset(new ORB_SLAM3::ORBextractor(g_conf.features, g_conf.scale_factor, g_conf.levels,
                                                  g_conf.ini_th_fast, g_conf.min_th_fast));
    g_shared.stop_requested = false;
    g_shared.running = true;
    g_worker = std::thread(workerMain, g_conf, root);
    snapshot_start = glfwGetTime();
    std::printf("[I] snapshot: running %s for %.1f s\n", g_conf.path.c_str(), snapshot_seconds);
    std::fflush(stdout);
  }

  while (glfwWindowShouldClose(window) == 0) {
    int width = 0;
    int height = 0;
    glfwGetFramebufferSize(window, &width, &height);
    glViewport(0, 0, width, height);
    glMatrixMode(GL_PROJECTION);
    glLoadIdentity();
    glOrtho(0.0, width, height, 0.0, -1.0, 1.0);
    glMatrixMode(GL_MODELVIEW);
    glLoadIdentity();
    glDisable(GL_DEPTH_TEST);
    glClearColor(0.07f, 0.08f, 0.10f, 1.0f);
    glClear(GL_COLOR_BUFFER_BIT);
    g_window_height = height;

    Layout layout;
    applyPanelWidth(&layout, width);
        // Copy published worker state once under the lock.
    Shared view;
    {
      std::lock_guard<std::mutex> lock(g_shared.mutex);
            // Copy only the data this frame draws.
      if (g_show_trajectory) {
        view.trajectory = g_shared.trajectory;
        view.final_xy = g_shared.final_xy;
      }
      if (g_show_left) {
        view.frame = g_shared.frame;
        view.frame_mat = g_shared.frame_mat;
        view.frame_w = g_shared.frame_w;
        view.frame_h = g_shared.frame_h;
        view.frame_serial = g_shared.frame_serial;
        view.keypoints = g_shared.keypoints;
      }
      if (g_show_right) {
        view.frame_right = g_shared.frame_right;
        view.frame_right_mat = g_shared.frame_right_mat;
        view.frame_w_right = g_shared.frame_w_right;
        view.frame_h_right = g_shared.frame_h_right;
        view.frame_right_serial = g_shared.frame_right_serial;
        view.keypoints_right = g_shared.keypoints_right;
      }
      view.run_generation = g_shared.run_generation;
      const bool have_map_snapshot = g_shared.map_xyz && !g_shared.map_xyz->empty();
      if (g_show_map && !have_map_snapshot) {
        view.cloud_xyz = g_shared.cloud_xyz;
        view.cloud_intensity = g_shared.cloud_intensity;
      }
      if (g_show_map) {
        view.map_xyz = g_shared.map_xyz;
        view.map_intensity = g_shared.map_intensity;
      }
      view.frame_index = g_shared.frame_index;
      view.frame_count = g_shared.frame_count;
      view.stamp = g_shared.stamp;
      view.status = g_shared.status;
    }
    view.running = g_shared.running.load();

        // Layout: trajectory fills width for LiDAR/GNSS; images on right for visual modes.
    const bool lidar_run = (g_conf.mode == gio::Mode::kLidar || g_conf.mode == gio::Mode::kLidarInertial);
        // GNSS routes have no image; LVI keeps the two camera columns.
    const bool gnss_visual = g_conf.mode == gio::Mode::kGnssInertialEpipolar ||
                             g_conf.mode == gio::Mode::kGnssInertialLidarEpipolar;
    const bool no_image_run = lidar_run || (gio::isGnssMode(g_conf.mode) && !gnss_visual);
    const int cam_count = no_image_run ? 0 : (g_show_left ? 1 : 0) + (g_show_right ? 1 : 0);
    float image_col_w = 0.0f;
    float max_col_w = 0.0f;
    float map_left = 0.0f;
    const auto computeImageColumn = [&]() {
      image_col_w = 0.0f;
      max_col_w = 0.0f;
      if (cam_count > 0) {
        const float camera_h = static_cast<float>(height) / static_cast<float>(cam_count);
        const float aspect = (view.frame_w > 0 && view.frame_h > 0)
                                 ? static_cast<float>(view.frame_w) / static_cast<float>(view.frame_h)
                                 : 4.0f / 3.0f;
        image_col_w = (camera_h - 40.0f) * aspect + 20.0f;
        max_col_w = std::max(240.0f, static_cast<float>(width) - layout.panel - 380.0f);
        if (g_image_col_override > 0.0f) {
          image_col_w = g_image_col_override;
        }
        image_col_w = std::min(std::max(image_col_w, 240.0f), max_col_w);
      }
      map_left = static_cast<float>(width) - image_col_w;
    };
    computeImageColumn();

        // Mouse press edge detection.
    double mx = 0.0;
    double my = 0.0;
    glfwGetCursorPos(window, &mx, &my);
    const bool mouse_down = glfwGetMouseButton(window, GLFW_MOUSE_BUTTON_LEFT) == GLFW_PRESS;
    const bool clicked = mouse_down && !g_mouse_was_down;
    g_mouse_was_down = mouse_down;

        // Left divider adjusts configuration panel width.
    bool hovering_panel_splitter = false;
    bool panel_splitter_consumed = false;
    {
      const double distance = std::fabs(mx - static_cast<double>(layout.panel));
      hovering_panel_splitter = mx >= 0.0 && distance <= 6.0;
      if (clicked && hovering_panel_splitter) {
        g_panel_splitter_dragging = true;
        panel_splitter_consumed = true;
      }
      if (g_panel_splitter_dragging && mouse_down) {
        const float max_panel = std::max(
            Layout::kPanelMin,
            std::min(Layout::kPanelMax,
                     (cam_count > 0 ? static_cast<float>(width) - 620.0f
                                    : static_cast<float>(width) - 380.0f)));
        g_panel_width_override =
            std::min(std::max(static_cast<float>(mx), Layout::kPanelMin), max_panel);
        applyPanelWidth(&layout, width);
        computeImageColumn();
        hovering_panel_splitter = true;
        panel_splitter_consumed = true;
      }
      if (!mouse_down) {
        g_panel_splitter_dragging = false;
      }
    }

        // Image splitter drag: press within 6 px starts a resize.
    bool hovering_splitter = false;
    if (cam_count > 0 && !panel_splitter_consumed && mx >= static_cast<double>(layout.panel)) {
      const double distance = std::fabs(mx - static_cast<double>(map_left));
      hovering_splitter = distance <= 6.0;
      if (clicked && hovering_splitter) {
        g_splitter_dragging = true;
      }
      if (g_splitter_dragging && mouse_down) {
        g_image_col_override =
            std::min(std::max(static_cast<float>(width) - static_cast<float>(mx), 240.0f), max_col_w);
        image_col_w = g_image_col_override;
        map_left = static_cast<float>(width) - image_col_w;
        hovering_splitter = true;
      }
      if (!mouse_down) {
        g_splitter_dragging = false;
      }
    }

    const bool panel_cache_dirty = !g_panel_cache_valid ||
        height != g_panel_cache_height || g_selected != g_panel_cache_selected ||
        g_confs.size() != g_panel_cache_confs ||
        static_cast<int>(layout.panel) != g_panel_cache_width;
    if (panel_cache_dirty) {
      drawPanelStatic(0.0f, 0.0f, layout.panel, static_cast<float>(height), layout);
      copyPanelTexture(static_cast<int>(layout.panel), height);
      g_panel_cache_valid = true;
      g_panel_cache_selected = g_selected;
      g_panel_cache_confs = g_confs.size();
      g_panel_cache_height = height;
      g_panel_cache_width = static_cast<int>(layout.panel);
    }
    drawPanelCached(layout.panel, static_cast<float>(height));
    drawPanelLive(0.0f, 0.0f, layout.panel, static_cast<float>(height), layout, view);
    drawTrajectory(layout.panel, 0, static_cast<float>(width) - layout.panel - image_col_w,
                   static_cast<float>(height), view);
        // The left divider handle.
    {
      const float brightness = (g_panel_splitter_dragging || hovering_panel_splitter) ? 0.95f : 0.42f;
      fillRect(layout.panel - 1.5f, 0.0f, 3.0f, static_cast<float>(height), brightness,
               brightness * 0.85f, brightness * 0.55f);
    }
    if (cam_count > 0) {
      const float camera_h = static_cast<float>(height) / static_cast<float>(cam_count);
      if (cam_count == 2) {
        drawFrame(map_left, 0.0f, image_col_w, camera_h, view, false);
        drawFrame(map_left, camera_h, image_col_w, static_cast<float>(height) - camera_h, view, true);
      } else if (g_show_left) {
        drawFrame(map_left, 0.0f, image_col_w, static_cast<float>(height), view, false);
      } else {
        drawFrame(map_left, 0.0f, image_col_w, static_cast<float>(height), view, true);
      }
            // The image splitter handle.
      const float brightness = (g_splitter_dragging || hovering_splitter) ? 0.95f : 0.42f;
      fillRect(map_left - 1.5f, 0.0f, 3.0f, static_cast<float>(height), brightness, brightness * 0.85f,
               brightness * 0.55f);
    }
    (void)layout.image_w;

    if (clicked && !panel_splitter_consumed && mx >= 0.0 && mx < layout.panel) {
      {
        const int index = layout.rowAt(my);
        if (index >= 0 && index != g_selected) {
          g_selected = index;
          std::string error;
          if (!gio::loadConf(g_confs[g_selected], &g_conf, &error)) {
            std::fprintf(stderr, "[E] %s: %s\n", g_confs[g_selected].c_str(), error.c_str());
          } else {
            std::printf("[I] loaded %s (%s)\n", g_conf.path.c_str(), gio::modeName(g_conf.mode));
          }
        } else if (layout.onRun(mx, my)) {
          {
            if (g_worker.joinable()) {
              g_worker.join();
            }
                        // Fresh run state and extractor for the selected configuration.
            {
              std::lock_guard<std::mutex> lock(g_shared.mutex);
              g_shared.trajectory.clear();
              g_shared.final_xy.clear();
              resetTrajectoryFrame();
              g_shared.frame.clear();
              g_shared.keypoints.clear();
              g_shared.cloud_xyz.clear();
              g_shared.cloud_intensity.clear();
              g_shared.map_xyz.reset();
              g_shared.map_intensity.reset();
              g_shared.map_build_xyz.clear();
              g_shared.map_build_intensity.clear();
              g_shared.map_keys.clear();
              g_shared.map_cell = 0.25;
              g_shared.cloud_generation_seen = 0;
              g_shared.map_snapshots = 0;
              g_shared.frame_index = 0;
              g_shared.frame_count = 0;
              g_shared.status = "running";
            }
            g_extractor.reset(new ORB_SLAM3::ORBextractor(g_conf.features, g_conf.scale_factor, g_conf.levels,
                                               g_conf.ini_th_fast, g_conf.min_th_fast));
                        // Clear the stop flag before starting a run.
            g_shared.stop_requested = false;
            g_shared.running = true;
            g_worker = std::thread(workerMain, g_conf, root);
            std::printf("[I] running %s (%s)\n", g_conf.path.c_str(), gio::modeName(g_conf.mode));
            std::fflush(stdout);
          }
        } else if (layout.onStop(mx, my)) {
                    // Stop is non-blocking; the worker finishes and writes its poses.
          if (g_shared.running.load() && !g_shared.stop_requested.load()) {
            g_shared.stop_requested = true;
            std::lock_guard<std::mutex> lock(g_shared.mutex);
            g_shared.status = "stopping";
            std::printf("[I] stop requested\n");
            std::fflush(stdout);
          }
        } else if (handleViewCheckbox(layout, mx, my)) {
                    // Redraw layout using the new visualization flags.
        } else if (layout.onReload(mx, my) && !view.running.load()) {
                    // RELOAD reloads the configuration and existing trajectory from disk.
          std::string error;
          if (!gio::loadConf(g_confs[g_selected], &g_conf, &error)) {
            std::fprintf(stderr, "[E] %s: %s\n", g_confs[g_selected].c_str(), error.c_str());
          } else {
            std::lock_guard<std::mutex> lock(g_shared.mutex);
            g_shared.trajectory.clear();
            g_shared.final_xy.clear();
            resetTrajectoryFrame();
            std::vector<std::string> lines;
            std::string read_error;
            if (gio::readLines(g_conf.resolvedSolution(root), &lines, &read_error)) {
              for (const std::string& line : lines) {
                double t = 0.0, x = 0.0, y = 0.0, z = 0.0;
                if (std::sscanf(line.c_str(), "%lf %lf %lf %lf", &t, &x, &y, &z) == 4) {
                  appendTrajectoryPoint(&g_shared.final_xy, x, y, z);
                }
              }
            }
            g_shared.status = g_shared.final_xy.empty()
                                  ? std::string("no trajectory on disk for this configuration")
                                  : ("loaded " + std::to_string(g_shared.final_xy.size() / 3) + " pose(s)");
            std::printf("[I] reloaded %s: %zu pose(s)\n", g_conf.resolvedSolution(root).c_str(),
                        g_shared.final_xy.size() / 3);
            std::fflush(stdout);
          }
        }
                // Click outside RUN is a no-op.
        paceUiFrame();
        glfwPollEvents();
        glfwSwapBuffers(window);
        continue;
      }
    }

    if (view.status == "running") {
      drawText(layout.panel + 10, height - 36.0f, "running...", 1.5f, 0.90f, 0.85f, 0.40f);
    } else if (!view.status.empty()) {
      drawText(layout.panel + 10, height - 36.0f, view.status, 1.5f, 0.70f, 0.85f, 0.70f);
    }
    if (snapshot && !snapshot_run_started) {
      std::lock_guard<std::mutex> lock(g_shared.mutex);
      if (!g_shared.trajectory.empty()) {
        snapshot_run_started = true;
        snapshot_start = glfwGetTime();
      }
    }
    if (snapshot && snapshot_run_started && !snapshot_written &&
        glfwGetTime() - snapshot_start >= snapshot_seconds) {
            // Read the drawn framebuffer and write a PPM file.
      glFinish();
      std::vector<unsigned char> pixels(static_cast<std::size_t>(width) * static_cast<std::size_t>(height) * 3);
      glPixelStorei(GL_PACK_ALIGNMENT, 1);
      glReadPixels(0, 0, width, height, GL_RGB, GL_UNSIGNED_BYTE, pixels.data());
      if (FILE* file = std::fopen(snapshot_out.c_str(), "wb")) {
        std::fprintf(file, "P6\n%d %d\n255\n", width, height);
        for (int row = height - 1; row >= 0; --row) {
          std::fwrite(&pixels[static_cast<std::size_t>(row) * static_cast<std::size_t>(width) * 3], 1,
                      static_cast<std::size_t>(width) * 3, file);
        }
        std::fclose(file);
      }
      std::printf("[I] snapshot: wrote %s (%dx%d), %zu cloud point(s), %zu pose(s)\n", snapshot_out.c_str(),
                  width, height, view.cloud_xyz.size() / 3,
                  view.final_xy.size() / 3 + view.trajectory.size() / 3);
      std::fflush(stdout);
      snapshot_written = true;
      g_shared.stop_requested = true;  // do not make join() wait for the whole sequence
      glfwSetWindowShouldClose(window, 1);
    }
    paceUiFrame();
    glfwSwapBuffers(window);
    glfwPollEvents();
  }

  if (g_worker.joinable()) {
    g_worker.join();
  }
  glfwDestroyWindow(window);
  glfwTerminate();
  return 0;
}
