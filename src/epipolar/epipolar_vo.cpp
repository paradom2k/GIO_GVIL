#include "epipolar/epipolar_vo.h"

#include <Eigen/Eigenvalues>
#include <Eigen/Geometry>
#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <chrono>
#include <cstdio>
#include <opencv2/calib3d.hpp>
#include <opencv2/features2d.hpp>
#include <opencv2/imgproc.hpp>
#include <opencv2/video/tracking.hpp>

namespace gio {
namespace {

constexpr double kPi = 3.14159265358979323846;

Eigen::Matrix3d skew(const Eigen::Vector3d& v) {
  Eigen::Matrix3d m;
  m << 0.0, -v.z(), v.y(), v.z(), 0.0, -v.x(), -v.y(), v.x(), 0.0;
  return m;
}

Eigen::Matrix3d expSO3(const Eigen::Vector3d& w) {
  const double angle = w.norm();
  if (angle < 1e-12) {
    return Eigen::Matrix3d::Identity();
  }
  return Eigen::AngleAxisd(angle, w / angle).toRotationMatrix();
}

Eigen::Vector3d logSO3(const Eigen::Matrix3d& R) {
  const Eigen::AngleAxisd aa(R);
  return aa.angle() * aa.axis();
}

double tukeyWeight(double r, double c) {
  const double u = r / c;
  if (std::fabs(u) >= 1.0) {
    return 0.0;
  }
  const double v = 1.0 - u * u;
  return v * v;
}

double tukeyCost(double r, double c) {
  const double u = r / c;
  if (std::fabs(u) >= 1.0) {
    return c * c / 6.0;
  }
  const double v = 1.0 - u * u;
  return c * c / 6.0 * (1.0 - v * v * v);
}

/// Best NCC score and sub-pixel x in a horizontal band; false if the band leaves the image.
bool bandMatch(const cv::Mat& image, const cv::Mat& patch, int row, int x_low, int x_high, int half,
               double min_score, double margin, double* best_x, double* best_score) {
  x_low = std::max(x_low, half);
  x_high = std::min(x_high, image.cols - 1 - half);
  if (x_high - x_low < 2 || row - half < 0 || row + half >= image.rows) {
    return false;
  }
  const int width = x_high - x_low + 1;
  cv::Mat band = image(cv::Rect(x_low - half, row - half, width + 2 * half, 2 * half + 1));
  cv::Mat scores;
  cv::matchTemplate(band, patch, scores, cv::TM_CCOEFF_NORMED);
  if (scores.cols != width) {
    return false;
  }
  int best = 0;
  double best_v = -2.0;
  const float* row_scores = scores.ptr<float>(0);
  for (int i = 0; i < width; ++i) {
    if (row_scores[i] > best_v) {
      best_v = row_scores[i];
      best = i;
    }
  }
  if (best_v < min_score) {
    return false;
  }
  double second = -2.0;
  for (int i = 0; i < width; ++i) {
    if (std::abs(i - best) >= 4 && row_scores[i] > second) {
      second = row_scores[i];
    }
  }
  if (second > -1.5 && best_v - second < margin) {
    return false;
  }
  double offset = 0.0;
  if (best > 0 && best + 1 < width) {
    const double a = row_scores[best - 1];
    const double b = row_scores[best];
    const double c = row_scores[best + 1];
    const double denom = a - 2.0 * b + c;
    if (std::fabs(denom) > 1e-9) {
      offset = 0.5 * (a - c) / denom;
      offset = std::max(-0.5, std::min(0.5, offset));
    }
  }
  *best_x = x_low + best + offset;
  *best_score = best_v;
  return true;
}

/// A 2-D NCC search in a window of radius `radius` around `center`, for the temporal match.
bool windowMatch(const cv::Mat& image, const cv::Mat& patch, const cv::Point2f& center, int radius,
                 int half, double min_score, double margin, cv::Point2f* found, double* score_out) {
  const int cx = static_cast<int>(std::lround(center.x));
  const int cy = static_cast<int>(std::lround(center.y));
  const int x0 = cx - radius;
  const int y0 = cy - radius;
  // Search window bounds including the patch half-size.
  if (x0 - half < 0 || y0 - half < 0 || x0 + 2 * radius + half >= image.cols ||
      y0 + 2 * radius + half >= image.rows) {
    return false;
  }
  cv::Mat window = image(cv::Rect(x0 - half, y0 - half, 2 * radius + 1 + 2 * half,
                                  2 * radius + 1 + 2 * half));
  cv::Mat scores;
  cv::matchTemplate(window, patch, scores, cv::TM_CCOEFF_NORMED);
  if (scores.cols != 2 * radius + 1 || scores.rows != 2 * radius + 1) {
    return false;
  }
  int best_x = 0, best_y = 0;
  double best = -2.0;
  for (int y = 0; y < scores.rows; ++y) {
    const float* row = scores.ptr<float>(y);
    for (int x = 0; x < scores.cols; ++x) {
      if (row[x] > best) {
        best = row[x];
        best_x = x;
        best_y = y;
      }
    }
  }
  if (best < min_score) {
    return false;
  }
  double second = -2.0;
  for (int y = 0; y < scores.rows; ++y) {
    const float* row = scores.ptr<float>(y);
    for (int x = 0; x < scores.cols; ++x) {
      const int dx = x - best_x;
      const int dy = y - best_y;
      if (dx * dx + dy * dy >= 16 && row[x] > second) {
        second = row[x];
      }
    }
  }
  if (second > -1.5 && best - second < margin) {
    return false;
  }
  double dx = 0.0, dy = 0.0;
  const auto at = [&](int x, int y) {
    return static_cast<double>(scores.at<float>(std::max(0, std::min(scores.rows - 1, y)),
                                                std::max(0, std::min(scores.cols - 1, x))));
  };
  {
    const double a = at(best_x - 1, best_y), b = at(best_x, best_y), c = at(best_x + 1, best_y);
    const double denom = a - 2 * b + c;
    if (std::fabs(denom) > 1e-9) {
      dx = std::max(-0.5, std::min(0.5, 0.5 * (a - c) / denom));
    }
  }
  {
    const double a = at(best_x, best_y - 1), b = at(best_x, best_y), c = at(best_x, best_y + 1);
    const double denom = a - 2 * b + c;
    if (std::fabs(denom) > 1e-9) {
      dy = std::max(-0.5, std::min(0.5, 0.5 * (a - c) / denom));
    }
  }
  found->x = static_cast<float>(x0 + best_x + dx);
  found->y = static_cast<float>(y0 + best_y + dy);
  *score_out = best;
  return true;
}

}  // namespace

EpipolarVo::EpipolarVo(const EpipolarVoOptions& options) : options_(options) {
  K_ << options.fx, 0.0, options.cx, 0.0, options.fy, options.cy, 0.0, 0.0, 1.0;
  K_inv_ = K_.inv();
  K_eig_ << options.fx, 0.0, options.cx, 0.0, options.fy, options.cy, 0.0, 0.0, 1.0;
  K_inv_eig_ = K_eig_.inverse();
  window_ba_.reset(new WindowBa(options_.fx, options_.fy, options_.cx, options_.cy));
  // Octree-distributed ORBextractor setup.
  const int features = std::max(200, static_cast<int>(options_.max_features));
  orb_.reset(new ORB_SLAM3::ORBextractor(features, 1.2f, 8, 12, 3));
  orb_right_.reset(new ORB_SLAM3::ORBextractor(features, 1.2f, 8, 12, 3));
  // Deterministic RANSAC seed.
  cv::setRNGSeed(12345);
}

std::vector<cv::Point2f> EpipolarVo::detectFeatures(const cv::Mat& left) const {
  std::vector<cv::Point2f> points;
  const int grid = std::max(16, options_.grid);
  const int half = options_.half_patch;
  for (int y0 = 0; y0 + grid <= left.rows; y0 += grid) {
    for (int x0 = 0; x0 + grid <= left.cols; x0 += grid) {
      cv::Mat cell = left(cv::Rect(x0, y0, grid, grid));
      std::vector<cv::Point2f> found;
      cv::goodFeaturesToTrack(cell, found, options_.per_cell, 0.01, 1.0, cv::noArray(), 3, false, 0.04);
      for (const cv::Point2f& p : found) {
        const cv::Point2f full(p.x + static_cast<float>(x0), p.y + static_cast<float>(y0));
        if (full.x >= half + 1 && full.y >= half + 1 && full.x + half + 1 < left.cols &&
            full.y + half + 1 < left.rows) {
          points.push_back(full);
        }
      }
    }
  }
  if (points.size() > options_.max_features) {
    points.resize(options_.max_features);
  }
  return points;
}

bool EpipolarVo::epipolarMatch(const cv::Mat& previous, const cv::Point2f& current,
                              const cv::Mat& patch, const Eigen::Matrix4d& T_prev_cur,
                              const cv::Point2f& predicted, int interval, cv::Point2f* found,
                              double* score) const {
  const Eigen::Matrix3d E = skew(T_prev_cur.block<3, 1>(0, 3)) * T_prev_cur.block<3, 3>(0, 0);
  const Eigen::Matrix3d F = K_inv_eig_.transpose() * E * K_inv_eig_;
  const Eigen::Vector3d line = F.transpose() * Eigen::Vector3d(current.x, current.y, 1.0);
  const double norm2 = line.x() * line.x() + line.y() * line.y();
  if (norm2 < 1e-12) {
    return false;
  }
  const double offset =
      (line.x() * predicted.x + line.y() * predicted.y + line.z()) / norm2;
  const double foot_x = predicted.x - line.x() * offset;
  const double foot_y = predicted.y - line.y() * offset;
  Eigen::Vector2d direction(line.y(), -line.x());
  direction.normalize();
  const int half = patch.cols / 2;
  const int samples = 4 * interval + 1;  // 0.5 px steps
  std::vector<double> scores(static_cast<std::size_t>(samples), -2.0);
  std::vector<cv::Point2f> positions(static_cast<std::size_t>(samples));
  cv::Mat reference = patch;
  for (int k = 0; k < samples; ++k) {
    const double s = 0.5 * (k - 2 * interval);
    const cv::Point2f p(static_cast<float>(foot_x + direction.x() * s),
                        static_cast<float>(foot_y + direction.y() * s));
    positions[k] = p;
    if (p.x < half || p.y < half || p.x >= previous.cols - half || p.y >= previous.rows - half) {
      continue;
    }
    cv::Mat sample;
    cv::getRectSubPix(previous, reference.size(), p, sample);
    if (sample.type() != reference.type()) {
      sample.convertTo(sample, reference.type());
    }
    cv::Scalar mean_a, std_a, mean_b, std_b;
    cv::meanStdDev(reference, mean_a, std_a);
    cv::meanStdDev(sample, mean_b, std_b);
    if (std_a[0] < 1e-6 || std_b[0] < 1e-6) {
      continue;
    }
    double dot = 0.0;
    for (int r = 0; r < reference.rows; ++r) {
      const unsigned char* pa = reference.ptr<unsigned char>(r);
      const unsigned char* pb = sample.ptr<unsigned char>(r);
      for (int c = 0; c < reference.cols; ++c) {
        dot += (pa[c] - mean_a[0]) * (pb[c] - mean_b[0]);
      }
    }
    const double n = static_cast<double>(reference.rows) * reference.cols * std_a[0] * std_b[0];
    scores[k] = (n > 1e-12) ? dot / n : 0.0;
  }
  int best = 0;
  for (int k = 1; k < samples; ++k) {
    if (scores[k] > scores[best]) {
      best = k;
    }
  }
  if (scores[best] < options_.ncc) {
    return false;
  }
  double second = -2.0;
  for (int k = 0; k < samples; ++k) {
    if (std::abs(k - best) >= 4 && scores[k] > second) {
      second = scores[k];
    }
  }
  if (second > -1.5 && scores[best] - second < options_.ncc_margin) {
    return false;
  }
  double sub = 0.0;
  if (best > 0 && best + 1 < samples) {
    const double a = scores[best - 1], b = scores[best], c = scores[best + 1];
    const double denom = a - 2.0 * b + c;
    if (std::fabs(denom) > 1e-9) {
      sub = std::max(-0.5, std::min(0.5, 0.5 * (a - c) / denom));
    }
  }
  *found = positions[best];
  *found += cv::Point2f(static_cast<float>(direction.x() * sub * 0.5),
                        static_cast<float>(direction.y() * sub * 0.5));
  *score = scores[best];
  return true;
}

bool EpipolarVo::stereoMatch(const cv::Mat& left, const cv::Mat& right, const cv::Point2f& p, int d_min,
                             int d_max, cv::Point2f* right_point, float* disparity, float* score) const {
  const int half = options_.half_patch;
  if (p.x < half + 1 || p.y < half + 1 || p.x + half + 1 >= left.cols || p.y + half + 1 >= left.rows) {
    return false;
  }
  d_min = std::max(1, d_min);
  d_max = std::min(d_max, static_cast<int>(p.x) - half - 1);
  if (d_max <= d_min + 2) {
    return false;
  }
  cv::Mat patch = left(cv::Rect(static_cast<int>(std::lround(p.x)) - half,
                                static_cast<int>(std::lround(p.y)) - half, 2 * half + 1, 2 * half + 1))
                      .clone();
  double best_x = 0.0, best = 0.0;
  const int x_low = static_cast<int>(std::lround(p.x)) - d_max;
  const int x_high = static_cast<int>(std::lround(p.x)) - d_min;
  if (!bandMatch(right, patch, static_cast<int>(std::lround(p.y)), x_low, x_high, half, options_.ncc,
                 options_.ncc_margin, &best_x, &best)) {
    return false;
  }
  right_point->x = static_cast<float>(best_x);
  right_point->y = p.y;
  *disparity = p.x - static_cast<float>(best_x);
  *score = static_cast<float>(best);
  return *disparity > 0.5f;
}

namespace {
/// Hamming distance between two ORB descriptors, eight bytes at a time.
int hammingDistance(const std::uint8_t* a, const std::uint8_t* b, int bytes) {
  int distance = 0;
  int k = 0;
  for (; k + 8 <= bytes; k += 8) {
    std::uint64_t x = 0, y = 0;
    std::memcpy(&x, a + k, 8);
    std::memcpy(&y, b + k, 8);
    std::uint64_t v = x ^ y;
    v = v - ((v >> 1) & 0x5555555555555555ULL);
    v = (v & 0x3333333333333333ULL) + ((v >> 2) & 0x3333333333333333ULL);
    v = (v + (v >> 4)) & 0x0F0F0F0F0F0F0F0FULL;
    distance += static_cast<int>((v * 0x0101010101010101ULL) >> 56);
  }
  for (; k < bytes; ++k) {
    std::uint8_t v = static_cast<std::uint8_t>(a[k] ^ b[k]);
    while (v) {
      v &= static_cast<std::uint8_t>(v - 1);
      ++distance;
    }
  }
  return distance;
}
}  // namespace

std::vector<EpipolarVo::Feature> EpipolarVo::buildFeatures(const cv::Mat& left, const cv::Mat& right) {
  // Detects stereo features with ORBextractor (octree-distributed keypoints) and
  // associates left/right descriptors with a mutual check and NCC verification.
  std::vector<cv::KeyPoint> left_keys, right_keys;
  cv::Mat left_desc, right_desc;
  // The extractor requires two entries in the lapping-area vector.
  std::vector<int> lapping_left = {0, left.cols};
  std::vector<int> lapping_right = {0, right.cols};
#pragma omp parallel sections
  {
#pragma omp section
    (*orb_)(left, cv::noArray(), left_keys, left_desc, lapping_left);
#pragma omp section
    (*orb_right_)(right, cv::noArray(), right_keys, right_desc, lapping_right);
  }
  last_detected_ = left_keys.size();
  if (left_desc.empty() || right_desc.empty()) {
    return std::vector<Feature>();
  }

  const double min_depth = 2.5;
  const double max_depth = 150.0;
  int d_min = static_cast<int>(std::ceil(options_.fx * options_.baseline / max_depth));
  int d_max = static_cast<int>(std::floor(options_.fx * options_.baseline / min_depth));
  d_min = std::max(1, d_min);
  d_max = std::min(static_cast<int>(options_.width) - 2 * options_.half_patch - 2, d_max);
  const int vertical = 12;

  const int nl = static_cast<int>(left_keys.size());
  const int nr = static_cast<int>(right_keys.size());
  std::vector<Feature> found(nl);
  std::vector<unsigned char> ok(nl, 0);
  std::vector<int> chosen(nl, -1);
  const int bytes = left_desc.cols;
  // Compares descriptors only inside the rectified row band.
  std::vector<int> right_order(nr);
  for (int j = 0; j < nr; ++j) {
    right_order[j] = j;
  }
  std::sort(right_order.begin(), right_order.end(), [&](int a, int b) {
    if (right_keys[a].pt.y != right_keys[b].pt.y) {
      return right_keys[a].pt.y < right_keys[b].pt.y;
    }
    return a < b;
  });
  std::vector<float> right_y(nr);
  for (int j = 0; j < nr; ++j) {
    right_y[j] = right_keys[right_order[j]].pt.y;
  }
#pragma omp parallel for schedule(dynamic, 16)
  for (int i = 0; i < nl; ++i) {
    const cv::Point2f pl = left_keys[i].pt;
    const std::uint8_t* dli = left_desc.ptr<std::uint8_t>(i);
    int best = 257, second = 257, best_j = -1;
    const auto lo = std::lower_bound(right_y.begin(), right_y.end(), pl.y - vertical);
    const auto hi = std::upper_bound(right_y.begin(), right_y.end(), pl.y + vertical);
    for (auto it = lo; it != hi; ++it) {
      const int j = right_order[static_cast<std::size_t>(it - right_y.begin())];
      const cv::Point2f pr = right_keys[j].pt;
      const float dx = pl.x - pr.x;
      if (dx < static_cast<float>(d_min) || dx > static_cast<float>(d_max)) {
        continue;
      }
      const int dist = hammingDistance(dli, right_desc.ptr<std::uint8_t>(j), bytes);
      if (dist < best) {
        second = best;
        best = dist;
        best_j = j;
      } else if (dist < second) {
        second = dist;
      }
    }
    if (best_j < 0 || best > 64 || (second < 256 && best > 0.8 * second)) {
      continue;
    }
    chosen[i] = best_j;
    found[i].left = left_keys[i].pt;  // provisional; verified by the mutual check below
    found[i].right = right_keys[best_j].pt;
    ok[i] = 1;
  }
  // Left-right consistency: keep a forward match only when the right keypoint's
  // best left match is that same keypoint.
  std::vector<unsigned char> wanted(nr, 0);
  for (int i = 0; i < nl; ++i) {
    if (chosen[i] >= 0) {
      wanted[chosen[i]] = 1;
    }
  }
  std::vector<int> reverse(nr, -1);
  std::vector<int> left_order(nl);
  for (int i = 0; i < nl; ++i) {
    left_order[i] = i;
  }
  std::sort(left_order.begin(), left_order.end(), [&](int a, int b) {
    if (left_keys[a].pt.y != left_keys[b].pt.y) {
      return left_keys[a].pt.y < left_keys[b].pt.y;
    }
    return a < b;
  });
  std::vector<float> left_y(nl);
  for (int i = 0; i < nl; ++i) {
    left_y[i] = left_keys[left_order[i]].pt.y;
  }
#pragma omp parallel for schedule(dynamic, 16)
  for (int j = 0; j < nr; ++j) {
    if (!wanted[j]) {
      continue;
    }
    const cv::Point2f pr = right_keys[j].pt;
    int best = 257, best_i = -1;
    const auto lo = std::lower_bound(left_y.begin(), left_y.end(), pr.y - vertical);
    const auto hi = std::upper_bound(left_y.begin(), left_y.end(), pr.y + vertical);
    for (auto it = lo; it != hi; ++it) {
      const int i = left_order[static_cast<std::size_t>(it - left_y.begin())];
      const cv::Point2f pl = left_keys[i].pt;
      const float dx = pl.x - pr.x;
      if (dx < static_cast<float>(d_min) || dx > static_cast<float>(d_max)) {
        continue;
      }
      const int dist = hammingDistance(right_desc.ptr<std::uint8_t>(j),
                                       left_desc.ptr<std::uint8_t>(i), bytes);
      if (dist < best) {
        best = dist;
        best_i = i;
      }
    }
    reverse[j] = best_i;
  }
  for (int i = 0; i < nl; ++i) {
    if (ok[i] && reverse[chosen[i]] != i) {
      ok[i] = 0;
    }
  }
  for (int i = 0; i < nl; ++i) {
    if (!ok[i]) {
      continue;
    }
    cv::Point2f pr = right_keys[chosen[i]].pt;
    // Sub-pixel NCC refinement of the right observation.
    const int h = options_.half_patch;
    const cv::Point2f pl = left_keys[i].pt;
    const int lx = static_cast<int>(std::lround(pl.x));
    const int ly = static_cast<int>(std::lround(pl.y));
    if (lx >= h + 1 && ly >= h + 1 && lx + h + 1 < left.cols && ly + h + 1 < left.rows) {
      cv::Mat patch = left(cv::Rect(lx - h, ly - h, 2 * h + 1, 2 * h + 1)).clone();
      cv::Point2f refined;
      double score = 0.0;
      // NCC verification of the descriptor match.
      if (!windowMatch(right, patch, pr, 3, h, 0.8, 0.02, &refined, &score)) {
        ok[i] = 0;
        continue;
      }
      pr = refined;
    } else {
      ok[i] = 0;
      continue;
    }
    found[i].left = left_keys[i].pt;
    found[i].right = pr;
    found[i].disparity = found[i].left.x - pr.x;
    const double z = options_.fx * options_.baseline / found[i].disparity;
    found[i].X = Eigen::Vector3d((found[i].left.x - options_.cx) * z / options_.fx,
                                 (found[i].left.y - options_.cy) * z / options_.fy, z);
  }
  std::vector<Feature> out;
  out.reserve(nl);
  for (int i = 0; i < nl; ++i) {
    if (ok[i]) {
      out.push_back(found[i]);
    }
  }
  if (out.size() > options_.max_features) {
    out.resize(options_.max_features);
  }
  return out;
}

double EpipolarVo::estimateScaleDepth(const std::vector<Match>& matches, const Eigen::Matrix3d& R,
                                       const Eigen::Vector3d& t_hat) const {
  const double bf = options_.fx * options_.baseline;
  std::vector<double> samples;
  samples.reserve(matches.size());
  for (const Match& m : matches) {
    const double dp = m.prev_left.x - m.prev_right.x;
    const double dc = m.cur_left.x - m.cur_right.x;
    if (dp < 1.0 || dc < 1.0) {
      continue;
    }
    const double zp = bf / dp;
    const double zc = bf / dc;
    if (!(zp > 1.0 && zp < 200.0 && zc > 1.0 && zc < 200.0)) {
      continue;
    }
    const Eigen::Vector3d xp((m.prev_left.x - options_.cx) * zp / options_.fx,
                             (m.prev_left.y - options_.cy) * zp / options_.fy, zp);
    const Eigen::Vector3d xc((m.cur_left.x - options_.cx) * zc / options_.fx,
                             (m.cur_left.y - options_.cy) * zc / options_.fy, zc);
    const double si = (xc - R * xp).dot(t_hat);
    if (std::isfinite(si)) {
      samples.push_back(si);
    }
  }
  if (samples.size() < 15) {
    return 0.0;
  }
  std::nth_element(samples.begin(), samples.begin() + samples.size() / 2, samples.end());
  const double median = samples[samples.size() / 2];
  std::vector<double> absdev;
  absdev.reserve(samples.size());
  for (double v : samples) {
    absdev.push_back(std::fabs(v - median));
  }
  std::nth_element(absdev.begin(), absdev.begin() + absdev.size() / 2, absdev.end());
  const double mad = std::max(1e-4, 1.4826 * absdev[absdev.size() / 2]);
  double sum = 0.0;
  int count = 0;
  for (double v : samples) {
    if (std::fabs(v - median) <= 3.0 * mad) {
      sum += v;
      ++count;
    }
  }
  if (count < 10) {
    return 0.0;
  }
  const double estimate = sum / count;
  if (!std::isfinite(estimate) || estimate <= 0.001 || estimate > 20.0) {
    return 0.0;
  }
  return estimate;
}

bool EpipolarVo::poseFromStereo(const std::vector<Match>& matches, Eigen::Matrix3d* R,
                                 Eigen::Vector3d* t, std::vector<unsigned char>* inliers) const {
  const double bf = options_.fx * options_.baseline;
  struct Pair {
    Eigen::Vector3d prev, cur;
    std::size_t source = 0;
  };
  std::vector<Pair> points;
  points.reserve(matches.size());
  std::vector<std::size_t> source_index;
  source_index.reserve(matches.size());
  for (std::size_t mi = 0; mi < matches.size(); ++mi) {
    const Match& m = matches[mi];
    const double dp = m.prev_left.x - m.prev_right.x;
    const double dc = m.cur_left.x - m.cur_right.x;
    if (dp < 1.0 || dc < 1.0) {
      continue;
    }
    const double zp = bf / dp;
    const double zc = bf / dc;
    if (!(zp > 1.0 && zp < 200.0 && zc > 1.0 && zc < 200.0)) {
      continue;
    }
    Pair p;
    p.source = points.size();  // index in points
    p.prev = Eigen::Vector3d((m.prev_left.x - options_.cx) * zp / options_.fx,
                             (m.prev_left.y - options_.cy) * zp / options_.fy, zp);
    p.cur = Eigen::Vector3d((m.cur_left.x - options_.cx) * zc / options_.fx,
                            (m.cur_left.y - options_.cy) * zc / options_.fy, zc);
    points.push_back(p);
    source_index.push_back(mi);
  }
  if (points.size() < 15) {
    return false;
  }
  std::vector<double> weights(points.size(), 1.0);
  Eigen::Matrix3d Rm = Eigen::Matrix3d::Identity();
  Eigen::Vector3d tm = Eigen::Vector3d::Zero();
  const double huber = 1.0;  // Huber threshold, metres
  for (int iter = 0; iter < 8; ++iter) {
    double wsum = 0.0;
    Eigen::Vector3d mp = Eigen::Vector3d::Zero(), mc = Eigen::Vector3d::Zero();
    for (std::size_t i = 0; i < points.size(); ++i) {
      mp += weights[i] * points[i].prev;
      mc += weights[i] * points[i].cur;
      wsum += weights[i];
    }
    if (wsum < 1e-9) {
      return false;
    }
    mp /= wsum;
    mc /= wsum;
    Eigen::Matrix3d H = Eigen::Matrix3d::Zero();
    for (std::size_t i = 0; i < points.size(); ++i) {
      H += weights[i] * (points[i].cur - mc) * (points[i].prev - mp).transpose();
    }
    Eigen::JacobiSVD<Eigen::Matrix3d> svd(H, Eigen::ComputeFullU | Eigen::ComputeFullV);
    Eigen::Matrix3d U = svd.matrixU();
    Eigen::Matrix3d V = svd.matrixV();
    Eigen::Matrix3d S = Eigen::Matrix3d::Identity();
    if ((U * V.transpose()).determinant() < 0.0) {
      S(2, 2) = -1.0;
    }
    Rm = U * S * V.transpose();
    tm = mc - Rm * mp;
    double inliers = 0.0;
    for (std::size_t i = 0; i < points.size(); ++i) {
      const double r = (points[i].cur - (Rm * points[i].prev + tm)).norm();
      weights[i] = (r <= huber) ? 1.0 : (huber / r);
      if (r < 2.0) {
        inliers += 1.0;
      }
    }
    if (inliers < 15.0) {
      return false;
    }
  }
  *R = Rm;
  *t = tm;
  inliers->assign(matches.size(), 0);
  int count = 0;
  for (std::size_t i = 0; i < points.size(); ++i) {
    const double r = (points[i].cur - (Rm * points[i].prev + tm)).norm();
    if (r < 2.0) {
      (*inliers)[source_index[i]] = 1;
      ++count;
    }
  }
  return count >= 15;
}

void EpipolarVo::refinePose(const std::vector<cv::Point2f>& prev, const std::vector<cv::Point2f>& cur,
                            const std::vector<unsigned char>& mask, Eigen::Matrix3d* R,
                            Eigen::Vector3d* t) const {
  // Five-degree-of-freedom refinement of rotation and translation direction by
  // minimising the symmetric point-to-epipolar-line distance.
  std::vector<std::size_t> idx;
  idx.reserve(prev.size());
  for (std::size_t i = 0; i < prev.size() && i < mask.size(); ++i) {
    if (mask[i]) {
      idx.push_back(i);
    }
  }
  if (idx.size() < 8) {
    return;
  }
  const auto residual = [&](const Eigen::Matrix3d& Rm, const Eigen::Vector3d& tm,
                            std::vector<double>* out) {
    const Eigen::Matrix3d F = K_inv_eig_.transpose() * skew(tm) * Rm * K_inv_eig_;
    out->clear();
    out->reserve(idx.size() * 2);
    for (std::size_t i : idx) {
      const Eigen::Vector3d x1(prev[i].x, prev[i].y, 1.0);
      const Eigen::Vector3d x2(cur[i].x, cur[i].y, 1.0);
      const Eigen::Vector3d l2 = F * x1;
      const double n2 = std::sqrt(l2.x() * l2.x() + l2.y() * l2.y());
      const Eigen::Vector3d l1 = F.transpose() * x2;
      const double n1 = std::sqrt(l1.x() * l1.x() + l1.y() * l1.y());
      out->push_back(n2 > 1e-12 ? x2.dot(l2) / n2 : 0.0);
      out->push_back(n1 > 1e-12 ? x1.dot(l1) / n1 : 0.0);
    }
  };
  const auto robustCost = [&](const std::vector<double>& r) {
    double cost = 0.0;
    for (double v : r) {
      cost += tukeyCost(v, options_.tukey_px);
    }
    return cost;
  };

  Eigen::Matrix3d Rm = *R;
  Eigen::Vector3d tm = t->normalized();
  std::vector<double> r0;
  residual(Rm, tm, &r0);
  double cost = robustCost(r0);
  double lambda = 1e-3;
  const double h = 1e-5;
  for (int iter = 0; iter < 8; ++iter) {
    const Eigen::Vector3d a = tm.unitOrthogonal();
    const Eigen::Vector3d b = tm.cross(a).normalized();
    Eigen::Matrix<double, 5, 5> H = Eigen::Matrix<double, 5, 5>::Zero();
    Eigen::Matrix<double, 5, 1> g = Eigen::Matrix<double, 5, 1>::Zero();
    for (int p = 0; p < 5; ++p) {
      Eigen::Matrix3d Rp = Rm;
      Eigen::Vector3d tp = tm;
      if (p < 3) {
        Eigen::Vector3d dw = Eigen::Vector3d::Zero();
        dw[p] = h;
        Rp = expSO3(dw) * Rm;
      } else {
        tp = (tm + (p == 3 ? a : b) * h).normalized();
      }
      std::vector<double> rp;
      residual(Rp, tp, &rp);
      for (std::size_t i = 0; i < r0.size(); ++i) {
        const double w = tukeyWeight(r0[i], options_.tukey_px);
        const double j = (rp[i] - r0[i]) / h;
        H(p, p) += w * j * j;
        g[p] += w * j * r0[i];
      }
    }
    for (int p = 0; p < 5; ++p) {
      H(p, p) += lambda * (1.0 + H(p, p));
    }
    const Eigen::Matrix<double, 5, 1> delta = H.ldlt().solve(-g);
    if (!delta.allFinite()) {
      break;
    }
    Eigen::Matrix3d Rn = expSO3(delta.head<3>()) * Rm;
    Eigen::Vector3d tn = (tm + delta(3) * a + delta(4) * b).normalized();
    std::vector<double> rn;
    residual(Rn, tn, &rn);
    const double cn = robustCost(rn);
    if (cn < cost) {
      Rm = Rn;
      tm = tn;
      r0 = rn;
      cost = cn;
      lambda = std::max(1e-7, lambda * 0.3);
    } else {
      lambda *= 10.0;
    }
  }
  *R = Rm;
  *t = tm;
}

double EpipolarVo::estimateScale(const std::vector<Match>& matches, const Eigen::Matrix3d& R,
                                 const Eigen::Vector3d& t_hat, double s0) const {
  if (matches.empty()) {
    return 0.0;
  }
  // T_lr maps left-camera coordinates to right-camera coordinates.
  Eigen::Matrix4d T_lr = Eigen::Matrix4d::Identity();
  T_lr(0, 3) = -options_.baseline;
  const Eigen::Matrix4d T_rl = T_lr.inverse();

  struct Pair {
    cv::Point2f src, dst;
    int chain;
  };
  std::vector<Pair> pairs;
  pairs.reserve(matches.size() * 3);
  for (const Match& m : matches) {
  // Chains: 0 = previous-left -> current-right, 1 = current-left -> previous-right,
  // 2 = previous-right -> current-right.
    pairs.push_back({m.prev_left, m.cur_right, 0});
    pairs.push_back({m.cur_left, m.prev_right, 1});
    pairs.push_back({m.prev_right, m.cur_right, 2});
  }
  const auto residuals = [&](double s, std::vector<double>* out) {
    Eigen::Matrix4d T_rel = Eigen::Matrix4d::Identity();
    T_rel.block<3, 3>(0, 0) = R;
    T_rel.block<3, 1>(0, 3) = s * t_hat;
    const Eigen::Matrix4d T0 = T_rel * T_lr;
    const Eigen::Matrix4d T1 = T_rel.inverse() * T_lr;
    const Eigen::Matrix4d T2 = T_rl * T_rel * T_lr;
    out->clear();
    out->reserve(pairs.size() * 2);
    for (const Pair& p : pairs) {
      const Eigen::Matrix4d& T = (p.chain == 0) ? T0 : (p.chain == 1) ? T1 : T2;
      const Eigen::Matrix3d F =
          K_inv_eig_.transpose() * skew(Eigen::Vector3d(T(0, 3), T(1, 3), T(2, 3))) *
          T.block<3, 3>(0, 0) * K_inv_eig_;
      const Eigen::Vector3d xa(p.src.x, p.src.y, 1.0);
      const Eigen::Vector3d xb(p.dst.x, p.dst.y, 1.0);
      const Eigen::Vector3d lb = F * xa;
      const double nb = std::sqrt(lb.x() * lb.x() + lb.y() * lb.y());
      const Eigen::Vector3d la = F.transpose() * xb;
      const double na = std::sqrt(la.x() * la.x() + la.y() * la.y());
      out->push_back(nb > 1e-12 ? xb.dot(lb) / nb : 0.0);
      out->push_back(na > 1e-12 ? xa.dot(la) / na : 0.0);
    }
  };
  const auto robustCost = [&](double s) {
    std::vector<double> r;
    residuals(s, &r);
    double c = 0.0;
    for (double v : r) {
      c += tukeyCost(v, options_.tukey_px);
    }
    return c;
  };

  double s = (s0 > 0.0) ? s0 : 1.0;
  if (s0 <= 0.0) {
    // Initial log-spaced scale sweep when s0 is not provided.
    double best = 0.0, best_cost = 1e300;
    for (int k = 0; k <= 80; ++k) {
      const double candidate = 0.005 * std::pow(10.0 / 0.005, k / 80.0);
      const double c = robustCost(candidate);
      if (std::isfinite(c) && c < best_cost) {
        best_cost = c;
        best = candidate;
      }
    }
    s = best > 0.0 ? best : 1.0;
  }
  for (int iter = 0; iter < 10; ++iter) {
    const double eps = 1e-4 * std::max(s, 0.05);
    std::vector<double> r, rp, rm;
    residuals(s, &r);
    residuals(s + eps, &rp);
    residuals(s - eps, &rm);
    double H = 0.0, g = 0.0;
    for (std::size_t i = 0; i < r.size(); ++i) {
      const double j = (rp[i] - rm[i]) / (2.0 * eps);
      const double w = tukeyWeight(r[i], options_.tukey_px);
      H += w * j * j;
      g += w * j * r[i];
    }
    if (H < 1e-9) {
      break;
    }
    double step = -g / H;
    step = std::max(-0.4 * s, std::min(0.4 * s, step));
    double next = s + step;
    double next_cost = robustCost(next);
    int backtracks = 0;
    while ((!std::isfinite(next_cost) || next_cost > robustCost(s)) && backtracks < 5) {
      step *= 0.5;
      next = s + step;
      next_cost = robustCost(next);
      ++backtracks;
    }
    if (backtracks >= 5) {
      break;
    }
    s = next;
    if (std::fabs(step) < 1e-6 * std::max(s, 0.1)) {
      break;
    }
  }
  if (!std::isfinite(s) || s <= 0.002 || s > 50.0) {
    return 0.0;
  }
  return s;
}

bool EpipolarVo::keyframeLocalise(const cv::Mat& left, const Eigen::Matrix4d& T_wc_predicted,
                                 Eigen::Matrix4d* T_wc, int* inliers) const {
  if (keyframe_features_.empty() || keyframe_left_.empty()) {
    return false;
  }
  const Eigen::Matrix4d T_kf_cur_pred = T_wc_keyframe_.inverse() * T_wc_predicted;
  const Eigen::Matrix4d T_cur_kf_pred = T_kf_cur_pred.inverse();
  const int n = static_cast<int>(keyframe_features_.size());
  const int max_pnp = (options_.pnp_features > 0) ? options_.pnp_features : n;
  const int stride = std::max(1, (n + max_pnp - 1) / max_pnp);
  std::vector<cv::Point2f> found(n);
  std::vector<unsigned char> ok(n, 0);
  const int h = options_.half_patch;
#pragma omp parallel for schedule(dynamic, 8)
  for (int i = 0; i < n; i += stride) {
    const Feature& f = keyframe_features_[i];
    if (f.disparity <= 0.1f) {
      continue;
    }
    const Eigen::Vector3d Xc = T_cur_kf_pred.block<3, 3>(0, 0) * f.X + T_cur_kf_pred.block<3, 1>(0, 3);
    if (Xc.z() < 0.5) {
      continue;
    }
    const cv::Point2f predicted(static_cast<float>(options_.fx * Xc.x() / Xc.z() + options_.cx),
                                static_cast<float>(options_.fy * Xc.y() / Xc.z() + options_.cy));
    const int px = static_cast<int>(std::lround(f.left.x));
    const int py = static_cast<int>(std::lround(f.left.y));
    if (px < h + 1 || py < h + 1 || px + h + 1 >= keyframe_left_.cols ||
        py + h + 1 >= keyframe_left_.rows) {
      continue;
    }
    cv::Mat patch = keyframe_left_(cv::Rect(px - h, py - h, 2 * h + 1, 2 * h + 1)).clone();
    double score = 0.0;
    if (windowMatch(left, patch, predicted, options_.pnp_radius, h, 0.65, 0.02, &found[i],
                    &score)) {
      ok[i] = 1;
    }
  }
  std::vector<cv::Point3f> object;
  std::vector<cv::Point2f> image;
  object.reserve(n);
  image.reserve(n);
  for (int i = 0; i < n; ++i) {
    if (!ok[i]) {
      continue;
    }
    object.emplace_back(static_cast<float>(keyframe_features_[i].X.x()),
                        static_cast<float>(keyframe_features_[i].X.y()),
                        static_cast<float>(keyframe_features_[i].X.z()));
    image.push_back(found[i]);
  }
  if (object.size() < 15) {
    return false;
  }
  cv::Mat rvec, tvec;
  cv::Mat camera = cv::Mat(K_);
  cv::Mat no_distortion;
  std::vector<int> inlier_indices;
  const bool solved = cv::solvePnPRansac(object, image, camera, no_distortion, rvec, tvec, false, 200,
                                         3.0f, 0.99, inlier_indices, cv::SOLVEPNP_EPNP);
  if (!solved || inlier_indices.size() < 15) {
    return false;
  }
  std::vector<cv::Point3f> in_object;
  std::vector<cv::Point2f> in_image;
  for (int index : inlier_indices) {
    in_object.push_back(object[index]);
    in_image.push_back(image[index]);
  }
  cv::solvePnPRefineLM(in_object, in_image, camera, no_distortion, rvec, tvec);
  cv::Mat Rcv;
  cv::Rodrigues(rvec, Rcv);
  Eigen::Matrix3d R_cur_kf;
  for (int r = 0; r < 3; ++r) {
    for (int c = 0; c < 3; ++c) {
      R_cur_kf(r, c) = Rcv.at<double>(r, c);
    }
  }
  Eigen::Matrix4d T_cur_kf = Eigen::Matrix4d::Identity();
  T_cur_kf.block<3, 3>(0, 0) = R_cur_kf;
  T_cur_kf.block<3, 1>(0, 3) =
      Eigen::Vector3d(tvec.at<double>(0), tvec.at<double>(1), tvec.at<double>(2));
  const Eigen::Matrix4d T = T_wc_keyframe_ * T_cur_kf.inverse();
  if (!T.allFinite()) {
    return false;
  }
  *T_wc = T;
  *inliers = static_cast<int>(inlier_indices.size());
  return true;
}

void EpipolarVo::makeKeyframe(const std::vector<Feature>& current, const cv::Mat& left,
                              const Eigen::Matrix4d& T_wc) {
  // Keeps only points with trustworthy stereo depth for the PnP reference set.
  keyframe_features_.clear();
  keyframe_features_.reserve(current.size());
  for (const Feature& f : current) {
    if (f.disparity > 0.1f && f.X.z() < options_.pnp_max_depth) {
      keyframe_features_.push_back(f);
    }
  }
  keyframe_left_ = left.clone();
  T_wc_keyframe_ = T_wc;
}

void EpipolarVo::estimateGroundPlane(const std::vector<Feature>& features) {
  ground_ok_ = false;
  std::vector<Eigen::Vector3d> points;
  points.reserve(features.size());
  for (const Feature& f : features) {
    if (f.disparity > 0.1f && f.X.y() > 0.4 && f.X.z() > 3.0 && f.X.z() < 30.0) {
      points.push_back(f.X);
    }
  }
  if (points.size() < 60) {
    return;
  }
  // Deterministic RANSAC over the road points; the normal must point up (the camera's y axis is down).
  const Eigen::Vector3d up(0.0, -1.0, 0.0);
  unsigned int seed = 12345u;
  const auto next = [&seed]() { seed = seed * 1664525u + 1013904223u; return seed; };
  int best_count = 0;
  Eigen::Vector3d best_n = up;
  double best_d = 0.0;
  for (int iteration = 0; iteration < 200; ++iteration) {
    const std::size_t a = next() % points.size();
    const std::size_t b = next() % points.size();
    const std::size_t c = next() % points.size();
    if (a == b || b == c || a == c) {
      continue;
    }
    Eigen::Vector3d n = (points[b] - points[a]).cross(points[c] - points[a]);
    if (n.norm() < 1e-9) {
      continue;
    }
    n.normalize();
    if (n.dot(up) < 0.6) {
      continue;
    }
    const double d = n.dot(points[a]);
    int count = 0;
    for (const Eigen::Vector3d& p : points) {
      if (std::fabs(n.dot(p) - d) < 0.15) {
        ++count;
      }
    }
    if (count > best_count) {
      best_count = count;
      best_n = n;
      best_d = d;
    }
  }
  if (best_count < 40) {
    return;
  }
  // Refit on the inliers.
  Eigen::Vector3d mean = Eigen::Vector3d::Zero();
  int count = 0;
  for (const Eigen::Vector3d& p : points) {
    if (std::fabs(best_n.dot(p) - best_d) < 0.2) {
      mean += p;
      ++count;
    }
  }
  if (count < 40) {
    return;
  }
  mean /= static_cast<double>(count);
  Eigen::Matrix3d cov = Eigen::Matrix3d::Zero();
  for (const Eigen::Vector3d& p : points) {
    if (std::fabs(best_n.dot(p) - best_d) < 0.2) {
      const Eigen::Vector3d q = p - mean;
      cov += q * q.transpose();
    }
  }
  Eigen::SelfAdjointEigenSolver<Eigen::Matrix3d> solver(cov);
  Eigen::Vector3d n = solver.eigenvectors().col(0);
  if (n.dot(up) < 0.0) {
    n = -n;
  }
  if (n.dot(up) < 0.6) {
    return;
  }
  ground_normal_ = n;
  ground_d_ = n.dot(mean);
  ground_ok_ = std::fabs(ground_d_) > 0.2;
}

bool EpipolarVo::groundAffine(const cv::Point2f& current, const Eigen::Matrix3d& homography,
                              cv::Mat* affine) const {
  const auto project = [&](double u, double v, double* x, double* y) {
    const Eigen::Vector3d q = homography * Eigen::Vector3d(u, v, 1.0);
    if (std::fabs(q.z()) < 1e-9) {
      return false;
    }
    *x = q.x() / q.z();
    *y = q.y() / q.z();
    return true;
  };
  double x0, y0, xp, yp, xm, ym, xv, yv, xw, yw;
  if (!project(current.x, current.y, &x0, &y0) || !project(current.x + 0.5, current.y, &xp, &yp) ||
      !project(current.x - 0.5, current.y, &xm, &ym) || !project(current.x, current.y + 0.5, &xv, &yv) ||
      !project(current.x, current.y - 0.5, &xw, &yw)) {
    return false;
  }
  Eigen::Matrix2d A;
  A << (xp - xm), (xv - xw), (yp - ym), (yv - yw);
  if (!A.allFinite() || std::fabs(A.determinant()) < 1e-9) {
    return false;
  }
  const Eigen::Matrix2d Ai = A.inverse();
  // warpAffine maps destination to source; the patch coordinates are relative to its centre.
  const double cx = 6.0;
  const double cy = 6.0;
  const Eigen::Vector2d shift = Eigen::Vector2d(cx, cy) - Ai * Eigen::Vector2d(cx, cy);
  *affine = (cv::Mat_<double>(2, 3) << Ai(0, 0), Ai(0, 1), shift.x(), Ai(1, 0), Ai(1, 1), shift.y());
  return true;
}

bool EpipolarVo::process(const cv::Mat& left_gray, const cv::Mat& right_gray,
                         const Eigen::Matrix3d* predicted_R, double imu_weight, EpipolarVoFrame* out) {
  *out = EpipolarVoFrame();
  out->T_wc = Eigen::Matrix4d::Identity();
  if (left_gray.empty() || right_gray.empty() || left_gray.cols != right_gray.cols) {
    return false;
  }
  const auto features_started = std::chrono::steady_clock::now();
  std::vector<Feature> current = buildFeatures(left_gray, right_gray);
  out->detected = static_cast<int>(last_detected_);
  out->stereo = static_cast<int>(current.size());
  out->ms_features =
      std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - features_started).count();
  out->features = static_cast<int>(current.size());

  if (!have_prev_) {
    for (Feature& f : current) {
      f.track = next_track_++;
    }
    {
      WindowFrame wf;
      wf.T_wc = Eigen::Matrix4d::Identity();
      wf.step = 0.0;
      for (const Feature& f : current) {
        wf.observations.push_back({f.track, f.left, f.X});
      }
      window_.push_back(wf);
    }
    makeKeyframe(current, left_gray, Eigen::Matrix4d::Identity());
    prev_features_ = current;
    prev_left_ = left_gray.clone();
    prev_right_ = right_gray.clone();
    prev_T_wc_ = Eigen::Matrix4d::Identity();
    have_prev_ = true;
    frames_since_keyframe_ = 0;
    poses_.push_back(Eigen::Matrix4d::Identity());
    out->ok = current.size() >= options_.min_matches;
    out->initialised = false;
    out->T_wc = Eigen::Matrix4d::Identity();
    for (const Feature& f : current) {
      out->left_points.push_back(f.left);
      out->right_points.push_back(f.right);
    }
    return out->ok;
  }

  // Predicts the relative pose (current <- previous) and projects current features into
  // the previous image for NCC matching.
  Eigen::Matrix3d R_pred = Eigen::Matrix3d::Identity();
  Eigen::Vector3d t_pred = Eigen::Vector3d::Zero();
  if (have_rel_) {
    R_pred = prev_rel_.block<3, 3>(0, 0);
    t_pred = prev_rel_.block<3, 1>(0, 3);
  }
  if (predicted_R != nullptr) {
    R_pred = *predicted_R;
  }
  Eigen::Matrix4d T_pred = Eigen::Matrix4d::Identity();
  T_pred.block<3, 3>(0, 0) = R_pred;
  T_pred.block<3, 1>(0, 3) = t_pred;
  const Eigen::Matrix4d T_cur_prev = T_pred.inverse();

  const int n = static_cast<int>(current.size());
  std::vector<cv::Point2f> prev_pts, cur_pts;
  std::vector<Match> matches4;
  const double bf = options_.fx * options_.baseline;
  const int radius = options_.search_radius;
  const auto match_started = std::chrono::steady_clock::now();
  estimateGroundPlane(current);
  Eigen::Matrix3d ground_homography = Eigen::Matrix3d::Identity();
  if (ground_ok_) {
    ground_homography = K_eig_ *
                        (T_cur_prev.block<3, 3>(0, 0) +
                         T_cur_prev.block<3, 1>(0, 3) * (ground_normal_.transpose() / ground_d_)) *
                        K_inv_eig_;
  }

  if (!have_rel_ || need_bootstrap_) {
    // First pair (or after a failed frame): tracks with a KLT pyramid, forward-backward
    // checked, then attaches stereo observations.
    std::vector<cv::Point2f> from, to;
    from.reserve(prev_features_.size());
    for (const Feature& f : prev_features_) {
      if (f.disparity > 0.1f) {
        from.push_back(f.left);
      }
    }
    if (!from.empty()) {
      std::vector<cv::Point2f> back;
      std::vector<uchar> status, status_back;
      std::vector<float> err, err_back;
      const cv::TermCriteria criteria(cv::TermCriteria::COUNT | cv::TermCriteria::EPS, 30, 0.01);
      cv::calcOpticalFlowPyrLK(prev_left_, left_gray, from, to, status, err, cv::Size(31, 31), 4, criteria,
                               0, 1e-4);
      cv::calcOpticalFlowPyrLK(left_gray, prev_left_, to, back, status_back, err_back, cv::Size(31, 31), 4,
                               criteria, 0, 1e-4);
      std::size_t k = 0;
      std::size_t valid_index = 0;
      std::size_t klt_ok = 0, fb_ok = 0, stereo_ok = 0;
      for (const Feature& f : prev_features_) {
        if (f.disparity <= 0.1f) {
          continue;
        }
        if (k < status.size() && status[k]) {
          ++klt_ok;
        }
        if (k < status.size() && status[k] && k < status_back.size() && status_back[k] &&
            cv::norm(from[k] - back[k]) < 3.0) {
          ++fb_ok;
          const Feature* nearest = nullptr;
          float nearest_d2 = 49.0f;  // within 7 px
          for (const Feature& cf : current) {
            const float dx = cf.left.x - to[k].x;
            const float dy = cf.left.y - to[k].y;
            const float d2 = dx * dx + dy * dy;
            if (d2 < nearest_d2) {
              nearest_d2 = d2;
              nearest = &cf;
            }
          }
          if (nearest != nullptr && hammingDistance(nearest->desc.data(), f.desc.data(), 32) > 70) {
            nearest = nullptr;
          }
          if (nearest != nullptr) {
            for (Feature& cf : current) {
              if (&cf == nearest) {
                cf.track = f.track;
                break;
              }
            }
            prev_pts.push_back(from[k]);
            cur_pts.push_back(to[k]);
            Match m;
            m.prev_left = from[k];
            m.prev_right = f.right;
            m.cur_left = to[k];
            m.cur_right = nearest->right;
            matches4.push_back(m);
            ++stereo_ok;
            ++valid_index;
          }
        }
        ++k;
      }
      (void)valid_index;
    }
  } else {
  std::vector<cv::Point2f> found_prev(n), found_right(n);
  std::vector<unsigned char> found_ok(n, 0);
#pragma omp parallel for schedule(dynamic, 4)
  for (int i = 0; i < n; ++i) {
    const Feature& f = current[i];
    if (f.disparity <= 0.1f) {
      continue;
    }
    const double z = bf / f.disparity;
    const Eigen::Vector3d X((f.left.x - options_.cx) * z / options_.fx,
                            (f.left.y - options_.cy) * z / options_.fy, z);
    const Eigen::Vector3d Y = T_cur_prev.block<3, 3>(0, 0) * X + T_cur_prev.block<3, 1>(0, 3);
    if (Y.z() < 0.5) {
      continue;
    }
    const cv::Point2f predicted(static_cast<float>(options_.fx * Y.x() / Y.z() + options_.cx),
                                static_cast<float>(options_.fy * Y.y() / Y.z() + options_.cy));
    if (predicted.x < options_.half_patch || predicted.y < options_.half_patch ||
        predicted.x >= prev_left_.cols - options_.half_patch ||
        predicted.y >= prev_left_.rows - options_.half_patch) {
      continue;
    }
    const int px = static_cast<int>(std::lround(f.left.x));
    const int py = static_cast<int>(std::lround(f.left.y));
    if (px < options_.half_patch || py < options_.half_patch ||
        px + options_.half_patch >= left_gray.cols || py + options_.half_patch >= left_gray.rows) {
      continue;
    }
    cv::Mat patch;
    const int h = options_.half_patch;
    bool ground_feature = false;
    if (ground_ok_ && std::fabs(ground_normal_.dot(f.X) - ground_d_) < 0.30) {
      const int hs = 6;
      if (px >= hs + 1 && py >= hs + 1 && px + hs + 1 < left_gray.cols && py + hs + 1 < left_gray.rows) {
        cv::Mat source = left_gray(cv::Rect(px - hs, py - hs, 2 * hs + 1, 2 * hs + 1)).clone();
        cv::Mat affine;
        if (groundAffine(f.left, ground_homography, &affine)) {
          cv::warpAffine(source, patch, affine, source.size(), cv::INTER_LINEAR, cv::BORDER_REPLICATE);
          ground_feature = true;
        }
      }
    }
    if (!ground_feature) {
      if (px < h || py < h || px + h + 1 >= left_gray.cols || py + h + 1 >= left_gray.rows) {
        continue;
      }
      patch = left_gray(cv::Rect(px - h, py - h, 2 * h + 1, 2 * h + 1)).clone();
    }
    cv::Point2f found;
    double score = 0.0;
    if (!windowMatch(prev_left_, patch, predicted, 14, options_.half_patch, 0.65, 0.02, &found,
                     &score)) {
      continue;
    }
    // Previous frame's right observation of the same point.
    // Track identity from the nearest previous feature with a matching descriptor.
    const Feature* nearest = nullptr;
    int nearest_hamming = 256;
    for (const Feature& pf : prev_features_) {
      const float dx = pf.left.x - found.x;
      const float dy = pf.left.y - found.y;
      if (dx * dx + dy * dy > 100.0f) {
        continue;
      }
      const int dist = hammingDistance(pf.desc.data(), current[i].desc.data(), 32);
      if (dist < nearest_hamming) {
        nearest_hamming = dist;
        nearest = &pf;
      }
    }
    if (nearest == nullptr || nearest_hamming > 70) {
      current[i].track = -1;
      found_ok[i] = 0;
      continue;
    }
    current[i].track = nearest->track;
    found_prev[i] = found;
    found_right[i] = nearest->right;
    found_ok[i] = 1;
  }
  for (int i = 0; i < n; ++i) {
    if (!found_ok[i]) {
      continue;
    }
    prev_pts.push_back(found_prev[i]);
    cur_pts.push_back(current[i].left);
    Match m;
    m.prev_left = found_prev[i];
    m.prev_right = found_right[i];
    m.cur_left = current[i].left;
    m.cur_right = current[i].right;
    matches4.push_back(m);
  }
  }
  out->ms_match =
      std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - match_started).count();
  for (Feature& f : current) {
    if (f.track < 0) {
      f.track = next_track_++;
    }
  }
  out->matches = static_cast<int>(cur_pts.size());
  out->prev_left_points.clear();
  out->prev_left_points.reserve(prev_pts.size());
  for (const cv::Point2f& p : cur_pts) {
    out->left_points.push_back(p);
  }
  for (const cv::Point2f& p : prev_pts) {
    out->prev_left_points.push_back(p);
  }
  // Filled outside the parallel matching section.
  out->right_points.clear();
  for (const Match& m : matches4) {
    out->right_points.push_back(m.cur_right);
  }
  {
    double flow = 0.0;
    for (std::size_t k = 0; k < cur_pts.size(); ++k) {
      flow += cv::norm(cur_pts[k] - prev_pts[k]);
    }
    out->mean_flow = cur_pts.empty() ? 0.0 : flow / cur_pts.size();
  }
  // Parked detection: low mean flow yields an identity pose.
  const bool stationary = (out->mean_flow < options_.stationary_flow && cur_pts.size() >= 30);
  out->stationary = stationary;

  const auto pose_started = std::chrono::steady_clock::now();
  Eigen::Matrix3d R = R_pred;
  Eigen::Vector3d t = t_pred;
  double scale = 0.0;
  bool matched = false;
  std::vector<unsigned char> mask;
  if (!stationary && matches4.size() >= options_.min_matches) {
    Eigen::Matrix3d R3 = Eigen::Matrix3d::Identity();
    Eigen::Vector3d t3 = Eigen::Vector3d::Zero();
    if (poseFromStereo(matches4, &R3, &t3, &mask)) {
      int inlier_count = 0;
      for (unsigned char v : mask) {
        inlier_count += v ? 1 : 0;
      }
      out->inliers = inlier_count;
      const double metric = t3.norm();
      if (metric > 1e-6) {
        // Point-to-epipolar-line refinement initialised from the metric 3-D pose.
        Eigen::Matrix3d Rr = R3;
        Eigen::Vector3d th = t3 / metric;
        refinePose(prev_pts, cur_pts, mask, &Rr, &th);
        R = Rr;
        t = th;
        std::vector<Match> inlier_matches;
        inlier_matches.reserve(matches4.size());
        for (std::size_t k = 0; k < matches4.size(); ++k) {
          if (k < mask.size() && mask[k]) {
            inlier_matches.push_back(matches4[k]);
          }
        }
        const double s_line = estimateScale(inlier_matches, R, t, last_scale_);
        const double s_depth = estimateScaleDepth(inlier_matches, R, t);
        out->scale_line = s_line;
        out->scale_depth = s_depth;
        // Chooses the scale estimate: depth-based, or line-based when they agree.
        double s_use = (s_depth > 0.0) ? s_depth : metric;
        if (s_line > 0.0 && s_use > 0.0 && s_line < 1.5 * s_use && s_line > s_use / 1.5) {
          s_use = s_line;
        }
        scale = s_use;
        out->scale_pairs = static_cast<int>(inlier_matches.size());
        matched = scale > 0.0 && scale < 50.0;
      }
    }
  }
  if (!matched) {
    if (stationary) {
      R = Eigen::Matrix3d::Identity();
      t = Eigen::Vector3d::Zero();
      scale = 0.0;
    } else {
      // Constant-velocity extrapolation when the frame cannot be estimated.
      R = R_pred;
      t = t_pred;
      scale = have_rel_ ? prev_rel_.block<3, 1>(0, 3).norm() : 0.0;
      if (scale <= 0.0) {
        t = Eigen::Vector3d::Zero();
      } else {
        t = t_pred / std::max(1e-9, t_pred.norm());
      }
    }
    out->ok = false;
  } else {
    out->ok = true;
    last_scale_ = scale;
  }
  if (options_.epipolar_mask && matched) {
    // Gates matches on point-to-epipolar-line residual of the final pose.
    const Eigen::Matrix3d F =
        K_inv_eig_.transpose() * skew(t) * R * K_inv_eig_;
    std::vector<cv::Point2f> filtered_prev;
    std::vector<cv::Point2f> filtered_cur;
    std::vector<cv::Point2f> filtered_right;
    filtered_prev.reserve(matches4.size());
    filtered_cur.reserve(matches4.size());
    filtered_right.reserve(matches4.size());
    for (const Match& m : matches4) {
      const Eigen::Vector3d x1(m.prev_left.x, m.prev_left.y, 1.0);
      const Eigen::Vector3d x2(m.cur_left.x, m.cur_left.y, 1.0);
      const Eigen::Vector3d l2 = F * x1;
      const Eigen::Vector3d l1 = F.transpose() * x2;
      const double n2 = std::sqrt(l2.x() * l2.x() + l2.y() * l2.y());
      const double n1 = std::sqrt(l1.x() * l1.x() + l1.y() * l1.y());
      const double r2 = n2 > 1e-12 ? std::fabs(x2.dot(l2)) / n2 : 0.0;
      const double r1 = n1 > 1e-12 ? std::fabs(x1.dot(l1)) / n1 : 0.0;
      if (std::max(r1, r2) <= options_.epipolar_mask_px) {
        filtered_prev.push_back(m.prev_left);
        filtered_cur.push_back(m.cur_left);
        filtered_right.push_back(m.cur_right);
      }
    }
    out->prev_left_points = std::move(filtered_prev);
    out->left_points = std::move(filtered_cur);
    out->right_points = std::move(filtered_right);
    out->matches = static_cast<int>(out->left_points.size());
    double flow = 0.0;
    for (std::size_t k = 0; k < out->left_points.size(); ++k) {
      flow += cv::norm(out->left_points[k] - out->prev_left_points[k]);
    }
    out->mean_flow = out->left_points.empty() ? 0.0 : flow / out->left_points.size();
    out->ok = out->ok && out->left_points.size() >= options_.min_matches;
  }
  need_bootstrap_ = !out->ok;
  // poseFromStereo returns the point transform prev -> cur; the camera relative pose
  // current <- previous is its inverse.
  const Eigen::Matrix3d R_point_vo = R;
  out->delta_R_vo = R_point_vo.transpose();
  out->scale = scale;
  out->rotation_deg = logSO3(R).norm() * 180.0 / kPi;
  out->ms_pose =
      std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - pose_started).count();

  // Blends the gyro rotation into the camera relative rotation (current <- previous).
  Eigen::Matrix3d R_cam = R.transpose();
  if (predicted_R != nullptr && imu_weight > 0.0) {
    const Eigen::Matrix3d correction = R_cam.transpose() * (*predicted_R);
    Eigen::AngleAxisd aa(correction);
    R_cam = R_cam * Eigen::AngleAxisd(aa.angle() * std::max(0.0, std::min(1.0, imu_weight)), aa.axis())
                        .toRotationMatrix();
  }
  out->delta_R = R_cam;
  out->delta_t = -R_cam * (scale * t);

  Eigen::Matrix4d T_rel = Eigen::Matrix4d::Identity();
  T_rel.block<3, 3>(0, 0) = R_cam;
  T_rel.block<3, 1>(0, 3) = out->delta_t;
  // Constant-velocity prediction from the previous relative pose for the PnP;
  // identity on the first pair.
  const Eigen::Matrix4d T_wc_relative = prev_T_wc_ * T_rel;
  const Eigen::Matrix4d T_wc_predicted = have_pnp_rel_ ? prev_T_wc_ * prev_pnp_rel_ : prev_T_wc_;
  Eigen::Matrix4d T_wc;
  int pnp_inliers = 0;
  const auto pnp_started = std::chrono::steady_clock::now();
  bool pnp_ok = !stationary && keyframeLocalise(left_gray, T_wc_predicted, &T_wc, &pnp_inliers);
  if (pnp_ok && !have_output_shift_) {
    // Gauge offset applied to the published trajectory at the first PnP.
    output_shift_ = T_wc_relative * T_wc.inverse();
    have_output_shift_ = output_shift_.allFinite();
  }
  out->ms_pnp =
      std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - pnp_started).count();
  const Eigen::Matrix4d T_wc_prev = prev_T_wc_;
  prev_T_wc_ = pnp_ok ? T_wc : T_wc_relative;
  out->pnp_inliers = pnp_inliers;
  if (!prev_T_wc_.allFinite()) {
    prev_T_wc_ = Eigen::Matrix4d::Identity();
  }
  if (pnp_ok) {
    prev_pnp_rel_ = T_wc_prev.inverse() * prev_T_wc_;
    have_pnp_rel_ = prev_pnp_rel_.allFinite();
  }
  prev_rel_ = T_rel;
  have_rel_ = true;
  // Odometry's internal pose; the window correction applies to the output only.
  Eigen::Matrix4d frame_out = prev_T_wc_;
  // Sliding-window point-line adjustment over the last window_frames frames.
  {
    // Window mirrors the processed frames, including parked ones.
    WindowFrame wf;
    wf.T_wc = prev_T_wc_;
    if (!window_.empty()) {
      const Eigen::Vector3d step = (window_.back().T_wc.inverse() * prev_T_wc_).block<3, 1>(0, 3);
      wf.step = stationary ? 0.0 : step.norm();
    }
    wf.left = left_gray;
    for (const Feature& f : current) {
      wf.observations.push_back({f.track, f.left, f.X});
    }
    const int window_frames = std::max(3, options_.window_frames);
    window_.push_back(wf);
    while (window_.size() > static_cast<std::size_t>(window_frames)) {
      window_.pop_front();
    }
    // Runs the window adjustment every window_frames frames, correcting the current pose only.
    if (!stationary && options_.window_mode != 2 && wf.step > 0.02) {
      ++frames_since_ba_;
      if (window_.size() == static_cast<std::size_t>(window_frames) &&
          (frames_since_ba_ % window_frames) == 0) {
        std::vector<WindowFrame> frames(window_.begin(), window_.end());
        if (window_ba_->optimise(&frames)) {
          // Output-only correction; the odometry stays uncorrected.
          frame_out = frames.back().T_wc;
          // Restores the uncorrected pose in the window to mirror the odometry.
          frames.back().T_wc = prev_T_wc_;
          window_.assign(frames.begin(), frames.end());
        }
      }
    }
  }
  // Refreshes the PnP keyframe after the configured translation or rotation threshold.
  bool refresh_keyframe = keyframe_left_.empty();
  if (!refresh_keyframe) {
    const Eigen::Matrix4d delta = T_wc_keyframe_.inverse() * prev_T_wc_;
    refresh_keyframe = delta.block<3, 1>(0, 3).norm() > options_.keyframe_distance ||
                       Eigen::AngleAxisd(delta.block<3, 3>(0, 0)).angle() > options_.keyframe_angle;
  }
  if (refresh_keyframe) {
    makeKeyframe(current, left_gray, prev_T_wc_);
    frames_since_keyframe_ = 0;
  }
  const Eigen::Matrix4d frame_published = have_output_shift_ ? output_shift_ * frame_out : frame_out;
  out->T_wc = frame_published;
  poses_.push_back(frame_published);
  prev_features_ = current;
  prev_left_ = left_gray.clone();
  prev_right_ = right_gray.clone();
  return true;
}


std::vector<EpipolarTrack> EpipolarVo::tracks() const {
  std::vector<EpipolarTrack> out;
  out.reserve(prev_features_.size());
  for (const Feature& f : prev_features_) {
    if (f.track >= 0) {
      out.push_back(EpipolarTrack{f.track, f.left});
    }
  }
  return out;
}

}  // namespace gio
