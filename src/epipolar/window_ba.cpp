#include "epipolar/window_ba.h"

#include <Eigen/Cholesky>
#include <Eigen/Geometry>
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <map>
#include <opencv2/imgproc.hpp>

namespace gio {
namespace {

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

/// Local 2-D NCC search for a multi-frame match around a predicted point.
bool localNccSearch(const cv::Mat& image, const cv::Mat& patch, const cv::Point2f& center,
                    int radius, double min_score, double margin, cv::Point2f* found,
                    double* score_out) {
  const int cx = static_cast<int>(std::lround(center.x));
  const int cy = static_cast<int>(std::lround(center.y));
  const int half = patch.cols / 2;
  const int x0 = cx - radius;
  const int y0 = cy - radius;
  if (x0 - half < 0 || y0 - half < 0 || x0 + 2 * radius + half >= image.cols ||
      y0 + 2 * radius + half >= image.rows) {
    return false;
  }
  cv::Mat window =
      image(cv::Rect(x0 - half, y0 - half, 2 * radius + 1 + 2 * half, 2 * radius + 1 + 2 * half));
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

Eigen::Matrix4d stepTransform(const Eigen::Matrix3d& R, const Eigen::Vector3d& direction, double length) {
  Eigen::Matrix4d T = Eigen::Matrix4d::Identity();
  T.block<3, 3>(0, 0) = R;
  T.block<3, 1>(0, 3) = length * direction;
  return T;
}

}  // namespace

WindowBa::WindowBa(double fx, double fy, double cx, double cy) : fx_(fx), fy_(fy), cx_(cx), cy_(cy) {
  K_ << fx_, 0.0, cx_, 0.0, fy_, cy_, 0.0, 0.0, 1.0;
  K_inv_ = K_.inverse();
}

bool WindowBa::optimise(std::vector<WindowFrame>* frames) const {
  if (frames == nullptr || frames->size() < 3) {
    return false;
  }
  const int n_frames = static_cast<int>(frames->size());
  const int n_motions = n_frames - 1;
  const int n_scales = n_frames - 2;  // one relative length per later motion
  const int n_vars = 5 * n_motions + n_scales;

  std::vector<double> steps(static_cast<std::size_t>(n_motions));
  for (int k = 0; k < n_motions; ++k) {
    steps[static_cast<std::size_t>(k)] = (*frames)[static_cast<std::size_t>(k + 1)].step;
    if (!(steps[static_cast<std::size_t>(k)] > 1e-4)) {
      return false;
    }
  }
  std::vector<Eigen::Matrix4d> odom(static_cast<std::size_t>(n_motions));
  for (int k = 0; k < n_motions; ++k) {
    odom[static_cast<std::size_t>(k)] = (*frames)[static_cast<std::size_t>(k)].T_wc.inverse() *
                                       (*frames)[static_cast<std::size_t>(k + 1)].T_wc;
  }

  // State parameterisation: 5 DoF per consecutive motion plus one relative length per
  // motion after the first.
  struct State {
    std::vector<Eigen::Matrix3d> R;
    std::vector<Eigen::Vector3d> d;
    std::vector<double> rho;  // log of step k (k >= 1) relative to step 0
    double length(int k) const {
      return (k == 0) ? 1.0 : std::exp(rho[static_cast<std::size_t>(k - 1)]);
    }
  };
  State state;
  state.R.reserve(static_cast<std::size_t>(n_motions));
  state.d.reserve(static_cast<std::size_t>(n_motions));
  for (int k = 0; k < n_motions; ++k) {
    const Eigen::Matrix4d& T = odom[static_cast<std::size_t>(k)];
    const Eigen::Vector3d t = T.block<3, 1>(0, 3);
    if (t.norm() < 1e-6) {
      return false;
    }
    state.R.push_back(T.block<3, 3>(0, 0));
    state.d.push_back(t.normalized());
  }
  state.rho.reserve(static_cast<std::size_t>(n_scales));
  for (int k = 1; k < n_motions; ++k) {
    state.rho.push_back(std::log(steps[static_cast<std::size_t>(k)] /
                                 steps[static_cast<std::size_t>(0)]));
  }

  struct Edge {
    int a = 0;
    int b = 0;
    cv::Point2f xa, xb;
  };
  std::vector<Edge> edges;
  // Consecutive edges from the track ids; a track that skipped a frame has no edge there.
  std::map<int, std::vector<std::pair<int, WindowObservation>>> tracks;
  for (int i = 0; i < n_frames; ++i) {
    for (const WindowObservation& o : (*frames)[static_cast<std::size_t>(i)].observations) {
      if (o.track >= 0) {
        tracks[o.track].push_back({i, o});
      }
    }
  }
  for (auto& entry : tracks) {
    std::vector<std::pair<int, WindowObservation>>& obs = entry.second;
    std::sort(obs.begin(), obs.end(),
              [](const std::pair<int, WindowObservation>& p,
                 const std::pair<int, WindowObservation>& q) { return p.first < q.first; });
    for (std::size_t i = 0; i + 1 < obs.size(); ++i) {
      if (obs[i + 1].first == obs[i].first + 1) {
        edges.push_back({obs[i].first, obs[i + 1].first, obs[i].second.point,
                         obs[i + 1].second.point});
      }
    }
  }
  // Direct NCC matching for dependent pairs (i, j), j >= i + 2.
  for (int a = 0; a + 2 < n_frames; ++a) {
    const WindowFrame& source_frame = (*frames)[static_cast<std::size_t>(a)];
    if (source_frame.left.empty()) {
      continue;
    }
    const std::vector<WindowObservation>& source = source_frame.observations;
    const std::size_t stride = std::max<std::size_t>(1, source.size() / 500);
    const int half = 6;
    for (int b = a + 2; b < n_frames; ++b) {
      const WindowFrame& target_frame = (*frames)[static_cast<std::size_t>(b)];
      if (target_frame.left.empty()) {
        continue;
      }
      const Eigen::Matrix4d T_ba =
          target_frame.T_wc.inverse() * source_frame.T_wc;  // frame a -> frame b
      for (std::size_t i = 0; i < source.size(); i += stride) {
        const WindowObservation& o = source[i];
        if (o.track < 0 || o.X.z() < 0.5 || o.X.z() > 80.0) {
          continue;
        }
        const Eigen::Vector3d Xb = T_ba.block<3, 3>(0, 0) * o.X + T_ba.block<3, 1>(0, 3);
        if (Xb.z() < 0.5) {
          continue;
        }
        const cv::Point2f predicted(static_cast<float>(fx_ * Xb.x() / Xb.z() + cx_),
                                    static_cast<float>(fy_ * Xb.y() / Xb.z() + cy_));
        if (o.point.x < half || o.point.y < half || o.point.x >= source_frame.left.cols - half ||
            o.point.y >= source_frame.left.rows - half) {
          continue;
        }
        cv::Mat patch;
        cv::getRectSubPix(source_frame.left, cv::Size(2 * half + 1, 2 * half + 1), o.point, patch);
        cv::Point2f found;
        double score = 0.0;
        if (localNccSearch(target_frame.left, patch, predicted, 10, 0.65, 0.02, &found, &score)) {
          edges.push_back({a, b, o.point, found});
        }
      }
    }
  }
  if (edges.size() < 20) {
    return false;
  }
  if (edges.size() > max_edges) {
    const std::size_t stride = (edges.size() + max_edges - 1) / max_edges;
    std::vector<Edge> reduced;
    for (std::size_t i = 0; i < edges.size(); i += stride) {
      reduced.push_back(edges[i]);
    }
    edges.swap(reduced);
  }

  const auto compose = [&](const State& st, int a, int b, Eigen::Matrix4d* T) {
    Eigen::Matrix4d M = Eigen::Matrix4d::Identity();
    for (int k = a; k < b; ++k) {
      M = M * stepTransform(st.R[static_cast<std::size_t>(k)],
                            st.d[static_cast<std::size_t>(k)], st.length(k));
    }
    *T = M;
  };
  const auto evaluate = [&](const State& st, const Edge& e, double* ra, double* rb) {
    Eigen::Matrix4d T;
    compose(st, e.a, e.b, &T);
    const Eigen::Matrix3d F = K_inv_.transpose() * skew(Eigen::Vector3d(T.block<3, 1>(0, 3))) *
                              T.block<3, 3>(0, 0) * K_inv_;
    const Eigen::Vector3d xa(e.xa.x, e.xa.y, 1.0);
    const Eigen::Vector3d xb(e.xb.x, e.xb.y, 1.0);
    // Epipolar line parameters in frames a and b.
    const Eigen::Vector3d la = F * xb;
    const double na = std::sqrt(la.x() * la.x() + la.y() * la.y());
    const Eigen::Vector3d lb = F.transpose() * xa;
    const double nb = std::sqrt(lb.x() * lb.x() + lb.y() * lb.y());
    *ra = na > 1e-12 ? xa.dot(la) / na : 0.0;
    *rb = nb > 1e-12 ? xb.dot(lb) / nb : 0.0;
  };
  const auto cost = [&](const State& st) {
    double c = 0.0;
    for (const Edge& e : edges) {
      double ra = 0.0, rb = 0.0;
      evaluate(st, e, &ra, &rb);
      c += tukeyCost(ra, tukey_px) + tukeyCost(rb, tukey_px);
    }
    return c;
  };

  double current = cost(state);
  const State initial = state;
  const double initial_cost = current;
  double lambda = 1e-3;
  const double h = 1e-5;
  for (int iteration = 0; iteration < max_iterations; ++iteration) {
    Eigen::MatrixXd H = Eigen::MatrixXd::Zero(n_vars, n_vars);
    Eigen::VectorXd g = Eigen::VectorXd::Zero(n_vars);
    std::vector<Eigen::Vector3d> tangent_a(static_cast<std::size_t>(n_motions));
    std::vector<Eigen::Vector3d> tangent_b(static_cast<std::size_t>(n_motions));
    for (int k = 0; k < n_motions; ++k) {
      const Eigen::Vector3d& d = state.d[static_cast<std::size_t>(k)];
      tangent_a[static_cast<std::size_t>(k)] = d.unitOrthogonal();
      tangent_b[static_cast<std::size_t>(k)] =
          d.cross(tangent_a[static_cast<std::size_t>(k)]).normalized();
    }
    for (const Edge& e : edges) {
      double ra = 0.0, rb = 0.0;
      evaluate(state, e, &ra, &rb);
      std::vector<double> Ja(static_cast<std::size_t>(n_vars), 0.0);
      std::vector<double> Jb(static_cast<std::size_t>(n_vars), 0.0);
      for (int p = 0; p < n_vars; ++p) {
        State t = state;
        if (p < 5 * n_motions) {
          const int k = p / 5;
          const int component = p % 5;
          if (component < 3) {
            Eigen::Vector3d w = Eigen::Vector3d::Zero();
            w[component] = h;
            t.R[static_cast<std::size_t>(k)] =
                expSO3(w) * state.R[static_cast<std::size_t>(k)];
          } else {
            t.d[static_cast<std::size_t>(k)] =
                (state.d[static_cast<std::size_t>(k)] +
                 (component == 3 ? tangent_a[static_cast<std::size_t>(k)]
                                 : tangent_b[static_cast<std::size_t>(k)]) *
                     h)
                    .normalized();
          }
        } else {
          t.rho[static_cast<std::size_t>(p - 5 * n_motions)] += h;
        }
        double pa = 0.0, pb = 0.0;
        evaluate(t, e, &pa, &pb);
        Ja[static_cast<std::size_t>(p)] = (pa - ra) / h;
        Jb[static_cast<std::size_t>(p)] = (pb - rb) / h;
      }
      const double wa = tukeyWeight(ra, tukey_px);
      const double wb = tukeyWeight(rb, tukey_px);
      for (int p = 0; p < n_vars; ++p) {
        g(p) += wa * Ja[static_cast<std::size_t>(p)] * ra +
                wb * Jb[static_cast<std::size_t>(p)] * rb;
        for (int q = 0; q < n_vars; ++q) {
          H(p, q) += wa * Ja[static_cast<std::size_t>(p)] * Ja[static_cast<std::size_t>(q)] +
                     wb * Jb[static_cast<std::size_t>(p)] * Jb[static_cast<std::size_t>(q)];
        }
      }
    }
    for (int p = 0; p < n_vars; ++p) {
      H(p, p) += lambda * (1.0 + H(p, p));
    }
    const Eigen::VectorXd delta = H.ldlt().solve(-g);
    if (!delta.allFinite()) {
      break;
    }
    const auto clamp_norm = [](Eigen::Vector3d v, double limit) {
      const double n = v.norm();
      return (n > limit) ? Eigen::Vector3d(v * (limit / n)) : v;
    };
    State trial = state;
    for (int k = 0; k < n_motions; ++k) {
      trial.R[static_cast<std::size_t>(k)] =
          expSO3(clamp_norm(delta.segment<3>(5 * k), 0.05)) * state.R[static_cast<std::size_t>(k)];
      trial.d[static_cast<std::size_t>(k)] =
          (state.d[static_cast<std::size_t>(k)] +
           delta(5 * k + 3) * tangent_a[static_cast<std::size_t>(k)] +
           delta(5 * k + 4) * tangent_b[static_cast<std::size_t>(k)])
              .normalized();
    }
    for (int s = 0; s < n_scales; ++s) {
      const double step = std::min(std::max(delta(5 * n_motions + s), -0.25), 0.25);
      trial.rho[static_cast<std::size_t>(s)] =
          std::min(std::max(state.rho[static_cast<std::size_t>(s)] + step, std::log(0.2)),
                   std::log(5.0));
    }
    const double next = cost(trial);
    if (next < current) {
      state = trial;
      current = next;
      lambda = std::max(1e-7, lambda * 0.3);
    } else {
      lambda *= 10.0;
    }
  }

  Eigen::Matrix4d T_out = (*frames)[0].T_wc;
  for (int k = 0; k < n_motions; ++k) {
    T_out = T_out * stepTransform(state.R[static_cast<std::size_t>(k)],
                                  state.d[static_cast<std::size_t>(k)],
                                  steps[static_cast<std::size_t>(k)]);
  }
  if (std::getenv("GIO_WINDOW_DEBUG") != nullptr) {
    constexpr double kPi = 3.14159265358979323846;
    const auto angle_deg = [kPi](const Eigen::Matrix3d& R) {
      return Eigen::AngleAxisd(R).angle() * 180.0 / kPi;
    };
    const auto dir_deg = [kPi](const Eigen::Vector3d& a, const Eigen::Vector3d& b) {
      return std::atan2(a.cross(b).norm(), a.dot(b)) * 180.0 / kPi;
    };
    double dr_max = 0.0;
    double dt_max = 0.0;
    for (int k = 0; k < n_motions; ++k) {
      dr_max = std::max(dr_max, angle_deg(initial.R[static_cast<std::size_t>(k)].transpose() *
                                          state.R[static_cast<std::size_t>(k)]));
      dt_max = std::max(dt_max, dir_deg(initial.d[static_cast<std::size_t>(k)],
                                        state.d[static_cast<std::size_t>(k)]));
    }
    const Eigen::Matrix4d delta = (*frames)[n_frames - 1].T_wc.inverse() * T_out;
    std::size_t consecutive = 0;
    std::size_t dependent = 0;
    double inliers = 0.0;
    double abs_residual = 0.0;
    for (const Edge& e : edges) {
      if (e.b == e.a + 1) {
        ++consecutive;
      } else {
        ++dependent;
      }
      double ra = 0.0, rb = 0.0;
      evaluate(state, e, &ra, &rb);
      const double mean = 0.5 * (std::fabs(ra) + std::fabs(rb));
      abs_residual += mean;
      if (mean <= tukey_px) {
        inliers += 1.0;
      }
    }
    const double rho_lo = n_scales > 0 ? state.rho.front() : 0.0;
    const double rho_hi = n_scales > 0 ? state.rho.back() : 0.0;
    std::fprintf(stderr,
                 "ba N %d edges %zu (consec %zu dep %zu) vars %d cost %.2f->%.2f rho %.3f..%.3f "
                 "dR %.2f deg dt %.2f deg dpos %.3f m dang %.2f deg in %.2f res %.2f\n",
                 n_frames, edges.size(), consecutive, dependent, n_vars, initial_cost, current,
                 rho_lo, rho_hi, dr_max, dt_max, delta.block<3, 1>(0, 3).norm(),
                 angle_deg(delta.block<3, 3>(0, 0)),
                 edges.empty() ? 0.0 : inliers / static_cast<double>(edges.size()),
                 edges.empty() ? 0.0 : abs_residual / static_cast<double>(edges.size()));
  }
  (*frames)[static_cast<std::size_t>(n_frames - 1)].T_wc = T_out;
  return true;
}

}  // namespace gio
