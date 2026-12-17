// Integer least-squares search for double-difference carrier ambiguities (LAMBDA/MLAMBDA).
// Based on RTKLIB src/lambda.c, (c) 2007-2020 T. Takasu, BSD-2-Clause; license in thirdparty/licenses/.
#pragma once

#include <Eigen/Dense>

#include <algorithm>
#include <cmath>
#include <vector>

namespace gio {

struct LambdaResult {
  bool ok = false;
  Eigen::VectorXd best;    ///< best integer solution, cycles
  Eigen::VectorXd second;  ///< second-best integer solution, cycles
  double best_residual = 0.0;
  double second_residual = 0.0;
  double ratio = 0.0;  ///< second / best; larger is more confident
};

namespace lambda_detail {

inline double roundCycle(double x) { return std::floor(x + 0.5); }

inline double sign(double x) { return x <= 0.0 ? -1.0 : 1.0; }

inline void swapColumns(Eigen::MatrixXd* matrix, int a, int b) {
  matrix->col(a).swap(matrix->col(b));
}

/// LD factorization of Q = L' * diag(D) * L with unit lower-triangular L.
inline bool ldFactor(const Eigen::MatrixXd& q, Eigen::MatrixXd* l, Eigen::VectorXd* d) {
  const int n = static_cast<int>(q.rows());
  Eigen::MatrixXd a = q;
  *l = Eigen::MatrixXd::Zero(n, n);
  *d = Eigen::VectorXd::Zero(n);
  for (int i = n - 1; i >= 0; --i) {
    if (a(i, i) <= 0.0) return false;
    (*d)(i) = a(i, i);
    const double root = std::sqrt((*d)(i));
    for (int j = 0; j <= i; ++j) (*l)(i, j) = a(i, j) / root;
    for (int j = 0; j <= i - 1; ++j) {
      for (int k = 0; k <= j; ++k) {
        a(j, k) -= (*l)(i, k) * (*l)(i, j);
      }
    }
    for (int j = 0; j <= i; ++j) (*l)(i, j) /= (*l)(i, i);
  }
  if (!l->allFinite() || !d->allFinite()) return false;
  return true;
}

inline void gaussTransform(int n, Eigen::MatrixXd* l, Eigen::MatrixXd* z, int i, int j) {
  const int mu = static_cast<int>(roundCycle((*l)(i, j)));
  if (mu == 0) return;
  for (int k = i; k < n; ++k) (*l)(k, j) -= static_cast<double>(mu) * (*l)(k, i);
  for (int k = 0; k < n; ++k) (*z)(k, j) -= static_cast<double>(mu) * (*z)(k, i);
}

inline void permute(int n, Eigen::MatrixXd* l, Eigen::VectorXd* d, int j, double delta,
                    Eigen::MatrixXd* z) {
  const double eta = (*d)(j) / delta;
  const double lambda = (*d)(j + 1) * (*l)(j + 1, j) / delta;
  (*d)(j) = eta * (*d)(j + 1);
  (*d)(j + 1) = delta;
  for (int k = 0; k <= j - 1; ++k) {
    const double a0 = (*l)(j, k);
    const double a1 = (*l)(j + 1, k);
    (*l)(j, k) = -(*l)(j + 1, j) * a0 + a1;
    (*l)(j + 1, k) = eta * a0 + lambda * a1;
  }
  (*l)(j + 1, j) = lambda;
  for (int k = j + 2; k < n; ++k) {
    std::swap((*l)(k, j), (*l)(k, j + 1));
  }
  swapColumns(z, j, j + 1);
}

inline void reduce(int n, Eigen::MatrixXd* l, Eigen::VectorXd* d, Eigen::MatrixXd* z) {
  int j = n - 2;
  int k = n - 2;
  while (j >= 0) {
    if (j <= k) {
      for (int i = j + 1; i < n; ++i) gaussTransform(n, l, z, i, j);
    }
    const double delta = (*d)(j) + (*l)(j + 1, j) * (*l)(j + 1, j) * (*d)(j + 1);
    if (delta + 1e-6 < (*d)(j + 1)) {
      permute(n, l, d, j, delta, z);
      k = j;
      j = n - 2;
    } else {
      --j;
    }
  }
}

/// MLAMBDA search.  `zs` is the reduced float vector, and L/D describe the reduced covariance.
inline int search(int n, int m, const Eigen::MatrixXd& l, const Eigen::VectorXd& d,
                  const Eigen::VectorXd& zs, Eigen::MatrixXd* zn, Eigen::VectorXd* s) {
  constexpr int kLoopMax = 10000;
  int nn = 0;
  int imax = 0;
  double max_distance = 1e99;
  Eigen::MatrixXd ss = Eigen::MatrixXd::Zero(n, n);
  Eigen::VectorXd dist = Eigen::VectorXd::Zero(n);
  Eigen::VectorXd zb = Eigen::VectorXd::Zero(n);
  Eigen::VectorXd z = Eigen::VectorXd::Zero(n);
  Eigen::VectorXd step = Eigen::VectorXd::Zero(n);
  int k = n - 1;
  dist(k) = 0.0;
  zb(k) = zs(k);
  z(k) = roundCycle(zb(k));
  double y = zb(k) - z(k);
  step(k) = sign(y);
  int c = 0;
  for (; c < kLoopMax; ++c) {
    const double new_distance = dist(k) + y * y / d(k);
    if (new_distance < max_distance) {
      if (k != 0) {
        --k;
        dist(k) = new_distance;
        for (int i = 0; i <= k; ++i) {
          ss(k, i) = ss(k + 1, i) + (z(k + 1) - zb(k + 1)) * l(k + 1, i);
        }
        zb(k) = zs(k) + ss(k, k);
        z(k) = roundCycle(zb(k));
        y = zb(k) - z(k);
        step(k) = sign(y);
      } else {
        if (nn < m) {
          if (nn == 0 || new_distance > (*s)(imax)) imax = nn;
          zn->col(nn) = z;
          (*s)(nn) = new_distance;
          ++nn;
        } else {
          if (new_distance < (*s)(imax)) {
            zn->col(imax) = z;
            (*s)(imax) = new_distance;
            imax = 0;
            for (int i = 0; i < m; ++i) {
              if ((*s)(imax) < (*s)(i)) imax = i;
            }
          }
          // Refresh the search radius from the current candidates.
          max_distance = (*s)(imax);
        }
        z(0) += step(0);
        y = zb(0) - z(0);
        step(0) = -step(0) - sign(step(0));
      }
    } else {
      if (k == n - 1) break;
      ++k;
      z(k) += step(k);
      y = zb(k) - z(k);
      step(k) = -step(k) - sign(step(k));
    }
  }
  if (c >= kLoopMax) return -2;
  if (nn < m) return -1;
  for (int i = 0; i < m - 1; ++i) {
    for (int j = i + 1; j < m; ++j) {
      if ((*s)(i) <= (*s)(j)) continue;
      std::swap((*s)(i), (*s)(j));
      for (int kk = 0; kk < n; ++kk) std::swap((*zn)(kk, i), (*zn)(kk, j));
    }
  }
  return 0;
}

}  // namespace lambda_detail

/// Solve the integer least-squares problem min ||a - N||^2_Q for two integer candidates.
inline LambdaResult resolveIntegerAmbiguities(const Eigen::VectorXd& value,
                                               const Eigen::MatrixXd& covariance) {
  LambdaResult result;
  const int n = static_cast<int>(value.size());
  if (n <= 0 || covariance.rows() != n || covariance.cols() != n) return result;
  Eigen::MatrixXd l;
  Eigen::VectorXd d;
  if (!lambda_detail::ldFactor(covariance, &l, &d)) return result;
  Eigen::MatrixXd z = Eigen::MatrixXd::Identity(n, n);
  lambda_detail::reduce(n, &l, &d, &z);
  const Eigen::VectorXd reduced = z.transpose() * value;
  Eigen::MatrixXd fixed_reduced = Eigen::MatrixXd::Zero(n, 2);
  Eigen::VectorXd residuals = Eigen::VectorXd::Zero(2);
  if (lambda_detail::search(n, 2, l, d, reduced, &fixed_reduced, &residuals) != 0) {
    return result;
  }
  // Transform reduced integer vectors back to the original ambiguity basis.
  Eigen::MatrixXd fixed = z.transpose().fullPivLu().solve(fixed_reduced);
  if (!fixed.allFinite()) return result;
  result.best = fixed.col(0).array().round();
  result.second = fixed.col(1).array().round();
  result.best_residual = residuals(0);
  result.second_residual = residuals(1);
  if (result.best_residual > 0.0) {
    result.ratio = result.second_residual / result.best_residual;
  } else {
    result.ratio = result.second_residual > 0.0 ? 1.0e9 : 0.0;
  }
  result.ok = true;
  return result;
}

}  // namespace gio
