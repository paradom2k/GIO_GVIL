#include "vio/pose_graph_4dof.h"

#include <Eigen/Sparse>

#include <algorithm>
#include <cmath>
#include <limits>

namespace gio {

double yawFromRotation(const Eigen::Matrix3d& R) { return std::atan2(R(0, 2), R(2, 2)); }

double wrapAngle(double angle) { return std::atan2(std::sin(angle), std::cos(angle)); }

namespace {

const double kSmall = 1e-6;

/// Residual and Jacobians for one relative edge, in the per-vertex order (tx, ty, tz, yaw).
void relativeResidual(const Pose4DoF& a, const Pose4DoF& b, const RelativeConstraint4DoF& c,
                      Eigen::Vector4d* error, Eigen::Matrix4d* Ja, Eigen::Matrix4d* Jb) {
  const Eigen::Vector3d d = b.t - a.t;
  const Eigen::Matrix3d Rt = a.R().transpose();
  const double co = std::cos(a.yaw);
  const double si = std::sin(a.yaw);
  Eigen::Matrix3d dRt;
  dRt << -si, 0.0, -co, 0.0, 0.0, 0.0, co, 0.0, -si;
  error->head<3>() = Rt * d - c.dt;
  (*error)[3] = wrapAngle(b.yaw - a.yaw - c.dyaw);
  Ja->setZero();
  Jb->setZero();
  Ja->block<3, 3>(0, 0) = -Rt;
  Ja->block<3, 1>(0, 3) = dRt * d;
  (*Ja)(3, 3) = -1.0;
  Jb->block<3, 3>(0, 0) = Rt;
  (*Jb)(3, 3) = 1.0;
}

void absoluteResidual(const Pose4DoF& pose, const AbsoluteConstraint4DoF& c, Eigen::Vector4d* error,
                      Eigen::Matrix4d* J) {
  error->head<3>() = pose.t - c.pose.t;
  (*error)[3] = wrapAngle(pose.yaw - c.pose.yaw);
  J->setIdentity();
}

}  // namespace

int PoseGraph4DoF::addVertex(const Pose4DoF& pose) {
  poses_.push_back(pose);
  fixed_.push_back(0);
  return static_cast<int>(poses_.size()) - 1;
}

void PoseGraph4DoF::addRelative(const RelativeConstraint4DoF& constraint) {
  relative_.push_back(constraint);
}

void PoseGraph4DoF::addAbsolute(const AbsoluteConstraint4DoF& constraint) {
  absolute_.push_back(constraint);
}

void PoseGraph4DoF::fix(int index) {
  if (index >= 0 && index < static_cast<int>(fixed_.size())) {
    fixed_[static_cast<std::size_t>(index)] = 1;
  }
}

double PoseGraph4DoF::chi2() const {
  double total = 0.0;
  for (double value : relativeChi2()) {
    total += value;
  }
  for (double value : absoluteChi2()) {
    total += value;
  }
  return total;
}

std::vector<double> PoseGraph4DoF::relativeChi2() const {
  std::vector<double> values;
  values.reserve(relative_.size());
  for (const RelativeConstraint4DoF& c : relative_) {
    if (c.i < 0 || c.j < 0 || c.i >= static_cast<int>(poses_.size()) ||
        c.j >= static_cast<int>(poses_.size())) {
      continue;
    }
    const double wt = 1.0 / std::max(kSmall, c.trans_sigma * c.trans_sigma);
    const double wy = 1.0 / std::max(kSmall, c.yaw_sigma * c.yaw_sigma);
    Eigen::Vector4d e;
    Eigen::Matrix4d Ja, Jb;
    relativeResidual(poses_[static_cast<std::size_t>(c.i)], poses_[static_cast<std::size_t>(c.j)], c,
                     &e, &Ja, &Jb);
    values.push_back(wt * e.head<3>().squaredNorm() + wy * e[3] * e[3]);
  }
  return values;
}

std::vector<double> PoseGraph4DoF::absoluteChi2() const {
  std::vector<double> values;
  values.reserve(absolute_.size());
  for (const AbsoluteConstraint4DoF& c : absolute_) {
    if (c.i < 0 || c.i >= static_cast<int>(poses_.size())) {
      continue;
    }
    const double wt = 1.0 / std::max(kSmall, c.trans_sigma * c.trans_sigma);
    const double wy = 1.0 / std::max(kSmall, c.yaw_sigma * c.yaw_sigma);
    Eigen::Vector4d e;
    Eigen::Matrix4d J;
    absoluteResidual(poses_[static_cast<std::size_t>(c.i)], c, &e, &J);
    values.push_back(wt * e.head<3>().squaredNorm() + wy * e[3] * e[3]);
  }
  return values;
}

bool PoseGraph4DoF::optimise(int iterations) {
  const int n = static_cast<int>(poses_.size());
  if (n == 0) {
    return false;
  }
  bool any_fixed = false;
  for (unsigned char value : fixed_) {
    any_fixed = any_fixed || (value != 0);
  }
  if (!any_fixed) {
    fixed_[0] = 1;
  }

  std::vector<int> free_index(static_cast<std::size_t>(n), -1);
  std::vector<int> free_vertices;
  free_vertices.reserve(static_cast<std::size_t>(n));
  for (int i = 0; i < n; ++i) {
    if (fixed_[static_cast<std::size_t>(i)] == 0) {
      free_index[static_cast<std::size_t>(i)] = static_cast<int>(free_vertices.size());
      free_vertices.push_back(i);
    }
  }
  const int dim = 4 * static_cast<int>(free_vertices.size());
  if (dim == 0) {
    return true;
  }

  for (int iteration = 0; iteration < std::max(1, iterations); ++iteration) {
    std::vector<Eigen::Triplet<double>> triplets;
    triplets.reserve(static_cast<std::size_t>(relative_.size() * 64 + absolute_.size() * 16));
    Eigen::VectorXd b = Eigen::VectorXd::Zero(dim);

    // Add J^T W J and J^T W e for one vertex block; fixed vertices contribute nothing.
    const auto addBlock = [&](int vertex, const Eigen::Matrix4d& J, const Eigen::Vector4d& e,
                              double wt, double wy) {
      const int compact = free_index[static_cast<std::size_t>(vertex)];
      if (compact < 0) {
        return;
      }
      Eigen::Matrix4d W = Eigen::Matrix4d::Zero();
      W.diagonal() << wt, wt, wt, wy;
      const Eigen::Matrix4d JtW = J.transpose() * W;
      const Eigen::Matrix4d block = JtW * J;
      b.segment<4>(4 * compact) += JtW * e;
      const int base = 4 * compact;
      for (int r = 0; r < 4; ++r) {
        for (int c = 0; c < 4; ++c) {
          triplets.emplace_back(base + r, base + c, block(r, c));
        }
      }
    };
    const auto addCrossBlock = [&](int row_vertex, const Eigen::Matrix4d& Jr, int col_vertex,
                                   const Eigen::Matrix4d& Jc, double wt, double wy) {
      const int row = free_index[static_cast<std::size_t>(row_vertex)];
      const int col = free_index[static_cast<std::size_t>(col_vertex)];
      if (row < 0 || col < 0) {
        return;
      }
      Eigen::Matrix4d W = Eigen::Matrix4d::Zero();
      W.diagonal() << wt, wt, wt, wy;
      const Eigen::Matrix4d block = Jr.transpose() * W * Jc;
      const int row_base = 4 * row;
      const int col_base = 4 * col;
      for (int r = 0; r < 4; ++r) {
        for (int c = 0; c < 4; ++c) {
          triplets.emplace_back(row_base + r, col_base + c, block(r, c));
        }
      }
    };

    for (const RelativeConstraint4DoF& c : relative_) {
      if (c.i < 0 || c.j < 0 || c.i >= n || c.j >= n) {
        continue;
      }
      const double wt = 1.0 / std::max(kSmall, c.trans_sigma * c.trans_sigma);
      const double wy = 1.0 / std::max(kSmall, c.yaw_sigma * c.yaw_sigma);
      Eigen::Vector4d e;
      Eigen::Matrix4d Ja, Jb;
      relativeResidual(poses_[static_cast<std::size_t>(c.i)], poses_[static_cast<std::size_t>(c.j)], c,
                       &e, &Ja, &Jb);
      addBlock(c.i, Ja, e, wt, wy);
      addBlock(c.j, Jb, e, wt, wy);
      addCrossBlock(c.i, Ja, c.j, Jb, wt, wy);
      addCrossBlock(c.j, Jb, c.i, Ja, wt, wy);
    }
    for (const AbsoluteConstraint4DoF& c : absolute_) {
      if (c.i < 0 || c.i >= n) {
        continue;
      }
      const double wt = 1.0 / std::max(kSmall, c.trans_sigma * c.trans_sigma);
      const double wy = 1.0 / std::max(kSmall, c.yaw_sigma * c.yaw_sigma);
      Eigen::Vector4d e;
      Eigen::Matrix4d J;
      absoluteResidual(poses_[static_cast<std::size_t>(c.i)], c, &e, &J);
      addBlock(c.i, J, e, wt, wy);
    }

    Eigen::SparseMatrix<double> H(dim, dim);
    H.setFromTriplets(triplets.begin(), triplets.end());
    const double max_diagonal = H.diagonal().cwiseAbs().maxCoeff();
    const double damping = 1e-9 * std::max(1.0, max_diagonal);
    for (int k = 0; k < dim; ++k) {
      H.coeffRef(k, k) += damping;
    }
    Eigen::SimplicialLDLT<Eigen::SparseMatrix<double>> solver;
    solver.compute(H);
    if (solver.info() != Eigen::Success) {
      return false;
    }
    const Eigen::VectorXd dx = solver.solve(-b);
    if (solver.info() != Eigen::Success || !dx.allFinite()) {
      return false;
    }
    for (std::size_t k = 0; k < free_vertices.size(); ++k) {
      Pose4DoF& pose = poses_[static_cast<std::size_t>(free_vertices[k])];
      pose.t += dx.segment<3>(4 * static_cast<int>(k));
      pose.yaw = wrapAngle(pose.yaw + dx[4 * static_cast<int>(k) + 3]);
    }
    if (dx.lpNorm<Eigen::Infinity>() < 1e-9) {
      break;
    }
  }
  return true;
}

}  // namespace gio
