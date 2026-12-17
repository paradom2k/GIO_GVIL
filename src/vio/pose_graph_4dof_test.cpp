// 4-DOF keyframe pose-graph checks and a trajectory smoother.  Synthetic cases cover relative-only,
// loop-closure and absolute-aid constraints; --traj smooths an input trajectory.

#include "vio/pose_graph_4dof.h"

#include <Eigen/Geometry>

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <fstream>
#include <iostream>
#include <sstream>
#include <string>
#include <vector>

namespace {

struct Result {
  bool pass = false;
  double initial_chi2 = 0.0;
  double final_chi2 = 0.0;
  double max_change = 0.0;
  double max_yaw_change = 0.0;
  std::string detail;
};

void printResult(const char* name, const Result& result) {
  std::printf("%s  %-28s chi2 %.6e -> %.6e  max dt %.3e m  max dyaw %.3e rad  %s\n",
              result.pass ? "PASS" : "FAIL", name, result.initial_chi2, result.final_chi2,
              result.max_change, result.max_yaw_change, result.detail.c_str());
}

// Relative-only chain whose measurements match the model; the graph must reproduce the input.
Result noOpTest() {
  gio::PoseGraph4DoF graph;
  std::vector<gio::Pose4DoF> input;
  gio::Pose4DoF pose;
  for (int k = 0; k < 30; ++k) {
    graph.addVertex(pose);
    input.push_back(pose);
    if (k == 29) {
      break;
    }
    const Eigen::Vector3d step(0.4, 0.0, 1.0);
    const Eigen::Vector3d world = pose.R() * step;
    gio::Pose4DoF next;
    next.t = pose.t + world;
    next.yaw = gio::wrapAngle(pose.yaw + 0.05);
    gio::RelativeConstraint4DoF c;
    c.i = k;
    c.j = k + 1;
    c.dt = step;
    c.dyaw = 0.05;
    graph.addRelative(c);
    pose = next;
  }
  graph.fix(0);
  Result result;
  result.initial_chi2 = graph.chi2();
  if (!graph.optimise(10)) {
    result.detail = "solver failed";
    return result;
  }
  result.final_chi2 = graph.chi2();
  const std::vector<gio::Pose4DoF>& out = graph.poses();
  for (std::size_t k = 0; k < out.size(); ++k) {
    result.max_change = std::max(result.max_change, (out[k].t - input[k].t).norm());
    result.max_yaw_change = std::max(result.max_yaw_change, std::fabs(gio::wrapAngle(out[k].yaw - input[k].yaw)));
  }
  result.pass = result.max_change < 1e-8 && result.max_yaw_change < 1e-8 && result.final_chi2 < 1e-12;
  result.detail = "relative-only chain reproduces the input";
  return result;
}

// Closed square with a stretched chain edge and a true loop-closure edge.
Result loopTest() {
  gio::PoseGraph4DoF graph;
  std::vector<gio::Pose4DoF> truth;
  const Eigen::Vector3d corners[5] = {{0, 0, 0}, {10, 0, 0}, {10, 0, 10}, {0, 0, 10}, {0, 0, 0}};
  // 4 intervals per side, 16 edges and 17 vertices; the last vertex repeats the first corner.
  for (int i = 0; i <= 16; ++i) {
    const int side = std::min(i / 4, 3);
    const double a = static_cast<double>(i - 4 * side) / 4.0;
    gio::Pose4DoF p;
    p.t = corners[side] + a * (corners[side + 1] - corners[side]);
    const Eigen::Vector3d d = corners[side + 1] - corners[side];
    p.yaw = std::atan2(d.x(), d.z());
    truth.push_back(p);
  }
  for (int i = 0; i <= 16; ++i) {
    graph.addVertex(truth[static_cast<std::size_t>(i)]);
    if (i == 16) {
      break;
    }
    gio::RelativeConstraint4DoF c;
    c.i = i;
    c.j = i + 1;
    c.trans_sigma = 0.05;
    c.yaw_sigma = 0.01;
    const gio::Pose4DoF& a = truth[static_cast<std::size_t>(i)];
    const gio::Pose4DoF& b = truth[static_cast<std::size_t>(c.j)];
    c.dt = a.R().transpose() * (b.t - a.t);
    c.dyaw = gio::wrapAngle(b.yaw - a.yaw);
    if (i == 15) {
      c.dt *= 1.10;  // stretched closing edge
    }
    graph.addRelative(c);
  }
  // Extra loop-closure edge with the true closure.
  gio::RelativeConstraint4DoF loop;
  loop.i = 16;
  loop.j = 0;
  loop.trans_sigma = 0.05;
  loop.yaw_sigma = 0.01;
  const gio::Pose4DoF& last = truth[16];
  loop.dt = last.R().transpose() * (truth[0].t - last.t);
  loop.dyaw = gio::wrapAngle(truth[0].yaw - last.yaw);
  graph.addRelative(loop);
  graph.fix(0);

  Result result;
  const std::vector<double> before = graph.relativeChi2();
  result.initial_chi2 = graph.chi2();
  if (!graph.optimise(20)) {
    result.detail = "solver failed";
    return result;
  }
  result.final_chi2 = graph.chi2();
  const std::vector<double> after = graph.relativeChi2();
  double worst_before = 0.0;
  double worst_after = 0.0;
  for (std::size_t k = 0; k < before.size(); ++k) {
    worst_before = std::max(worst_before, before[k]);
    worst_after = std::max(worst_after, after[k]);
  }
  for (std::size_t k = 0; k < truth.size(); ++k) {
    result.max_change = std::max(result.max_change, (graph.poses()[k].t - truth[k].t).norm());
    result.max_yaw_change =
        std::max(result.max_yaw_change, std::fabs(gio::wrapAngle(graph.poses()[k].yaw - truth[k].yaw)));
  }
  result.pass = result.final_chi2 < 0.1 * result.initial_chi2 && worst_after < 0.5 * worst_before;
  std::ostringstream detail;
  detail << "loop residual worst " << worst_before << " -> " << worst_after;
  result.detail = detail.str();
  return result;
}

// Absolute-aid edge on the last vertex pulls it toward the reference while the chain stays smooth.
Result absoluteTest() {
  gio::PoseGraph4DoF graph;
  gio::Pose4DoF pose;
  for (int k = 0; k < 10; ++k) {
    graph.addVertex(pose);
    if (k == 9) {
      break;
    }
    gio::Pose4DoF next;
    next.t = pose.t + pose.R() * Eigen::Vector3d(0.0, 0.0, 1.0);
    gio::RelativeConstraint4DoF c;
    c.i = k;
    c.j = k + 1;
    c.dt = Eigen::Vector3d(0.0, 0.0, 1.0);
    c.trans_sigma = 0.05;
    c.yaw_sigma = 0.01;
    graph.addRelative(c);
    pose = next;
  }
  gio::AbsoluteConstraint4DoF aid;
  aid.i = 9;
  aid.pose = pose;
  aid.pose.t += Eigen::Vector3d(1.0, 0.0, 0.0);  // independent source: 1 m to the right
  aid.trans_sigma = 0.2;
  aid.yaw_sigma = 0.05;
  graph.addAbsolute(aid);
  graph.fix(0);

  Result result;
  result.initial_chi2 = graph.chi2();
  if (!graph.optimise(20)) {
    result.detail = "solver failed";
    return result;
  }
  result.final_chi2 = graph.chi2();
  const gio::Pose4DoF& end = graph.poses()[9];
  const Eigen::Vector3d before = pose.t;
  result.max_change = (end.t - before).norm();
  result.pass = result.final_chi2 < result.initial_chi2 && end.t.x() > before.x() + 0.2 &&
                end.t.x() < before.x() + 1.1;
  std::ostringstream detail;
  detail << "last vertex x " << before.x() << " -> " << end.t.x();
  result.detail = detail.str();
  return result;
}

struct Frame {
  double stamp = 0.0;
  Eigen::Vector3d p = Eigen::Vector3d::Zero();
  Eigen::Quaterniond q = Eigen::Quaterniond::Identity();
};

bool loadTrajectory(const std::string& path, std::vector<Frame>* frames) {
  std::ifstream in(path);
  if (!in) {
    return false;
  }
  std::string line;
  while (std::getline(in, line)) {
    if (line.empty() || line[0] == '#') {
      continue;
    }
    std::istringstream parser(line);
    Frame frame;
    double qx = 0.0, qy = 0.0, qz = 0.0, qw = 1.0;
    if (!(parser >> frame.stamp >> frame.p.x() >> frame.p.y() >> frame.p.z() >> qx >> qy >> qz >> qw)) {
      continue;
    }
    frame.q = Eigen::Quaterniond(qw, qx, qy, qz);
    if (frame.q.norm() < 1e-9) {
      frame.q = Eigen::Quaterniond::Identity();
    }
    frame.q.normalize();
    frames->push_back(frame);
  }
  return frames->size() >= 2;
}

int runTrajectory(const std::string& input_path, const std::string& output_path, double spacing,
                  double absolute_sigma) {
  std::vector<Frame> frames;
  if (!loadTrajectory(input_path, &frames)) {
    std::fprintf(stderr, "pose_graph_4dof: cannot read %s\n", input_path.c_str());
    return 2;
  }
  std::vector<int> key_index;
  key_index.push_back(0);
  for (std::size_t k = 1; k < frames.size(); ++k) {
    if ((frames[k].p - frames[static_cast<std::size_t>(key_index.back())].p).norm() >= spacing) {
      key_index.push_back(static_cast<int>(k));
    }
  }
  if (key_index.back() != static_cast<int>(frames.size()) - 1) {
    key_index.push_back(static_cast<int>(frames.size()) - 1);
  }

  gio::PoseGraph4DoF graph;
  for (int index : key_index) {
    const Frame& f = frames[static_cast<std::size_t>(index)];
    gio::Pose4DoF pose;
    pose.t = f.p;
    pose.yaw = gio::yawFromRotation(f.q.toRotationMatrix());
    graph.addVertex(pose);
  }
  for (std::size_t k = 0; k + 1 < key_index.size(); ++k) {
    // Project the 6-DOF keyframe pair onto the 4-DOF model before making it a measurement, so the
    // planar graph only sees yaw.
    const gio::Pose4DoF& a = graph.poses()[k];
    const gio::Pose4DoF& b = graph.poses()[k + 1];
    gio::RelativeConstraint4DoF c;
    c.i = static_cast<int>(k);
    c.j = static_cast<int>(k + 1);
    c.dt = a.R().transpose() * (b.t - a.t);
    c.dyaw = gio::wrapAngle(b.yaw - a.yaw);
    c.trans_sigma = 0.05;
    c.yaw_sigma = 0.01;
    graph.addRelative(c);
  }
  if (absolute_sigma > 0.0) {
    for (std::size_t k = 0; k < key_index.size(); ++k) {
      const Frame& f = frames[static_cast<std::size_t>(key_index[k])];
      gio::AbsoluteConstraint4DoF c;
      c.i = static_cast<int>(k);
      c.pose.t = f.p;
      c.pose.yaw = gio::yawFromRotation(f.q.toRotationMatrix());
      c.trans_sigma = absolute_sigma;
      c.yaw_sigma = 0.02;
      graph.addAbsolute(c);
    }
  }
  graph.fix(0);

  const std::vector<gio::Pose4DoF> input = graph.poses();
  const double chi2_before = graph.chi2();
  if (!graph.optimise(20)) {
    std::fprintf(stderr, "pose_graph_4dof: optimisation failed\n");
    return 3;
  }
  const std::vector<gio::Pose4DoF>& output = graph.poses();
  double max_change = 0.0;
  double max_yaw_change = 0.0;
  for (std::size_t k = 0; k < output.size(); ++k) {
    max_change = std::max(max_change, (output[k].t - input[k].t).norm());
    max_yaw_change = std::max(max_yaw_change, std::fabs(gio::wrapAngle(output[k].yaw - input[k].yaw)));
  }

  std::ofstream out(output_path);
  if (!out) {
    std::fprintf(stderr, "pose_graph_4dof: cannot write %s\n", output_path.c_str());
    return 4;
  }
  out.precision(9);
  out << std::fixed;
  std::size_t segment = 0;
  for (std::size_t k = 0; k < frames.size(); ++k) {
    while (segment + 1 < key_index.size() &&
           static_cast<int>(k) > key_index[segment + 1]) {
      ++segment;
    }
    double alpha = 0.0;
    std::size_t a = segment;
    std::size_t b = std::min(segment + 1, key_index.size() - 1);
    if (a != b && key_index[b] != key_index[a]) {
      alpha = static_cast<double>(static_cast<int>(k) - key_index[a]) /
              static_cast<double>(key_index[b] - key_index[a]);
    }
    const Eigen::Vector3d delta_t =
        (1.0 - alpha) * (output[a].t - input[a].t) + alpha * (output[b].t - input[b].t);
    const double delta_yaw =
        (1.0 - alpha) * gio::wrapAngle(output[a].yaw - input[a].yaw) +
        alpha * gio::wrapAngle(output[b].yaw - input[b].yaw);
    gio::Pose4DoF delta;
    delta.t = delta_t;
    delta.yaw = delta_yaw;
    const Eigen::Matrix3d R_delta = delta.R();
    const Eigen::Matrix3d R = R_delta * frames[k].q.toRotationMatrix();
    const Eigen::Quaterniond q(R);
    out << frames[k].stamp << ' ' << frames[k].p.x() + delta_t.x() << ' '
        << frames[k].p.y() + delta_t.y() << ' ' << frames[k].p.z() + delta_t.z() << ' ' << q.x()
        << ' ' << q.y() << ' ' << q.z() << ' ' << q.w() << '\n';
  }
  std::printf("pose_graph_4dof: %zu frames, %zu keyframes, spacing %.2f m, absolute sigma %.2f m\n",
              frames.size(), key_index.size(), spacing, absolute_sigma);
  std::printf("  chi2 %.6e -> %.6e, max keyframe change %.3e m / %.3e rad\n", chi2_before,
              graph.chi2(), max_change, max_yaw_change);
  return 0;
}

}  // namespace

int main(int argc, char** argv) {
  std::string traj;
  std::string out;
  double spacing = 0.25;
  double absolute_sigma = 0.0;
  for (int k = 1; k < argc; ++k) {
    const std::string arg = argv[k];
    if (arg == "--traj" && k + 1 < argc) {
      traj = argv[++k];
    } else if (arg == "--out" && k + 1 < argc) {
      out = argv[++k];
    } else if (arg == "--spacing" && k + 1 < argc) {
      spacing = std::atof(argv[++k]);
    } else if (arg == "--absolute-sigma" && k + 1 < argc) {
      absolute_sigma = std::atof(argv[++k]);
    } else {
      std::fprintf(stderr, "usage: %s [--traj file --out file [--spacing m] [--absolute-sigma m]]\n",
                   argv[0]);
      return 2;
    }
  }

  int failures = 0;
  const Result noop = noOpTest();
  printResult("relative-only no-op", noop);
  failures += noop.pass ? 0 : 1;
  const Result loop = loopTest();
  printResult("loop closure", loop);
  failures += loop.pass ? 0 : 1;
  const Result absolute = absoluteTest();
  printResult("absolute-aid", absolute);
  failures += absolute.pass ? 0 : 1;

  if (!traj.empty() || !out.empty()) {
    if (traj.empty() || out.empty()) {
      std::fprintf(stderr, "pose_graph_4dof: --traj and --out go together\n");
      return 2;
    }
    const int rc = runTrajectory(traj, out, spacing, absolute_sigma);
    if (rc != 0) {
      return rc;
    }
  }
  std::printf("%s\n", failures == 0 ? "PASS" : "FAIL");
  return failures == 0 ? 0 : 1;
}
