// Asynchronous fixed-lag window: the front-end thread queues frames and solve requests, and one worker
// thread owns the VioWindow.  state() returns the last completed solve.
#pragma once

#include "vio/vio_window.h"

#include <condition_variable>
#include <cstddef>
#include <deque>
#include <memory>
#include <mutex>
#include <thread>
#include <utility>
#include <vector>

namespace gio {

struct AsyncSolveResult {
  std::vector<double> stamps;
  VioState state;
  std::vector<VioState> states;
  std::vector<std::pair<double, Eigen::Matrix4d>> frame_poses;
};

class AsyncVioWindow {
 public:
  explicit AsyncVioWindow(const VioOptions& options) : window_(options) {
    worker_ = std::thread([this]() { run(); });
  }

  ~AsyncVioWindow() {
    {
      std::lock_guard<std::mutex> lock(mutex_);
      stop_ = true;
    }
    ready_.notify_all();
    if (worker_.joinable()) worker_.join();
  }

  AsyncVioWindow(const AsyncVioWindow&) = delete;
  AsyncVioWindow& operator=(const AsyncVioWindow&) = delete;

  /// Queue a frame.  `solve` runs the solver immediately in the worker; otherwise the frame is solved
  /// by the next solve() request.
  void addFrame(const VioInput& input, const std::vector<VioImuSample>& imu, bool solve = true) {
    // Bound the queue size so solver lag stays limited; frames beyond the cap are dropped.
    {
      std::lock_guard<std::mutex> lock(mutex_);
      if (queue_.size() >= kMaxQueue) return;
    }
    Command command;
    command.add = true;
    command.solve_after_add = solve;
    command.input = input;
    command.imu = imu;
    enqueue(std::move(command));
  }

  std::size_t pending() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return queue_.size();
  }

  void solve() {
    {
      std::lock_guard<std::mutex> lock(mutex_);
      if (queue_.size() >= kMaxQueue) return;
    }
    Command command;
    command.add = false;
    enqueue(std::move(command));
  }

  /// Solve and tag the result with the caller's epoch stamps; the result is returned by popResult().
  void solve(const std::vector<double>& stamps) {
    {
      std::lock_guard<std::mutex> lock(mutex_);
      if (queue_.size() >= kMaxQueue) return;
    }
    Command command;
    command.add = false;
    command.stamps = stamps;
    enqueue(std::move(command));
  }

  bool popResult(AsyncSolveResult* result) {
    if (result == nullptr) return false;
    std::lock_guard<std::mutex> lock(result_mutex_);
    if (results_.empty()) return false;
    *result = std::move(results_.front());
    results_.pop_front();
    return true;
  }

  bool idle() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return queue_.empty() && !busy_;
  }

  /// Copy of the last completed solve.
  VioState state() const {
    std::lock_guard<std::mutex> lock(cache_mutex_);
    return cached_state_;
  }
  int frames() const {
    std::lock_guard<std::mutex> lock(cache_mutex_);
    return cached_frames_;
  }
  int marginalizedFrames() const {
    std::lock_guard<std::mutex> lock(cache_mutex_);
    return cached_marginalized_;
  }
  std::vector<VioState> solvedInterpolatedStates() const {
    std::lock_guard<std::mutex> lock(cache_mutex_);
    return cached_solved_interp_;
  }
  std::vector<std::pair<double, Eigen::Matrix4d>> solvedFramePoses() const {
    std::lock_guard<std::mutex> lock(cache_mutex_);
    return cached_solved_poses_;
  }
  void persistentMapSnapshot(std::vector<Eigen::Vector4d>* points) const {
    std::lock_guard<std::mutex> lock(window_mutex_);
    window_.persistentMapSnapshot(points);
  }
  void setWorldToEcef(const Eigen::Matrix4d& T_ECEF_G) {
    // Serialise with the worker thread.
    std::lock_guard<std::mutex> lock(window_mutex_);
    window_.setWorldToEcef(T_ECEF_G);
  }

 private:
  struct Command {
    bool add = false;
    bool solve_after_add = false;
    VioInput input;
    std::vector<VioImuSample> imu;
    std::vector<double> stamps;
  };

  void enqueue(Command command) {
    {
      std::lock_guard<std::mutex> lock(mutex_);
      queue_.push_back(std::move(command));
    }
    ready_.notify_one();
  }

  static constexpr std::size_t kMaxQueue = 20;

  void run() {
    for (;;) {
      Command command;
      {
        std::unique_lock<std::mutex> lock(mutex_);
        ready_.wait(lock, [this]() { return stop_ || !queue_.empty(); });
        if (queue_.empty()) {
          if (stop_) return;
          continue;
        }
        command = std::move(queue_.front());
        queue_.pop_front();
        busy_ = true;
      }
      {
        std::lock_guard<std::mutex> lock(window_mutex_);
        if (command.add) {
          window_.addFrame(command.input, command.imu, command.solve_after_add);
        }
        if (!command.add || command.solve_after_add) {
          if (!command.add) window_.solve();
        }
      }
      VioState state;
      int frames = 0;
      int marginalized = 0;
      std::vector<VioState> solved_states;
      std::vector<std::pair<double, Eigen::Matrix4d>> solved_poses;
      {
        std::lock_guard<std::mutex> lock(window_mutex_);
        state = window_.state();
        frames = window_.frames();
        marginalized = window_.marginalizedFrames();
        solved_states = window_.solvedInterpolatedStates();
        solved_poses = window_.solvedFramePoses();
      }
      {
        std::lock_guard<std::mutex> lock(cache_mutex_);
        cached_state_ = state;
        cached_frames_ = frames;
        cached_marginalized_ = marginalized;
        cached_solved_interp_ = solved_states;
        cached_solved_poses_ = solved_poses;
      }
      if (!command.add && !command.stamps.empty()) {
        AsyncSolveResult result;
        result.stamps = command.stamps;
        result.state = state;
        result.states = std::move(solved_states);
        result.frame_poses = std::move(solved_poses);
        {
          std::lock_guard<std::mutex> lock(result_mutex_);
          results_.push_back(std::move(result));
        }
      }
      {
        std::lock_guard<std::mutex> lock(mutex_);
        busy_ = false;
      }
      idle_.notify_all();
    }
  }

  VioWindow window_;
  std::thread worker_;
  mutable std::mutex mutex_;
  std::condition_variable ready_;
  bool stop_ = false;
  std::deque<Command> queue_;
  bool busy_ = false;
  std::condition_variable idle_;
  std::deque<AsyncSolveResult> results_;
  mutable std::mutex result_mutex_;
  mutable std::mutex window_mutex_;
  mutable std::mutex cache_mutex_;
  VioState cached_state_;
  int cached_frames_ = 0;
  int cached_marginalized_ = 0;
  std::vector<VioState> cached_solved_interp_;
  std::vector<std::pair<double, Eigen::Matrix4d>> cached_solved_poses_;
};

}  // namespace gio
