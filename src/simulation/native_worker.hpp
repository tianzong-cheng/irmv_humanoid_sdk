#pragma once

#include <algorithm>
#include <chrono>
#include <condition_variable>
#include <exception>
#include <memory>
#include <mutex>
#include <optional>
#include <stdexcept>
#include <thread>
#include <vector>

#include "cpu_engine.hpp"
#include "irmv/transport/event_signal.hpp"
#include "native_coordinator.hpp"
#include "native_record.hpp"

namespace irmv::simulation {
inline std::uint64_t HostUs() {
  using namespace std::chrono;
  return duration_cast<microseconds>(steady_clock::now().time_since_epoch())
      .count();
}

struct Completion {
  NativeFacts facts;
  std::vector<double> pose;
  bool stopped{};
  bool cancelled{};
  std::exception_ptr error;
};

// Exactly one outstanding interval. The coordinator can revoke a queued action
// up to the point where the worker takes it under the same lock. After that
// point even shutdown must account for the completed physics interval.
class NativeWorker {
 public:
  explicit NativeWorker(bool viewer) : viewer_(viewer) {
    if (!notice_.Open()) throw std::runtime_error("worker eventfd");
  }
  ~NativeWorker() {
    {
      std::lock_guard lock(mutex_);
      exit_ = true;
    }
    ready_.notify_one();
    if (thread_.joinable()) thread_.join();
  }

  Completion Initialize(const nlohmann::json& config, std::uint64_t dt) {
    Completion initial;
    initial.facts.host_operation_start_us = HostUs();
    engine_ = std::make_unique<CpuEngine>(config);
    if (engine_->PhysicsDtUs() != dt)
      throw std::runtime_error("engine timestep mismatch");
    Snapshot(initial, engine_->ReadFeedback());
    initial.facts.host_operation_duration_us =
        HostUs() - initial.facts.host_operation_start_us;
    thread_ = std::thread(&NativeWorker::Run, this);
    return initial;
  }

  int fd() const { return notice_.fd(); }
  void Submit(const NativeAction& job) {
    {
      std::lock_guard lock(mutex_);
      if (pending_ || started_ || result_)
        throw std::logic_error("overlapping physics jobs");
      pending_ = job;
    }
    ready_.notify_one();
  }
  bool CancelRelease() {
    std::lock_guard lock(mutex_);
    if (pending_) pending_->release = false;
    return started_;
  }
  void Shutdown() {
    {
      std::lock_guard lock(mutex_);
      shutdown_ = true;
    }
    ready_.notify_one();
  }
  Completion Take() {
    notice_.Drain();
    std::lock_guard lock(mutex_);
    if (!result_) throw std::logic_error("missing engine completion");
    auto result = std::move(*result_);
    result_.reset();
    started_ = false;
    return result;
  }

 private:
  void Snapshot(Completion& result, Feedback feedback) {
    feedback.host_stamp_us = HostUs();
    result.facts.feedback = feedback;
    result.facts.base_quaternion = engine_->BaseQuaternion();
    if (viewer_ && feedback.host_stamp_us >= next_pose_) {
      result.pose = engine_->VisualQpos();
      next_pose_ = feedback.host_stamp_us + 33334;
    }
  }
  void Execute(const NativeAction& job, Completion& out) {
    if (job.release) {
      const auto start = HostUs();
      engine_->ReleaseBase();
      out.facts.host_release_duration_us = HostUs() - start;
      out.facts.released = true;
    }
    if (job.no_drive) {
      if (!no_drive_) engine_->ClearTorque();
      no_drive_ = true;
    } else {
      if (no_drive_) throw std::logic_error("powered action after no-drive");
      engine_->ApplyTorque(job.torque);
    }
    if (job.kind == NativeAction::Kind::Stop) {
      engine_.reset();
      out.stopped = true;
    } else {
      Snapshot(out, engine_->Step(job.substeps));
    }
  }
  void Run() {
    using Clock = std::chrono::steady_clock;
    std::optional<Clock::time_point> due;
    for (;;) {
      Completion out;
      NativeAction job;
      {
        std::unique_lock lock(mutex_);
        ready_.wait(lock, [&] { return exit_ || pending_; });
        if (exit_) return;
        if (pending_->kind == NativeAction::Kind::Step && !shutdown_) {
          // Pace simulated time, not rendering. Absolute deadlines absorb
          // wakeup jitter; a late interval never banks time for a burst.
          const auto period = std::chrono::microseconds(engine_->PhysicsDtUs() *
                                                        pending_->substeps);
          const auto now = Clock::now();
          due = std::max(now, due.value_or(now) + period);
          if (*due > now)
            ready_.wait_until(lock, *due, [&] { return exit_ || shutdown_; });
          if (exit_) return;
        }
        job = *pending_;
        pending_.reset();
        out.cancelled = shutdown_ && job.kind == NativeAction::Kind::Step;
        started_ = !out.cancelled;
      }
      out.facts.host_operation_start_us = HostUs();
      try {
        if (!out.cancelled) Execute(job, out);
      } catch (...) {
        out.error = std::current_exception();
      }
      out.facts.host_operation_duration_us =
          HostUs() - out.facts.host_operation_start_us;
      {
        std::lock_guard lock(mutex_);
        result_.emplace(std::move(out));
      }
      if (!notice_.Notify()) return;
    }
  }
  std::unique_ptr<CpuEngine> engine_;
  bool viewer_, no_drive_{};
  std::uint64_t next_pose_{};
  std::mutex mutex_;
  std::condition_variable ready_;
  bool exit_{}, shutdown_{}, started_{};
  std::optional<NativeAction> pending_;
  std::optional<Completion> result_;
  transport::EventSignal notice_;
  std::thread thread_;
};
}  // namespace irmv::simulation
