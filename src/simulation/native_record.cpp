#include "native_record.hpp"

#include <mujoco/mujoco.h>

#include <atomic>
#include <cerrno>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <iterator>
#include <nlohmann/json.hpp>
#include <stdexcept>
#include <string>
#include <system_error>
#include <thread>
#include <utility>

#include "irmv/transport/bounded_channel.hpp"

namespace irmv::simulation {
namespace {
using Json = nlohmann::json;
constexpr std::size_t kMaxLine = 65536;

// Protocol byte strings (including Abort.reason) are hex, not UTF-8.
template <class Bytes>
std::string Hex(const Bytes& bytes) {
  constexpr char digits[] = "0123456789abcdef";
  std::string text(bytes.size() * 2, '0');
  std::size_t i = 0;
  for (unsigned char byte : bytes) {
    text[i++] = digits[byte >> 4];
    text[i++] = digits[byte & 15];
  }
  return text;
}

// nlohmann would silently encode nonfinite measurements as null. Reject the
// entire row instead so replay can never treat it as complete evidence.
double Finite(double value) {
  if (!std::isfinite(value)) {
    throw std::invalid_argument("nonfinite evidence");
  }
  return value;
}

template <std::size_t N>
Json Values(const std::array<double, N>& values, std::size_t count = N) {
  if (count > N) throw std::invalid_argument("invalid joint count");
  Json::array_t result;
  result.reserve(count);
  for (std::size_t i = 0; i < count; ++i)
    result.emplace_back(Finite(values[i]));
  return result;
}

Json Values(const Joints& joints) {
  return Values(joints.values, joints.count);
}

Json Message(const MessageIdentity& m) {
  return {{"kind", m.kind},
          {"runtime_id", Hex(m.runtime_id)},
          {"supervisor_id", Hex(m.supervisor_id)},
          {"session_id", Hex(m.session_id)},
          {"producer_id", Hex(m.producer_id)},
          {"request_id", m.request_id},
          {"epoch", m.epoch},
          {"proposed_epoch", m.proposed_epoch},
          {"sequence", m.sequence},
          {"source_state_seq", m.source_state_seq},
          {"fault_id", m.fault_id},
          {"stamp_us", m.stamp_us},
          {"operation", m.operation},
          {"status", m.status},
          {"reason", m.reason},
          {"execution_state", m.execution_state},
          {"output_action", m.output_action},
          {"content_digest", Hex(m.content_digest)}};
}

Json Measurements(const Feedback& f) {
  return {{"physics_step", f.physics_step},
          {"engine_time_s", Finite(f.engine_time_s)},
          {"q", Values(f.q)},
          {"dq", Values(f.dq)},
          {"tau", Values(f.tau)},
          {"imu_quaternion", Values(f.imu_quaternion)},
          {"imu_angular_velocity", Values(f.imu_angular_velocity)},
          {"imu_specific_force", Values(f.imu_specific_force)},
          {"base_position", Values(f.base_position)},
          {"base_velocity", Values(f.base_velocity)}};
}

Json PayloadJson(const Hello& h) {
  return {{"role", h.role},
          {"config_digest", Hex(h.config_digest)},
          {"application_digest", Hex(h.application_digest)},
          {"engine_digest", Hex(h.engine_digest)},
          {"runtime_id", Hex(h.runtime_id)},
          {"physics_dt_us", h.physics_dt_us},
          {"control_dt_us", h.control_dt_us}};
}
Json PayloadJson(const Feedback& f) {
  auto result = Measurements(f);
  result["valid"] = f.valid;
  result["imu_valid"] = f.imu_valid;
  if (f.host_stamp_us) result["host_stamp_us"] = f.host_stamp_us;
  return result;
}
Json PayloadJson(const Torque& t) {
  return {{"write_id", t.write_id},
          {"accepted", t.accepted},
          {"state_seq", t.state_seq},
          {"command", Message(t.command)},
          {"tau", Values(t.tau)}};
}
Json PayloadJson(const Manifest& m) {
  return {{"sender", m.sender}, {"message", Message(m.message)}};
}
Json PayloadJson(const Ack& a) {
  return {{"consumer", a.consumer},
          {"disposition", a.disposition},
          {"manifest", PayloadJson(a.manifest)}};
}
Json PayloadJson(const ReleaseArm& a) {
  return {{"tracking_request", Message(a.tracking_request)},
          {"first_command", Message(a.first_command)},
          {"applied_result", Message(a.applied_result)},
          {"tracking_state", Message(a.tracking_state)}};
}
Json PayloadJson(const LeaveReady& r) {
  return {{"stop_request", Message(r.stop_request)},
          {"stop_result", Message(r.stop_result)},
          {"stopped_state", Message(r.stopped_state)}};
}
Json PayloadJson(const LeaveCommitted& c) {
  return {{"proof", PayloadJson(c.proof)},
          {"authorization_revoked", c.authorization_revoked},
          {"session_closed", c.session_closed},
          {"heartbeat_resolved", c.heartbeat_resolved}};
}
Json PayloadJson(const Abort& a) {
  return {{"code", a.code}, {"reason", Hex(a.reason.View())}};
}
Json PayloadJson(const AppliedToStep& a) {
  return {{"write_id", a.write_id},
          {"physics_step_begin", a.physics_step_begin},
          {"physics_step_end", a.physics_step_end}};
}
Json PayloadJson(const PhaseSeal& s) {
  return {{"sender", s.sender},
          {"manifest_count", s.manifest_count},
          {"manifest_digest", Hex(s.manifest_digest)}};
}
Json PayloadJson(const PhaseAck& a) {
  return {{"consumer", a.consumer},
          {"disposition", a.disposition},
          {"seal", PayloadJson(a.seal)}};
}
Json PayloadJson(const InventoryReady& r) {
  return {{"consumer", r.consumer}, {"seal", PayloadJson(r.seal)}};
}
Json PayloadJson(const PublishPermit& p) {
  return {{"seal", PayloadJson(p.seal)}};
}
Json PayloadJson(const TickPermit& p) {
  return {{"role", p.role}, {"stage", p.stage}};
}
Json PayloadJson(const FirstCommandProof& p) {
  return {{"request", Message(p.request)}, {"command", Message(p.command)}};
}
Json PayloadJson(const ShutdownPermit& p) { return {{"role", p.role}}; }
Json PayloadJson(const RuntimeOnlyPermit& p) { return {{"role", p.role}}; }
Json PayloadJson(const ShutdownCommitted& c) {
  return {{"write_id", c.write_id}, {"state_seq", c.state_seq}};
}
Json PayloadJson(const ReleaseCancel& c) { return {{"role", c.role}}; }

constexpr const char* kNames[] = {"Hello",
                                  "Feedback",
                                  "Torque",
                                  "Manifest",
                                  "Ack",
                                  "ReleaseArm",
                                  "LeaveReady",
                                  "LeaveCommitted",
                                  "Abort",
                                  "AppliedToStep",
                                  "PhaseSeal",
                                  "PhaseAck",
                                  "InventoryReady",
                                  "PublishPermit",
                                  "TickPermit",
                                  "FirstCommandProof",
                                  "ShutdownPermit",
                                  "RuntimeOnlyPermit",
                                  "ShutdownCommitted",
                                  "ReleaseCancel"};
static_assert(std::size(kNames) == std::variant_size_v<Payload>);

Json Header(const Json& b) {
  Json clock{{"clock", "simulation"},
             {"clock_domain", "simulation"},
             {"available", true},
             {"clock_run_id", b.at("run_id")},
             {"logical_origin_us", 1},
             {"physics_dt_us", b.at("physics_dt_us")},
             {"control_dt_us", b.at("control_dt_us")}};
  Json provenance{{"engine_factory", "simulation_cpu"},
                  {"python", nullptr},
                  {"dependencies", {{"mujoco", mj_versionString()}}}};
  for (auto key : {"runtime_id", "config_digest", "application_digest",
                   "engine_digest", "engine_config"}) {
    provenance[key] = b.at(key);
  }
  return {
      {"schema", "irmv.simulation_evidence"},
      {"version", 2},
      {"record_type", "header"},
      {"clock", std::move(clock)},
      {"provenance", std::move(provenance)},
      {"host_clock", "linux_clock_monotonic"},
      {"host_origin", "kernel boot; host_*_duration_us are elapsed host time"},
      {"logical_origin",
       "logical_us = 1 + control_step * control_dt_us; phase4 freezes time"},
      {"physics_origin",
       "physics_step starts at 0; completion requires worker feedback"},
      {"acceptance",
       "write_accepted is host handoff; AppliedToStep is "
       "completed engine evidence"},
      {"feedback_units",
       {{"q", "rad"},
        {"dq", "rad/s"},
        {"tau", "Nm actuator generalized force"},
        {"imu_quaternion", "wxyz IMU site to world"},
        {"imu_angular_velocity", "rad/s local IMU site"},
        {"imu_specific_force",
         "m/s^2 local IMU site; includes gravity at rest"},
        {"base_position", "m world"},
        {"base_velocity",
         "free-joint qvel: world linear m/s, local angular rad/s"},
        {"base_quaternion", "wxyz base to world; empty means unavailable"},
        {"engine_time_s", "engine seconds diagnostic"}}}};
}

struct Snapshot : NativeFacts {
  std::uint64_t sequence{};
  protocol::Text64 kind, coordinator_state, release_state;
  protocol::BoundedText<1024> reason, failure;
};

Json EventJson(const Snapshot& s) {
  auto kind = s.kind.View();
  Json result{{"record_type", "event"},
              {"sequence", s.sequence},
              {"kind", kind},
              {"coordinator_state", s.coordinator_state.View()},
              {"host_observed_us", s.host_observed_us}};
  if (s.frame) {
    const auto& f = *s.frame;
    result["control_step"] = f.identity.control_step;
    result["phase"] = f.identity.phase;
    result["logical_us"] = f.identity.logical_us;
    result["frame"] = {{"name", kNames[f.payload.index()]},
                       {"payload", FramePayloadJson(f)}};
  } else {
    result["control_step"] = s.control_step;
    result["phase"] = s.phase;
    result["logical_us"] = s.logical_us;
  }
  const bool event = kind.substr(0, 6) == "event_";
  if (event || kind == "runner_final") {
    result["physics_in_flight"] = s.physics_in_flight;
    result["stop_proven"] = s.stop_proven;
    result["failure"] = s.failure.View();
  }
  if (event) {
    result["peer"] = s.peer;
    result["reason"] = s.reason.View();
    result["released"] = s.released;
    result["host_operation_start_us"] = s.host_operation_start_us;
    result["host_operation_duration_us"] = s.host_operation_duration_us;
    result["host_release_duration_us"] = s.host_release_duration_us;
    result["host_stop_duration_us"] =
        kind == "event_stopped" ? s.host_operation_duration_us : 0;
    result["release_state"] = s.release_state.View();
    result["feedback_validated"] = s.feedback_validated;
    if (s.feedback) {
      const auto& f = *s.feedback;
      auto feedback = Measurements(f);
      feedback["host_stamp_us"] = f.host_stamp_us;
      feedback["base_quaternion"] =
          s.base_quaternion ? Values(*s.base_quaternion) : Json::array();
      result["feedback"] = std::move(feedback);
      result["engine_time_s"] = f.engine_time_s;
      result["completed_physics_step"] = f.physics_step;
    } else {
      result["feedback"] = nullptr;
      result["engine_time_s"] = nullptr;
      result["completed_physics_step"] = nullptr;
    }
  }
  return result;
}

std::string Line(const Json& value) {
  auto line = value.dump(-1, ' ', true);
  if (line.size() > kMaxLine) throw std::invalid_argument("oversized evidence");
  line.push_back('\n');
  return line;
}
}  // namespace

nlohmann::json FramePayloadJson(const Frame& frame) {
  return std::visit([](const auto& p) { return PayloadJson(p); },
                    frame.payload);
}

struct NativeRecord::Impl {
  transport::BoundedChannel<Snapshot, 256> queue;
  Snapshot pending;
  std::uint64_t producer_dropped{};
  std::atomic<bool> done{false};
  bool complete{};
  struct FileCloser {
    void operator()(std::FILE* file) const { std::fclose(file); }
  };
  std::unique_ptr<std::FILE, FileCloser> file;
  std::thread worker;

  bool Write(const std::string& line) {
    return std::fwrite(line.data(), 1, line.size(), file.get()) ==
               line.size() &&
           std::fflush(file.get()) == 0;
  }

  void Run() {
    Snapshot item;
    std::uint64_t written = 0, rejected = 0, failures = 0;
    // Acquire done before the last empty check so a concurrent final offer
    // cannot be missed. Producer counters are immutable after that release.
    while (!done.load(std::memory_order_acquire) || !queue.empty()) {
      if (!queue.TryPop(item)) {
        std::this_thread::sleep_for(std::chrono::milliseconds(1));
        continue;
      }
      try {
        if (Write(Line(EventJson(item)))) {
          ++written;
        } else {
          ++failures;
        }
      } catch (const std::exception&) {
        ++rejected;
      }
    }
    const auto dropped = producer_dropped + rejected;
    const bool footer = Write(Line({{"record_type", "footer"},
                                    {"offered", pending.sequence},
                                    {"written", written},
                                    {"dropped", dropped},
                                    {"write_failures", failures}}));
    complete =
        std::fclose(file.release()) == 0 && footer && !dropped && !failures;
  }
};

NativeRecord::NativeRecord(const std::filesystem::path& path,
                           const Json& bootstrap)
    : impl_(std::make_unique<Impl>()) {
  const auto header = Line(Header(bootstrap));
  impl_->file.reset(std::fopen(path.c_str(), "wx"));
  if (!impl_->file || !impl_->Write(header)) {
    throw std::system_error(errno, std::generic_category(), path.string());
  }
  impl_->worker = std::thread([this] {
    try {
      impl_->Run();
    } catch (const std::exception&) {
      // A failed footer cannot certify a clean recording.
      impl_->complete = false;
    }
  });
}

NativeRecord::~NativeRecord() { Close(); }

bool NativeRecord::Offer(const NativeRow& row) noexcept {
  auto& i = *impl_;
  if (i.done.load(std::memory_order_relaxed)) return false;
  auto& s = i.pending;
  ++s.sequence;
  if (!i.queue.full() && s.kind.Assign(row.kind) &&
      s.coordinator_state.Assign(row.coordinator_state) &&
      s.release_state.Assign(row.release_state) &&
      s.reason.Assign(row.reason) && s.failure.Assign(row.failure)) {
    static_cast<NativeFacts&>(s) = row;
    if (i.queue.TryPush(s)) return true;
  }
  ++i.producer_dropped;
  return false;
}

bool NativeRecord::Close() {
  impl_->done.store(true, std::memory_order_release);
  if (impl_->worker.joinable()) impl_->worker.join();
  return impl_->complete;
}

}  // namespace irmv::simulation
