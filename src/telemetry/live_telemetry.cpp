#include "irmv/telemetry/live_telemetry.hpp"

#include <sys/socket.h>
#include <sys/un.h>
#include <unistd.h>

#include <cerrno>
#include <chrono>
#include <cmath>
#include <cstring>
#include <mutex>
#include <nlohmann/json.hpp>
#include <string>

#include "irmv/configuration/sha256.hpp"
#include "irmv/protocol/types.hpp"
#include "irmv/protocol/validation.hpp"
#include "irmv/telemetry/fault_record.hpp"
#include "irmv/telemetry/record.hpp"
#include "irmv/telemetry/velocity_record.hpp"

namespace irmv::telemetry {
namespace {

using Json = nlohmann::json;

constexpr std::size_t kMaxEnvelopeBytes = 64 * 1024;

struct SendHook {
  int (*hook)(void *context, std::string_view bytes){nullptr};
  void *context{nullptr};
};

std::mutex &HookMutex() {
  static std::mutex mutex;
  return mutex;
}

SendHook &Hook() {
  static SendHook hook;
  return hook;
}

Json EncodeDouble(double value) {
  if (std::isnan(value)) {
    return "NaN";
  }
  if (std::isinf(value)) {
    return value < 0 ? "-Inf" : "+Inf";
  }
  return value;
}

std::string HexId(const protocol::Id &id) {
  static const char kDigits[] = "0123456789abcdef";
  std::string text;
  text.reserve(2 * id.size());
  for (const std::uint8_t byte : id) {
    text.push_back(kDigits[byte >> 4]);
    text.push_back(kDigits[byte & 0x0FU]);
  }
  return text;
}

std::string HexBytes(std::string_view bytes) {
  static const char kDigits[] = "0123456789abcdef";
  std::string text;
  text.reserve(bytes.size() * 2);
  for (const char raw : bytes) {
    const unsigned char byte = static_cast<unsigned char>(raw);
    text.push_back(kDigits[byte >> 4]);
    text.push_back(kDigits[byte & 0x0FU]);
  }
  return text;
}

std::string MetadataString(const Json &metadata, const char *key,
                           const std::string &fallback) {
  if (metadata.contains(key) && metadata[key].is_string()) {
    return metadata[key].get<std::string>();
  }
  return fallback;
}

}  // namespace

struct LiveTelemetrySender::Impl {
  bool enabled{false};
  std::string error;
  std::string emitter_id;
  std::string run_path;
  std::string source;
  std::string host_boot_id;
  int socket_fd{-1};
  sockaddr_un address{};
  socklen_t address_length{0};
  std::uint64_t transport_seq{0};
  std::uint64_t sent{0};
  std::uint64_t failures{0};
  std::uint64_t oversize{0};
};

LiveTelemetrySender::LiveTelemetrySender(LiveTelemetryOptions options,
                                         std::string metadata_json) noexcept
    : impl_(std::make_unique<Impl>()) {
  if (options.socket_path.empty()) {
    impl_->error = "the live telemetry outlet is disabled";
    return;
  }
  const std::string path = options.socket_path.string();
  if (path.size() >= sizeof(impl_->address.sun_path)) {
    impl_->error = "the live telemetry socket path is too long";
    return;
  }
  const Json metadata = Json::parse(metadata_json, nullptr, false);
  if (metadata.is_discarded() || !metadata.is_object()) {
    impl_->error = "the live telemetry metadata is not a JSON object";
    return;
  }
  impl_->source = MetadataString(metadata, "source", "runtime");
  if (impl_->source != "runtime" && impl_->source != "application") {
    impl_->error = "the live telemetry source is not runtime or application";
    return;
  }
  impl_->run_path = MetadataString(metadata, "run_path", "");
  impl_->host_boot_id = std::move(options.host_boot_id);
  std::string clock;
  std::string boot_id;
  if (metadata.contains("clock") && metadata["clock"].is_object()) {
    clock = MetadataString(metadata["clock"], "clock", "");
    boot_id = MetadataString(metadata["clock"], "boot_id", "");
  }
  const std::string config_id = MetadataString(metadata, "config_id", "");
  const std::string layout_id = MetadataString(metadata, "layout_id", "");
  const std::string sample_hz = metadata.contains("sample_hz")
                                    ? metadata["sample_hz"].dump()
                                    : std::string();
  impl_->emitter_id =
      configuration::Sha256(impl_->source + "|" + impl_->run_path + "|" +
                            clock + "|" + boot_id + "|" + config_id + "|" +
                            layout_id + "|" + sample_hz)
          .substr(0, 32);
  impl_->address.sun_family = AF_UNIX;
  std::memcpy(impl_->address.sun_path, path.c_str(), path.size());
  impl_->address_length =
      static_cast<socklen_t>(offsetof(sockaddr_un, sun_path) + path.size() + 1);
  impl_->socket_fd =
      ::socket(AF_UNIX, SOCK_DGRAM | SOCK_CLOEXEC | SOCK_NONBLOCK, 0);
  if (impl_->socket_fd < 0) {
    impl_->error = std::string("the live telemetry socket could not open: ") +
                   std::strerror(errno);
    return;
  }
  impl_->enabled = true;
}

LiveTelemetrySender::~LiveTelemetrySender() {
  if (impl_ && impl_->socket_fd >= 0) {
    ::close(impl_->socket_fd);
    impl_->socket_fd = -1;
  }
}

bool LiveTelemetrySender::TrySend(std::string_view kind,
                                  std::string_view payload_json) noexcept {
  if (!impl_ || !impl_->enabled) {
    return false;
  }
  impl_->transport_seq += 1;
  if (payload_json.size() > kMaxEnvelopeBytes) {
    impl_->oversize += 1;
    return false;
  }
  Json payload = Json::parse(payload_json, nullptr, false);
  if (payload.is_discarded()) {
    impl_->failures += 1;
    return false;
  }
  if (kind == "sample" && payload.contains("host_stamp_us")) {
    payload["host_boot_id"] = impl_->host_boot_id;
  }
  Json envelope;
  envelope["version"] = 1;
  envelope["emitter_id"] = impl_->emitter_id;
  envelope["run_path"] = impl_->run_path;
  envelope["source"] = impl_->source;
  envelope["transport_seq"] = std::to_string(impl_->transport_seq);
  envelope["kind"] = std::string(kind);
  envelope["payload"] = std::move(payload);
  std::string bytes;
  try {
    bytes = envelope.dump(-1, ' ', false, Json::error_handler_t::replace);
  } catch (const std::exception &) {
    impl_->failures += 1;
    return false;
  }
  if (bytes.size() > kMaxEnvelopeBytes) {
    impl_->oversize += 1;
    return false;
  }
  int (*hook)(void *, std::string_view) = nullptr;
  void *hook_context = nullptr;
  {
    const std::lock_guard<std::mutex> lock(HookMutex());
    hook = Hook().hook;
    hook_context = Hook().context;
  }
  bool accepted = false;
  if (hook != nullptr) {
    accepted = hook(hook_context, bytes) == 0;
  } else {
    const ssize_t written =
        ::sendto(impl_->socket_fd, bytes.data(), bytes.size(), MSG_DONTWAIT,
                 reinterpret_cast<const sockaddr *>(&impl_->address),
                 impl_->address_length);
    accepted =
        written >= 0 && static_cast<std::size_t>(written) == bytes.size();
  }
  if (accepted) {
    impl_->sent += 1;
    return true;
  }
  impl_->failures += 1;
  return false;
}

bool LiveTelemetrySender::enabled() const noexcept {
  return impl_ && impl_->enabled;
}

std::uint64_t LiveTelemetrySender::sent() const noexcept {
  return impl_ ? impl_->sent : 0;
}

std::uint64_t LiveTelemetrySender::failures() const noexcept {
  return impl_ ? impl_->failures : 0;
}

std::uint64_t LiveTelemetrySender::oversize() const noexcept {
  return impl_ ? impl_->oversize : 0;
}

std::uint64_t LiveTelemetrySender::transport_seq() const noexcept {
  return impl_ ? impl_->transport_seq : 0;
}

const std::string &LiveTelemetrySender::error() const noexcept {
  static const std::string kEmpty;
  return impl_ ? impl_->error : kEmpty;
}

std::string EncodeLiveSample(const RecordSample &sample) {
  Json payload;
  payload["kind"] = "sample";
  payload["stamp_us"] = std::to_string(sample.stamp_us);
  if (sample.host_stamp_us != 0) {
    payload["host_stamp_us"] = std::to_string(sample.host_stamp_us);
  }
  payload["state_seq"] = std::to_string(sample.state_seq);
  payload["execution_state"] =
      static_cast<std::uint32_t>(sample.execution_state);
  payload["output_action"] = static_cast<std::uint32_t>(sample.output_action);
  payload["stop_reason"] = static_cast<std::uint32_t>(sample.stop_reason);
  payload["fault_id"] = std::to_string(sample.fault_id);
  payload["healthy"] = sample.healthy;
  payload["damping_eligible"] = sample.damping_eligible;
  payload["command_present"] = sample.command_present;
  payload["producer_id"] = HexId(sample.producer_id);
  payload["epoch"] = std::to_string(sample.epoch);
  payload["command_seq"] = std::to_string(sample.command_seq);
  payload["source_state_seq"] = std::to_string(sample.source_state_seq);
  payload["command_rx_us"] = std::to_string(sample.command_rx_us);
  payload["feedback_seq"] = std::to_string(sample.feedback_seq);
  payload["feedback_stamp_us"] = std::to_string(sample.feedback_stamp_us);
  payload["feedback_valid"] = sample.feedback_valid;
  payload["imu_valid"] = sample.imu_valid;
  payload["imu_rx_stamp_us"] = std::to_string(sample.imu_rx_stamp_us);
  payload["send_accepted"] = sample.send_accepted;
  payload["output_valid"] = sample.output_valid;
  payload["joint_count"] = sample.joint_count;
  // The bench latch and its continuously derived readiness. `bench_key` is the
  // effective deployment binding, never a baked-in hint, and `backend` names
  // the runtime that produced this sample ("real" is the only bench source).
  payload["bench_latched"] = sample.bench_latched;
  payload["bench_ready"] = sample.bench_ready;
  payload["bench_key"] = sample.bench_key == '\0'
                             ? std::string("b")
                             : std::string(1, sample.bench_key);
  payload["backend"] = std::string(sample.backend.data());
  payload["bench_pose_available"] = sample.bench_pose_available;
  const std::uint32_t bench_count =
      sample.bench_pose_available
          ? std::min<std::uint32_t>(sample.bench_pose_joint_count,
                                    protocol::kMaxJoints)
          : 0;
  Json bench_joints = Json::array();
  Json bench_q = Json::array();
  Json bench_valid = Json::array();
  for (std::uint32_t index = 0; index < bench_count; ++index) {
    bench_joints.push_back(std::string(sample.bench_pose_joints[index].View()));
    bench_q.push_back(EncodeDouble(sample.bench_pose_measured_q[index]));
    bench_valid.push_back(sample.bench_pose_joint_valid[index]);
  }
  payload["bench_pose_joints"] = std::move(bench_joints);
  payload["bench_pose_measured_q"] = std::move(bench_q);
  payload["bench_pose_joint_valid"] = std::move(bench_valid);
  const std::uint32_t count =
      std::min<std::uint32_t>(sample.joint_count, protocol::kMaxJoints);
  Json orientations = Json::array();
  Json angular = Json::array();
  Json linear = Json::array();
  for (std::size_t axis = 0; axis < 3; ++axis) {
    orientations.push_back(EncodeDouble(sample.imu_orientation_rpy[axis]));
    angular.push_back(EncodeDouble(sample.imu_angular_velocity[axis]));
    linear.push_back(EncodeDouble(sample.imu_linear_acceleration[axis]));
  }
  payload["imu_orientation_rpy"] = std::move(orientations);
  payload["imu_angular_velocity"] = std::move(angular);
  payload["imu_linear_acceleration"] = std::move(linear);
  for (const auto &column :
       {std::pair<const char *,
                  const std::array<double, protocol::kMaxJoints> *>("q",
                                                                    &sample.q),
        std::pair<const char *,
                  const std::array<double, protocol::kMaxJoints> *>("dq",
                                                                    &sample.dq),
        std::pair<const char *,
                  const std::array<double, protocol::kMaxJoints> *>(
            "tau_ff", &sample.tau_ff),
        std::pair<const char *,
                  const std::array<double, protocol::kMaxJoints> *>("kp",
                                                                    &sample.kp),
        std::pair<const char *,
                  const std::array<double, protocol::kMaxJoints> *>("kd",
                                                                    &sample.kd),
        std::pair<const char *,
                  const std::array<double, protocol::kMaxJoints> *>(
            "measured_q", &sample.measured_q),
        std::pair<const char *,
                  const std::array<double, protocol::kMaxJoints> *>(
            "measured_dq", &sample.measured_dq),
        std::pair<const char *,
                  const std::array<double, protocol::kMaxJoints> *>(
            "measured_tau_est", &sample.measured_tau_est),
        std::pair<const char *,
                  const std::array<double, protocol::kMaxJoints> *>(
            "output_torque", &sample.output_torque)}) {
    Json values = Json::array();
    for (std::uint32_t index = 0; index < count; ++index) {
      values.push_back(EncodeDouble((*column.second)[index]));
    }
    payload[column.first] = std::move(values);
  }
  Json valid = Json::array();
  for (std::uint32_t index = 0; index < count; ++index) {
    valid.push_back(sample.joint_valid[index]);
  }
  payload["joint_valid"] = std::move(valid);
  // Both sides of every binding, in the order the run's metadata declares them.
  // The binding name is not repeated per sample; the metadata carries the order
  // and names, so the live tail maps an index to the same identity committed
  // history uses. An unusable field is a validity flag with no value, never a
  // fabricated zero. Raw rotor diagnostics live in their own array and are
  // emitted only where the backend exposed one.
  const std::uint32_t binding_count =
      std::min<std::uint32_t>(sample.parallel.count, kMaxParallelBindings);
  Json parallel = Json::array();
  for (std::uint32_t binding = 0; binding < binding_count; ++binding) {
    const ParallelBindingSample &group = sample.parallel.bindings[binding];
    Json entry;
    entry["binding_index"] = binding;
    entry["pair_valid"] = group.pair_valid;
    entry["motor_stamps_valid"] = group.motor_stamps_valid;
    entry["motor_skew_us"] = std::to_string(group.motor_skew_us);
    Json stamps = Json::array();
    for (const protocol::TimeUs stamp : group.motor_rx_stamp_us) {
      stamps.push_back(std::to_string(stamp));
    }
    entry["motor_rx_stamp_us"] = std::move(stamps);
    const auto encode_axis = [](const ParallelAxisSample &axis) {
      Json value;
      value["source"] = ParallelFeedbackSourceName(axis.source);
      value["position_valid"] = axis.position_valid;
      if (axis.position_valid) {
        value["position"] = EncodeDouble(axis.position);
      }
      value["velocity_valid"] = axis.velocity_valid;
      if (axis.velocity_valid) {
        value["velocity"] = EncodeDouble(axis.velocity);
      }
      value["feedback_torque_valid"] = axis.feedback_torque_valid;
      if (axis.feedback_torque_valid) {
        value["feedback_torque"] = EncodeDouble(axis.feedback_torque);
      }
      return value;
    };
    Json actuators = Json::array();
    for (const ParallelAxisSample &axis : group.actuators) {
      actuators.push_back(encode_axis(axis));
    }
    Json logical_joints = Json::array();
    for (const ParallelAxisSample &axis : group.logical_joints) {
      logical_joints.push_back(encode_axis(axis));
    }
    entry["actuators"] = std::move(actuators);
    entry["logical_joints"] = std::move(logical_joints);
    // Raw rotor diagnostics are persisted in the v5 extension and carried by
    // the operator export. They are not part of the bounded per-sample live
    // envelope, which also carries the bench-pose arrays of a paired Real run;
    // adding them here would push a maximum-capacity frame past 64 KiB.
    parallel.push_back(std::move(entry));
  }
  if (binding_count != 0) {
    payload["parallel_feedback"] = std::move(parallel);
  }
  return payload.dump(-1, ' ', false, Json::error_handler_t::replace);
}

std::string EncodeLiveFault(const RecordedFault &fault) {
  const protocol::FaultDetail &detail = fault.detail;
  Json payload;
  payload["kind"] = "fault";
  payload["record_seq"] = std::to_string(fault.record_seq);
  payload["runtime_id"] = HexId(fault.runtime_id);
  payload["state_seq"] = std::to_string(fault.state_seq);
  payload["fault_id"] = std::to_string(fault.fault_id);
  payload["reason"] = static_cast<std::uint32_t>(detail.reason);
  payload["reason_name"] = protocol::FaultReasonName(detail.reason);
  payload["condition"] = static_cast<std::uint32_t>(detail.condition);
  payload["condition_name"] = protocol::FaultConditionName(detail.condition);
  if (!fault.source_name.View().empty()) {
    payload["source_name"] = std::string(fault.source_name.View());
  }
  payload["joint_index"] = detail.joint_index == protocol::kNoJointIndex
                               ? Json(nullptr)
                               : Json(detail.joint_index);
  payload["error_code"] = detail.error_code;
  payload["observed_value"] = EncodeDouble(detail.observed_value);
  payload["limit"] = EncodeDouble(detail.limit);
  payload["sample_stamp_us"] = std::to_string(detail.sample_stamp_us);
  payload["detected_stamp_us"] = std::to_string(detail.detected_stamp_us);
  payload["output_action"] = static_cast<std::uint32_t>(detail.output_action);
  payload["message"] = std::string(detail.message.View());
  payload["message_hex"] = HexBytes(detail.message.View());
  return payload.dump(-1, ' ', false, Json::error_handler_t::replace);
}

std::string EncodeLiveVelocity(const VelocitySample &sample) {
  Json payload;
  payload["kind"] = "sample";
  payload["stamp_us"] = std::to_string(sample.stamp_us);
  payload["sample_seq"] = std::to_string(sample.sample_seq);
  payload["identity_known"] = sample.identity_known;
  payload["runtime_id"] =
      sample.identity_known ? HexId(sample.runtime_id) : std::string();
  payload["session_id"] =
      sample.identity_known ? HexId(sample.session_id) : std::string();
  payload["latest_state_seq"] = std::to_string(sample.latest_state_seq);
  payload["forward"] = EncodeDouble(sample.forward);
  payload["lateral"] = EncodeDouble(sample.lateral);
  payload["yaw"] = EncodeDouble(sample.yaw);
  return payload.dump(-1, ' ', false, Json::error_handler_t::replace);
}

void SetLiveTelemetrySendHookForTest(int (*hook)(void *context,
                                                 std::string_view bytes),
                                     void *context) noexcept {
  const std::lock_guard<std::mutex> lock(HookMutex());
  Hook().hook = hook;
  Hook().context = context;
}

}  // namespace irmv::telemetry
