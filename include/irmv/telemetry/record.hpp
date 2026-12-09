#pragma once

#include <array>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <string_view>

#include "irmv/protocol/types.hpp"

// One coherent sample of the control loop, and the shape of a gap in a run.
//
// "Coherent" is the whole point: every field of a sample describes the *same*
// tick - the state the runtime published, the command that was in force for it
// and the target that was actually applied - so a reader can never line up a
// position from one tick with a gain from another. The control thread builds
// one sample per recorded tick out of the values it already holds; nothing here
// reads a clock, a device or another thread.
//
// The sample is fixed capacity and trivially copyable: it crosses the bounded
// handoff to the recorder's worker by copy, and the control thread never
// allocates, formats or writes a file.
namespace irmv::telemetry {

// The version of the on-disk sample layout. A reader refuses a run of another
// version instead of reinterpreting its bytes.
//
// 4 added the IMU snapshot of the tick (orientation, angular velocity, linear
// acceleration and its receive stamp), the per-joint torque estimate the
// feedback carried and a per-joint validity flag. Version 3 fixed rows and
// columns are shorter and hold no validity block, so a version 3 run is
// refused, never reinterpreted.
//
// 3 gave every chunk an explicit payload length and a CRC-32 over its own
// header and over its payload, so a chunk that was corrupted in place - a torn
// write, a bad sector, a stray edit - is named as corrupt and contributes no
// rows. Version 2 wrote the same columns but no length and no checksum, so a
// chunk whose length happened to match was decoded as valid data whatever its
// bytes held; version 2 runs are refused, never reinterpreted.
//
// 2 added the joint feedback the tick used (`measured_q`/`measured_dq`), the
// output stage's own result (`output_valid`/`output_torque`) and the session
// sidecar (`sessions.json`). Version 1 carried only the target and the
// feedback's identity, so a reader could not see what the machine measured or
// what it was asked to apply; version 1 runs are refused, never reinterpreted.
//
// Version 5 is the same row layout with one length-checked binary extension:
// the paired observation of every configured parallel binding. It is used only
// for runs that declare `parallel_bindings`; an ordinary run keeps writing
// version 4 so an older consumer continues to read every ordinary run. A
// reader accepts both 4 and 5 but never mixes them within one run - the
// metadata, the index and every chunk must agree on the version and on the
// binding layout the extension was written with.
inline constexpr std::uint32_t kRecordSchemaVersion = 4;
inline constexpr std::uint32_t kRecordSchemaVersionParallelFeedback = 5;

// The largest paired observation a v5 run can hold: one binding per two
// configured joints, matching the hardware contract.
inline constexpr std::size_t kMaxParallelBindings = protocol::kMaxJoints / 2;

// Where one observed coordinate came from. The numeric values are the
// backend's own source values; telemetry repeats them so a stored row does not
// depend on a driver header. Unavailable is the absence of a measurement, never
// a fabricated zero.
enum class ParallelFeedbackSource : std::uint32_t {
  Unavailable = 0,
  RealMeasured = 1,
  SharedSolverDerived = 2,
  SimulationEngineFeedback = 3,
  SimulationEngineSolved = 4,
};

inline const char *ParallelFeedbackSourceName(
    ParallelFeedbackSource source) noexcept {
  switch (source) {
    case ParallelFeedbackSource::RealMeasured:
      return "real_measured";
    case ParallelFeedbackSource::SharedSolverDerived:
      return "shared_solver_derived";
    case ParallelFeedbackSource::SimulationEngineFeedback:
      return "simulation_engine_feedback";
    case ParallelFeedbackSource::SimulationEngineSolved:
      return "simulation_engine_solved";
    default:
      return "unavailable";
  }
}

// One coordinate of one side of a binding. Each field carries its own validity
// because a position can be usable while velocity or torque is not; a false
// validity is the absence of a measurement, not a zero.
struct ParallelAxisSample {
  bool position_valid{false};
  double position{0.0};
  bool velocity_valid{false};
  double velocity{0.0};
  bool feedback_torque_valid{false};
  double feedback_torque{0.0};
  ParallelFeedbackSource source{ParallelFeedbackSource::Unavailable};
};

// Real-only raw rotor diagnostics, measured before driver calibration. They
// are not symmetric axes and are absent when the backend cannot expose them.
struct ParallelRotorSample {
  bool available{false};
  double position_rad{0.0};
  double velocity_rad_s{0.0};
  double current_a{0.0};
  protocol::TimeUs rx_stamp_us{0};
};

// Both sides of one binding in binding order. The axes share the read's tick
// identity even when one side is absent; pair status is separate from per-axis
// validity.
struct ParallelBindingSample {
  std::array<ParallelAxisSample, 2> actuators{};
  std::array<ParallelAxisSample, 2> logical_joints{};
  bool pair_valid{false};
  bool motor_stamps_valid{false};
  std::array<protocol::TimeUs, 2> motor_rx_stamp_us{};
  protocol::TimeUs motor_skew_us{0};
  // Raw diagnostics are kept apart from the four symmetric axes.
  std::array<ParallelRotorSample, 2> rotor{};
};

// Fixed-capacity observation of every configured binding, in metadata order.
struct ParallelFeedbackSample {
  std::uint32_t count{0};
  std::array<ParallelBindingSample, kMaxParallelBindings> bindings{};
};

// The bytes one binding's extension occupies in a v5 row. The width is fixed
// per run so a chunk's payload length validates the extension before a byte is
// decoded.
inline constexpr std::size_t kParallelAxisSampleBytes =
    sizeof(std::uint8_t) + sizeof(double) + sizeof(std::uint8_t) +
    sizeof(double) + sizeof(std::uint8_t) + sizeof(double) +
    sizeof(std::uint32_t);
inline constexpr std::size_t kParallelRotorSampleBytes =
    sizeof(std::uint8_t) + 3 * sizeof(double) + sizeof(std::uint64_t);
inline constexpr std::size_t kParallelBindingSampleBytes =
    4 * kParallelAxisSampleBytes + 2 * sizeof(std::uint8_t) +
    2 * sizeof(std::uint64_t) + sizeof(std::uint64_t) +
    2 * kParallelRotorSampleBytes;
inline constexpr std::size_t kParallelExtensionPerRowBytes =
    sizeof(std::uint32_t);
inline constexpr std::uint64_t ParallelExtensionBytes(
    std::uint32_t rows, std::uint32_t binding_count) noexcept {
  if (binding_count == 0) {
    return 0;
  }
  return static_cast<std::uint64_t>(rows) *
         (kParallelExtensionPerRowBytes +
          static_cast<std::uint64_t>(binding_count) *
              kParallelBindingSampleBytes);
}

// A SHA-256 digest rendered as 64 lower-case hex digits, plus a terminator. A
// session event carries one as fixed storage so the control thread can push it
// without allocating; the runtime itself always writes "unknown".
inline constexpr std::size_t kModelDigestBytes = 65;

// One tick of the run.
struct RecordSample {
  std::uint32_t schema_version{kRecordSchemaVersion};
  // The controller's monotonic time for this tick and the sequence the runtime
  // published it under. A reader aligns a run with the state topic by these two
  // and never by a host clock.
  protocol::TimeUs stamp_us{0};
  protocol::Sequence state_seq{0};

  // The lower layer's present facts for this tick.
  protocol::ExecutionState execution_state{protocol::ExecutionState::Boot};
  protocol::OutputAction output_action{protocol::OutputAction::ZeroTorque};
  protocol::StopReason stop_reason{protocol::StopReason::None};
  protocol::Sequence fault_id{0};
  bool healthy{false};
  bool damping_eligible{false};

  // The command that was in force: the identity it arrived under, the local
  // instant the runtime received it, and the state sequence its generator used.
  // `command_present` is false while no command is in force, which is not the
  // same as a command of all zeros.
  bool command_present{false};
  protocol::Id producer_id{};
  protocol::Sequence epoch{0};
  protocol::Sequence command_seq{0};
  protocol::Sequence source_state_seq{0};
  protocol::TimeUs command_rx_us{0};

  // The coherent feedback snapshot of this tick and whether it was usable. The
  // identity above is not the measurement: `measured_q`/`measured_dq` below are
  // what the machine reported, and they are meaningful only when
  // `feedback_valid` holds and only for the first `joint_count` joints.
  protocol::Sequence feedback_seq{0};
  protocol::TimeUs feedback_stamp_us{0};
  bool feedback_valid{false};
  bool imu_valid{false};

  // The IMU snapshot of this tick, meaningful only while `imu_valid` holds.
  // `imu_orientation_rpy` is roll, pitch, yaw in radians in that order;
  // `imu_angular_velocity` is rad/s and `imu_linear_acceleration` is m/s^2, in
  // the axis frame and order the driver contract defines, which the recorder
  // neither knows nor transforms. `imu_rx_stamp_us` is the host monotonic
  // receive time of the frame the snapshot came from.
  std::array<double, 3> imu_orientation_rpy{};
  std::array<double, 3> imu_angular_velocity{};
  std::array<double, 3> imu_linear_acceleration{};
  protocol::TimeUs imu_rx_stamp_us{0};

  // The final output of this very tick and the host send path's answer to it.
  // `send_accepted` is the host path's answer and is never a device
  // acknowledgement; `output_torque` is the torque the output stage asked the
  // backend to apply, not what the hardware measured.
  bool send_accepted{false};
  bool output_valid{false};

  // The target that was applied, in the configuration's joint order: the first
  // `joint_count` entries of each array are meaningful.
  std::uint32_t joint_count{0};
  std::array<double, protocol::kMaxJoints> q{};
  std::array<double, protocol::kMaxJoints> dq{};
  std::array<double, protocol::kMaxJoints> tau_ff{};
  std::array<double, protocol::kMaxJoints> kp{};
  std::array<double, protocol::kMaxJoints> kd{};
  // The feedback the tick actually used, in the same order. `measured_q` and
  // `measured_dq` are the measured joint position and velocity behind
  // `feedback_seq`, and are meaningful only while `feedback_valid` holds.
  std::array<double, protocol::kMaxJoints> measured_q{};
  std::array<double, protocol::kMaxJoints> measured_dq{};
  // The per-joint torque estimate the feedback carried in the same snapshot as
  // `measured_q`/`measured_dq`, in the configuration's joint order.
  std::array<double, protocol::kMaxJoints> measured_tau_est{};
  // Whether each joint's feedback value was usable this tick. The flag is the
  // contract, not the number: a value behind a false flag is whatever the
  // snapshot held and is not a measurement.
  std::array<bool, protocol::kMaxJoints> joint_valid{};
  // The torques the output stage produced for the backend this tick, meaningful
  // only while `output_valid` holds.
  std::array<double, protocol::kMaxJoints> output_torque{};

  // Both observation sides of every configured parallel binding, in metadata
  // order. Empty for an ordinary one-to-one run. The snapshot is copied from
  // the backend at the sampling boundary, so the control thread never
  // allocates or locks for it; a v5 run stores it as one length-checked
  // extension per row.
  ParallelFeedbackSample parallel{};

  // ---- live-only bench status ---------------------------------------------
  //
  // These fields travel with the sample to the live telemetry socket and are
  // never written into the on-disk row: the current-run view is the only
  // consumer, and history is not evidence of the machine's present standby
  // state. Real Bench readiness comes from per-axis disable submission and
  // fresh standby feedback; Sim reports its virtual actuator latch. The pose
  // fields may carry paired PR coordinates instead of the active AB layout.
  // Sim captures host time alongside logical time for live freshness only.
  protocol::TimeUs host_stamp_us{0};
  bool bench_latched{false};
  bool bench_ready{false};
  char bench_key{'b'};
  std::array<char, 16> backend{};
  bool bench_pose_available{false};
  std::uint32_t bench_pose_joint_count{0};
  std::array<protocol::Text64, protocol::kMaxJoints> bench_pose_joints{};
  std::array<double, protocol::kMaxJoints> bench_pose_measured_q{};
  std::array<bool, protocol::kMaxJoints> bench_pose_joint_valid{};

  bool operator==(const RecordSample &other) const {
    return schema_version == other.schema_version &&
           stamp_us == other.stamp_us && state_seq == other.state_seq &&
           execution_state == other.execution_state &&
           output_action == other.output_action &&
           stop_reason == other.stop_reason && fault_id == other.fault_id &&
           healthy == other.healthy &&
           damping_eligible == other.damping_eligible &&
           command_present == other.command_present &&
           producer_id == other.producer_id && epoch == other.epoch &&
           command_seq == other.command_seq &&
           source_state_seq == other.source_state_seq &&
           command_rx_us == other.command_rx_us &&
           feedback_seq == other.feedback_seq &&
           feedback_stamp_us == other.feedback_stamp_us &&
           feedback_valid == other.feedback_valid &&
           imu_valid == other.imu_valid &&
           imu_orientation_rpy == other.imu_orientation_rpy &&
           imu_angular_velocity == other.imu_angular_velocity &&
           imu_linear_acceleration == other.imu_linear_acceleration &&
           imu_rx_stamp_us == other.imu_rx_stamp_us &&
           send_accepted == other.send_accepted &&
           output_valid == other.output_valid &&
           joint_count == other.joint_count && q == other.q && dq == other.dq &&
           tau_ff == other.tau_ff && kp == other.kp && kd == other.kd &&
           measured_q == other.measured_q && measured_dq == other.measured_dq &&
           measured_tau_est == other.measured_tau_est &&
           joint_valid == other.joint_valid &&
           output_torque == other.output_torque &&
           SameParallel(other.parallel) &&
           host_stamp_us == other.host_stamp_us &&
           bench_latched == other.bench_latched &&
           bench_ready == other.bench_ready && bench_key == other.bench_key &&
           backend == other.backend &&
           bench_pose_available == other.bench_pose_available &&
           bench_pose_joint_count == other.bench_pose_joint_count &&
           bench_pose_measured_q == other.bench_pose_measured_q &&
           bench_pose_joint_valid == other.bench_pose_joint_valid &&
           SameBenchPoseNames(other);
  }

 private:
  bool SameParallel(const ParallelFeedbackSample &other) const {
    if (parallel.count != other.count) {
      return false;
    }
    for (std::uint32_t index = 0; index < parallel.count; ++index) {
      const ParallelBindingSample &left = parallel.bindings[index];
      const ParallelBindingSample &right = other.bindings[index];
      if (left.pair_valid != right.pair_valid ||
          left.motor_stamps_valid != right.motor_stamps_valid ||
          left.motor_rx_stamp_us != right.motor_rx_stamp_us ||
          left.motor_skew_us != right.motor_skew_us) {
        return false;
      }
      for (std::size_t axis = 0; axis < 2; ++axis) {
        const ParallelAxisSample &left_motor = left.actuators[axis];
        const ParallelAxisSample &right_motor = right.actuators[axis];
        if (left_motor.position_valid != right_motor.position_valid ||
            left_motor.position != right_motor.position ||
            left_motor.velocity_valid != right_motor.velocity_valid ||
            left_motor.velocity != right_motor.velocity ||
            left_motor.feedback_torque_valid !=
                right_motor.feedback_torque_valid ||
            left_motor.feedback_torque != right_motor.feedback_torque ||
            left_motor.source != right_motor.source) {
          return false;
        }
        const ParallelAxisSample &left_logical = left.logical_joints[axis];
        const ParallelAxisSample &right_logical = right.logical_joints[axis];
        if (left_logical.position_valid != right_logical.position_valid ||
            left_logical.position != right_logical.position ||
            left_logical.velocity_valid != right_logical.velocity_valid ||
            left_logical.velocity != right_logical.velocity ||
            left_logical.feedback_torque_valid !=
                right_logical.feedback_torque_valid ||
            left_logical.feedback_torque != right_logical.feedback_torque ||
            left_logical.source != right_logical.source) {
          return false;
        }
        const ParallelRotorSample &left_rotor = left.rotor[axis];
        const ParallelRotorSample &right_rotor = right.rotor[axis];
        if (left_rotor.available != right_rotor.available ||
            left_rotor.position_rad != right_rotor.position_rad ||
            left_rotor.velocity_rad_s != right_rotor.velocity_rad_s ||
            left_rotor.current_a != right_rotor.current_a ||
            left_rotor.rx_stamp_us != right_rotor.rx_stamp_us) {
          return false;
        }
      }
    }
    return true;
  }

  bool SameBenchPoseNames(const RecordSample &other) const {
    for (std::size_t index = 0; index < protocol::kMaxJoints; ++index) {
      if (bench_pose_joints[index].View() !=
          other.bench_pose_joints[index].View()) {
        return false;
      }
    }
    return true;
  }

 public:
};

// One authorization context the runtime adopted, for the recorder's session
// sidecar. A session is not a tick: the runtime emits one of these when the
// context it observes changes - a new epoch, a new producer, or the context
// ending - never once per recorded sample.
//
// The runtime holds no model and must not link the inference stack, so it has
// no digest to write and never invents one: `model_sha256` carries the literal
// "unknown". A real digest belongs to the application, the only side that
// loaded a model, and travels in the application's own session record. The type
// is fixed capacity and trivially copyable, so the control thread can push it
// onto the bounded session handoff without allocating, blocking or throwing.
struct RecordSessionEvent {
  std::uint32_t schema_version{kRecordSchemaVersion};
  // The runtime instance and session whose context this is, and the producer
  // and epoch that authorized it.
  protocol::Id runtime_id{};
  protocol::Id session_id{};
  protocol::Id producer_id{};
  protocol::Sequence epoch{0};
  // The tick the context was adopted on: its controller stamp and the sequence
  // the runtime published it under.
  protocol::TimeUs stamp_us{0};
  protocol::Sequence state_seq{0};
  // The gains of the first command adopted with this context, in the
  // configuration's canonical joint order: the first `joint_count` entries are
  // meaningful.
  std::uint32_t joint_count{0};
  std::array<double, protocol::kMaxJoints> kp{};
  std::array<double, protocol::kMaxJoints> kd{};
  // The model digest the application ran, or "unknown". Never derived here.
  std::array<char, kModelDigestBytes> model_sha256{};

  bool operator==(const RecordSessionEvent &other) const {
    return schema_version == other.schema_version &&
           runtime_id == other.runtime_id && session_id == other.session_id &&
           producer_id == other.producer_id && epoch == other.epoch &&
           stamp_us == other.stamp_us && state_seq == other.state_seq &&
           joint_count == other.joint_count && kp == other.kp &&
           kd == other.kd && model_sha256 == other.model_sha256;
  }
};

// Why samples are missing from a run.
enum class RecordGapReason : std::uint32_t {
  None = 0,
  // The handoff to the recorder's worker was full when the control thread
  // offered the sample: the tick ran on, and the loss is recorded rather than
  // paid for with a delay.
  QueueFull = 1,
  // The recorder could not write a chunk: a full disk, a permission change, a
  // removed directory. The control loop is unaffected and every later sample of
  // that stretch is missing too.
  WriteFailed = 2,
  // Recording stopped while samples were still arriving.
  Stopped = 3,
};

// One stretch of missing samples, in the sequence space the runtime published.
// A reader that walks a run reports its gaps instead of presenting the samples
// around them as consecutive.
struct RecordGap {
  protocol::Sequence first_seq{0};
  protocol::Sequence last_seq{0};
  protocol::TimeUs first_stamp_us{0};
  protocol::TimeUs last_stamp_us{0};
  std::uint64_t dropped{0};
  RecordGapReason reason{RecordGapReason::None};
};

// One chunk file as it lies on disk. The layout is fixed by the schema version
// and shared by the writer and every reader, so both sides agree on where a
// field is rather than each holding its own copy of the offsets.
//
// A chunk is a fixed header, then the payload: the fixed-width per-row fields,
// then nine column-major joint columns of doubles, then one row-major byte of
// joint validity per value. The header carries the payload's exact length and
// two CRC-32 checksums, so a reader can tell a corrupt chunk from a truncated
// one before it trusts a single row:
//
//   offset  size  field
//   0       8     magic (`kChunkMagic`)
//   8       4     schema version (u32)
//   12      4     joint count (u32)
//   16      4     row count (u32)
//   20      4     payload length in bytes (u32)
//   24      8     first stamp (u64)
//   32      8     last stamp (u64)
//   40      8     first state sequence (u64)
//   48      8     last state sequence (u64)
//   56      4     CRC-32 of the payload (u32)
//   60      4     CRC-32 of the header's first 60 bytes (u32)
//
// The header checksum covers the length field and every other structural field,
// which is what lets a corrupt length be named as corruption instead of being
// mistaken for a short file: a file cut short by a crash cannot have a valid
// header checksum over a wrong length, and a file whose length was edited
// cannot either. The payload checksum covers the rows; a chunk whose bytes no
// longer match the checksum they were written with contributes no rows.
inline constexpr char kChunkMagic[8] = {'I', 'R', 'M', 'V', 'C', 'H', '0', '1'};
// The fixed header's size, the payload's checksum offset and the header's own
// checksum offset. The payload follows the header.
inline constexpr std::size_t kChunkHeaderBytes = 64;
inline constexpr std::size_t kChunkPayloadCrcOffset = 56;
inline constexpr std::size_t kChunkHeaderCrcOffset = 60;
// The fixed-width part of one row, before the column-major joint columns: two
// u64, three u32, a u64, seven flag bytes, the producer identity, six u64, the
// nine IMU doubles (orientation, angular velocity, linear acceleration) and the
// IMU receive stamp as a u64.
inline constexpr std::size_t kChunkFixedRowBytes =
    2 * sizeof(std::uint64_t) + 3 * sizeof(std::uint32_t) +
    sizeof(std::uint64_t) + 7 * sizeof(std::uint8_t) + protocol::kIdSize +
    6 * sizeof(std::uint64_t) + 9 * sizeof(double) + sizeof(std::uint64_t);

// The payload length a chunk of `rows` rows and `joint_count` joints must
// declare: the fixed-width rows, nine column-major double columns of
// `rows * joint_count` values, and the row-major validity block of one byte per
// value. A header that declares another length cannot describe those rows, and
// the reader refuses it rather than reading past it.
inline constexpr std::uint64_t ChunkPayloadBytes(
    std::uint32_t rows, std::uint32_t joint_count,
    std::uint32_t parallel_binding_count = 0) {
  const std::uint64_t values = static_cast<std::uint64_t>(rows) * joint_count;
  return static_cast<std::uint64_t>(rows) * kChunkFixedRowBytes +
         9 * values * sizeof(double) + values * sizeof(std::uint8_t) +
         ParallelExtensionBytes(rows, parallel_binding_count);
}

// The CRC-32 of the buffer (the IEEE 802.3 polynomial, reflected). A chunk
// carries one over its payload and one over its header, so a reader can tell
// corruption in place from a file that was cut short.
//
// Eight slicing tables make the whole-chunk checksum a few loads per eight
// bytes. A thirty-minute 64-joint run is almost a gigabyte that every first
// window verifies, so a byte-at-a-time bit loop dominated the query. The tables
// are immutable after their first construction; there is no lock or mutable
// cache on the path.
inline const std::array<std::array<std::uint32_t, 256>, 8> &ChunkCrcTables() {
  static const std::array<std::array<std::uint32_t, 256>, 8> tables = [] {
    std::array<std::array<std::uint32_t, 256>, 8> values{};
    for (std::uint32_t index = 0; index < 256; ++index) {
      std::uint32_t value = index;
      for (int bit = 0; bit < 8; ++bit) {
        const std::uint32_t mask = 0U - (value & 1U);
        value = (value >> 1) ^ (0xEDB88320U & mask);
      }
      values[0][index] = value;
    }
    for (std::size_t table = 1; table < values.size(); ++table) {
      for (std::size_t index = 0; index < 256; ++index) {
        const std::uint32_t previous = values[table - 1][index];
        values[table][index] = values[0][previous & 0xFFU] ^ (previous >> 8);
      }
    }
    return values;
  }();
  return tables;
}

inline std::uint32_t LoadCrc32(const std::uint8_t *bytes) {
  // The target platform is little-endian x86-64; the four bytes are combined in
  // that order by the slicing-by-eight recurrence.
  std::uint32_t value = 0;
  std::memcpy(&value, bytes, sizeof(value));
  return value;
}

inline std::uint32_t ChunkCrc32(const std::uint8_t *bytes,
                                std::size_t size) noexcept {
  const auto &tables = ChunkCrcTables();
  std::uint32_t crc = 0xFFFFFFFFU;
  std::size_t index = 0;
  while (index + 8 <= size) {
    const std::uint32_t one = crc ^ LoadCrc32(bytes + index);
    const std::uint32_t two = LoadCrc32(bytes + index + 8 - 4);
    crc = tables[7][one & 0xFFU] ^ tables[6][(one >> 8) & 0xFFU] ^
          tables[5][(one >> 16) & 0xFFU] ^ tables[4][(one >> 24) & 0xFFU] ^
          tables[3][two & 0xFFU] ^ tables[2][(two >> 8) & 0xFFU] ^
          tables[1][(two >> 16) & 0xFFU] ^ tables[0][(two >> 24) & 0xFFU];
    index += 8;
  }
  for (; index < size; ++index) {
    crc = tables[0][(crc ^ bytes[index]) & 0xFFU] ^ (crc >> 8);
  }
  return ~crc;
}

// The name of a level of a run that a reader can find without a clock: the
// directory of one run and the files inside it.
inline constexpr std::string_view kRecordMetadataFile = "meta.json";
inline constexpr std::string_view kRecordIndexFile = "index.json";
inline constexpr std::string_view kRecordSessionsFile = "sessions.json";
inline constexpr std::string_view kRecordChunkPrefix = "chunk_";
inline constexpr std::string_view kRecordChunkSuffix = ".bin";

}  // namespace irmv::telemetry
