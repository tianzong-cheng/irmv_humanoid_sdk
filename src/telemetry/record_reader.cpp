#include "irmv/telemetry/record_reader.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <fstream>
#include <iterator>
#include <limits>
#include <nlohmann/json.hpp>
#include <string>
#include <vector>

namespace irmv::telemetry {
namespace {

using Json = nlohmann::json;

bool SupportedSchemaVersion(std::uint32_t version) noexcept {
  return version == kRecordSchemaVersion ||
         version == kRecordSchemaVersionParallelFeedback;
}

std::string SupportedSchemaVersions() {
  return std::to_string(kRecordSchemaVersion) + " or " +
         std::to_string(kRecordSchemaVersionParallelFeedback);
}

std::uint32_t ParallelBindingCount(const RunMetadata &metadata) noexcept {
  return static_cast<std::uint32_t>(metadata.parallel_bindings.size());
}

// A cursor over the raw bytes of one chunk. It never reads past the end: a
// short file is reported, not read into.
class Cursor {
 public:
  Cursor(const std::vector<std::uint8_t> &bytes, std::size_t offset)
      : bytes_(bytes), offset_(offset) {}

  bool U8(std::uint8_t *out) {
    if (offset_ + 1 > bytes_.size()) {
      return false;
    }
    *out = bytes_[offset_];
    offset_ += 1;
    return true;
  }

  bool U32(std::uint32_t *out) {
    if (offset_ + 4 > bytes_.size()) {
      return false;
    }
    std::uint32_t value = 0;
    for (int shift = 0; shift < 32; shift += 8) {
      value |= static_cast<std::uint32_t>(bytes_[offset_++]) << shift;
    }
    *out = value;
    return true;
  }

  bool U64(std::uint64_t *out) {
    if (offset_ + 8 > bytes_.size()) {
      return false;
    }
    std::uint64_t value = 0;
    for (int shift = 0; shift < 64; shift += 8) {
      value |= static_cast<std::uint64_t>(bytes_[offset_++]) << shift;
    }
    *out = value;
    return true;
  }

  bool Double(double *out) {
    std::uint64_t bits = 0;
    if (!U64(&bits)) {
      return false;
    }
    std::memcpy(out, &bits, sizeof(*out));
    return true;
  }

  bool Skip(std::size_t count) {
    if (offset_ + count > bytes_.size()) {
      return false;
    }
    offset_ += count;
    return true;
  }

  bool Bytes(std::uint8_t *out, std::size_t count) {
    if (offset_ + count > bytes_.size()) {
      return false;
    }
    std::memcpy(out, bytes_.data() + offset_, count);
    offset_ += count;
    return true;
  }

 private:
  const std::vector<std::uint8_t> &bytes_;
  std::size_t offset_;
};

bool ReadFile(const std::filesystem::path &path,
              std::vector<std::uint8_t> *bytes) {
  std::ifstream file(path, std::ios::binary);
  if (!file) {
    return false;
  }
  file.seekg(0, std::ios::end);
  const std::streamoff size = file.tellg();
  if (size < 0) {
    return false;
  }
  file.seekg(0, std::ios::beg);
  bytes->resize(static_cast<std::size_t>(size));
  if (size > 0) {
    file.read(reinterpret_cast<char *>(bytes->data()), size);
  }
  return file.good() || file.eof();
}

bool ReadJson(const std::filesystem::path &path, Json *out) {
  std::ifstream file(path);
  if (!file) {
    return false;
  }
  *out = Json::parse(file, nullptr, false);
  return !out->is_discarded();
}

// Reads the header of one committed chunk. Only a file that is whole - exactly
// the bytes its valid header describes - is a committed chunk; a `.part` file,
// a truncated tail or a chunk of another layout is not recovered into the
// index. The payload checksum is left to ReadRange, which names a corrupt chunk
// instead of silently dropping it.
bool ReadChunkInfo(const std::filesystem::path &path,
                   const RunMetadata &metadata, ChunkInfo *info,
                   std::string *error) {
  std::ifstream file(path, std::ios::binary);
  if (!file) {
    return false;
  }
  file.seekg(0, std::ios::end);
  const std::streamoff size = file.tellg();
  if (size < static_cast<std::streamoff>(kChunkHeaderBytes)) {
    return false;
  }
  file.seekg(0, std::ios::beg);
  std::vector<std::uint8_t> bytes(kChunkHeaderBytes);
  file.read(reinterpret_cast<char *>(bytes.data()),
            static_cast<std::streamsize>(bytes.size()));
  if (file.gcount() != static_cast<std::streamsize>(bytes.size()) ||
      std::memcmp(bytes.data(), kChunkMagic, sizeof(kChunkMagic)) != 0) {
    return false;
  }
  Cursor header(bytes, sizeof(kChunkMagic));
  std::uint32_t schema_version = 0;
  std::uint32_t joint_count = 0;
  std::uint32_t row_count = 0;
  std::uint32_t payload_length = 0;
  std::uint64_t first_stamp = 0;
  std::uint64_t last_stamp = 0;
  std::uint64_t first_seq = 0;
  std::uint64_t last_seq = 0;
  std::uint32_t payload_crc = 0;
  std::uint32_t header_crc = 0;
  if (!header.U32(&schema_version) || !header.U32(&joint_count) ||
      !header.U32(&row_count) || !header.U32(&payload_length) ||
      !header.U64(&first_stamp) || !header.U64(&last_stamp) ||
      !header.U64(&first_seq) || !header.U64(&last_seq) ||
      !header.U32(&payload_crc) || !header.U32(&header_crc)) {
    return false;
  }
  static_cast<void>(payload_crc);
  if (schema_version != metadata.schema_version ||
      joint_count != metadata.joint_count ||
      header_crc != ChunkCrc32(bytes.data(), kChunkHeaderCrcOffset) ||
      payload_length != ChunkPayloadBytes(row_count, joint_count,
                                          ParallelBindingCount(metadata)) ||
      static_cast<std::uint64_t>(size) != kChunkHeaderBytes + payload_length) {
    if (error != nullptr) {
      *error = path.filename().string() + " is not a committed chunk";
    }
    return false;
  }
  info->file = path.filename().string();
  info->rows = row_count;
  info->first_stamp_us = first_stamp;
  info->last_stamp_us = last_stamp;
  info->first_state_seq = first_seq;
  info->last_state_seq = last_seq;
  return true;
}

// One hex digit, or -1. The identity rendering the writer and the tools share
// is lower-case hex; this reads back the same 16 bytes.
int HexDigit(char text) {
  if (text >= '0' && text <= '9') {
    return text - '0';
  }
  if (text >= 'a' && text <= 'f') {
    return text - 'a' + 10;
  }
  if (text >= 'A' && text <= 'F') {
    return text - 'A' + 10;
  }
  return -1;
}

// Decodes a 32-hex-digit identity into `id`. A string of the wrong length or
// with a non-hex character leaves the zero identity rather than a half-decoded
// one: an identity is compared, not guessed at.
void IdFromHex(const std::string &text, protocol::Id *id) {
  if (text.size() != 2 * id->size()) {
    return;
  }
  for (std::size_t index = 0; index < id->size(); ++index) {
    const int high = HexDigit(text[2 * index]);
    const int low = HexDigit(text[2 * index + 1]);
    if (high < 0 || low < 0) {
      return;
    }
    (*id)[index] = static_cast<std::uint8_t>((high << 4) | low);
  }
}

// One chunk decoded into rows. The columns are read in the order the writer
// wrote them, but only after the chunk has proved itself: the header's checksum
// and the payload's checksum are verified first, and their verdict is reported
// through `corrupt`. A chunk that does not hold exactly the bytes its header
// promises is a truncation, reported through `complete` false, never a byte
// that was corrupted in place. What is returned as rows depends on where the
// truncation fell: a truncation among the fixed-width per-row fields leaves
// every earlier row whole, so those rows are returned; a truncation inside the
// column-major joint columns leaves no whole row, so none is returned. A
// corrupt chunk is never decoded at all - a flipped byte would otherwise become
// a value the run never recorded, which is exactly what the checksums exist to
// prevent - and it is the caller that learns, by name, which file was refused.
bool DecodeChunk(const std::vector<std::uint8_t> &bytes,
                 const RunMetadata &metadata, const ChunkProjection *projection,
                 std::vector<RecordSample> *rows, bool *complete, bool *corrupt,
                 std::string *error) {
  *complete = false;
  *corrupt = false;
  error->clear();
  if (bytes.size() < sizeof(kChunkMagic)) {
    // Too short to even hold the magic: a truncation, not corruption.
    return false;
  }
  if (std::memcmp(bytes.data(), kChunkMagic, sizeof(kChunkMagic)) != 0) {
    // A file that does not start with the magic is not a chunk this build
    // wrote; it is named corrupt rather than parsed as one.
    *corrupt = true;
    *error = "the chunk does not start with the chunk magic";
    return false;
  }
  if (bytes.size() < kChunkHeaderBytes) {
    // The header itself is cut short: nothing to check a length or a checksum
    // against, so this is a truncation.
    return false;
  }
  Cursor header(bytes, sizeof(kChunkMagic));
  std::uint32_t schema_version = 0;
  std::uint32_t joint_count = 0;
  std::uint32_t row_count = 0;
  std::uint32_t payload_length = 0;
  std::uint64_t first_stamp = 0;
  std::uint64_t last_stamp = 0;
  std::uint64_t first_seq = 0;
  std::uint64_t last_seq = 0;
  std::uint32_t payload_crc = 0;
  std::uint32_t header_crc = 0;
  if (!header.U32(&schema_version) || !header.U32(&joint_count) ||
      !header.U32(&row_count) || !header.U32(&payload_length) ||
      !header.U64(&first_stamp) || !header.U64(&last_stamp) ||
      !header.U64(&first_seq) || !header.U64(&last_seq) ||
      !header.U32(&payload_crc) || !header.U32(&header_crc)) {
    return false;
  }
  // The version is checked before a single row is parsed, so a chunk of another
  // schema is named and refused rather than reinterpreted: its rows mean
  // something else, and reading them with this layout would silently misalign
  // every field after the header.
  if (!SupportedSchemaVersion(schema_version) ||
      schema_version != metadata.schema_version) {
    *error = "a chunk declares schema version " +
             std::to_string(schema_version) + ", the run declares " +
             std::to_string(metadata.schema_version) +
             " and this build reads " + SupportedSchemaVersions();
    return false;
  }
  // The header's own checksum is verified before any structural field is
  // trusted. It covers the payload length, so a length corrupted in place is
  // named here as corruption instead of being read as a file that was cut
  // short - the two demand different answers from a reader.
  if (header_crc != ChunkCrc32(bytes.data(), kChunkHeaderCrcOffset)) {
    *corrupt = true;
    *error = "the chunk header checksum did not match";
    return false;
  }
  if (joint_count != metadata.joint_count) {
    // A chunk of another layout is not this run's data.
    return false;
  }
  if (payload_length != ChunkPayloadBytes(row_count, joint_count,
                                          ParallelBindingCount(metadata))) {
    // A header whose length cannot hold its own rows is corrupt, and reading it
    // would mean trusting a number the chunk's own checksum already vouched for
    // against the layout this schema fixes.
    *corrupt = true;
    *error = "the chunk declares a payload length its rows cannot hold";
    return false;
  }
  const std::size_t payload_bytes = bytes.size() - kChunkHeaderBytes;
  if (payload_bytes > payload_length) {
    // More bytes than the header describes: the file is not this chunk.
    *corrupt = true;
    *error = "the chunk holds more bytes than its header declares";
    return false;
  }
  const bool whole = payload_bytes == payload_length;
  if (whole && payload_crc != ChunkCrc32(bytes.data() + kChunkHeaderBytes,
                                         payload_length)) {
    // The header and the length are intact but the rows are not: the one case
    // the length alone cannot catch, and the one that must never be read out as
    // data.
    *corrupt = true;
    *error = "the chunk payload checksum did not match";
    return false;
  }
  Cursor cursor(bytes, kChunkHeaderBytes);
  std::vector<RecordSample> decoded;
  decoded.reserve(row_count);
  for (std::uint32_t index = 0; index < row_count; ++index) {
    RecordSample sample;
    std::uint64_t stamp = 0;
    std::uint64_t state_seq = 0;
    std::uint32_t state = 0;
    std::uint32_t output = 0;
    std::uint32_t stop = 0;
    std::uint64_t fault_id = 0;
    std::uint8_t healthy = 0;
    std::uint8_t damping_eligible = 0;
    std::uint8_t command_present = 0;
    std::uint8_t feedback_valid = 0;
    std::uint8_t imu_valid = 0;
    std::uint8_t send_accepted = 0;
    std::uint8_t output_valid = 0;
    std::uint64_t epoch = 0;
    std::uint64_t command_seq = 0;
    std::uint64_t source_state_seq = 0;
    std::uint64_t command_rx_us = 0;
    std::uint64_t feedback_seq = 0;
    std::uint64_t feedback_stamp_us = 0;
    std::array<double, 9> imu_values{};
    std::uint64_t imu_rx_stamp_us = 0;
    bool fixed_ok =
        cursor.U64(&stamp) && cursor.U64(&state_seq) && cursor.U32(&state) &&
        cursor.U32(&output) && cursor.U32(&stop) && cursor.U64(&fault_id) &&
        cursor.U8(&healthy) && cursor.U8(&damping_eligible) &&
        cursor.U8(&command_present) && cursor.U8(&feedback_valid) &&
        cursor.U8(&imu_valid) && cursor.U8(&send_accepted) &&
        cursor.U8(&output_valid) &&
        cursor.Bytes(sample.producer_id.data(), sample.producer_id.size()) &&
        cursor.U64(&epoch) && cursor.U64(&command_seq) &&
        cursor.U64(&source_state_seq) && cursor.U64(&command_rx_us) &&
        cursor.U64(&feedback_seq) && cursor.U64(&feedback_stamp_us);
    for (std::size_t index = 0; fixed_ok && index < imu_values.size();
         ++index) {
      fixed_ok = cursor.Double(&imu_values[index]);
    }
    fixed_ok = fixed_ok && cursor.U64(&imu_rx_stamp_us);
    if (!fixed_ok) {
      *rows = std::move(decoded);
      return true;
    }
    sample.schema_version = schema_version;
    sample.stamp_us = stamp;
    sample.state_seq = state_seq;
    sample.execution_state = static_cast<protocol::ExecutionState>(state);
    sample.output_action = static_cast<protocol::OutputAction>(output);
    sample.stop_reason = static_cast<protocol::StopReason>(stop);
    sample.fault_id = fault_id;
    sample.healthy = healthy != 0;
    sample.damping_eligible = damping_eligible != 0;
    sample.command_present = command_present != 0;
    sample.feedback_valid = feedback_valid != 0;
    sample.imu_valid = imu_valid != 0;
    sample.send_accepted = send_accepted != 0;
    sample.output_valid = output_valid != 0;
    sample.epoch = epoch;
    sample.command_seq = command_seq;
    sample.source_state_seq = source_state_seq;
    sample.command_rx_us = command_rx_us;
    sample.feedback_seq = feedback_seq;
    sample.feedback_stamp_us = feedback_stamp_us;
    for (std::size_t axis = 0; axis < 3; ++axis) {
      sample.imu_orientation_rpy[axis] = imu_values[axis];
      sample.imu_angular_velocity[axis] = imu_values[3 + axis];
      sample.imu_linear_acceleration[axis] = imu_values[6 + axis];
    }
    sample.imu_rx_stamp_us = imu_rx_stamp_us;
    sample.joint_count = joint_count;
    decoded.push_back(sample);
  }
  // The joint columns follow, one column at a time, in the order the writer
  // wrote them: the applied target (`q`, `dq`, `tau_ff`, `kp`, `kd`), the
  // measured feedback (`measured_q`, `measured_dq`), the output stage's torque
  // (`output_torque`) and the ninth column, the torque estimate
  // (`measured_tau_est`). Each column is `row_count * joint_count` values wide,
  // so a truncation part-way through it leaves the tail of that column - and
  // every column after it - missing from *every* row. There is therefore no row
  // that was decoded whole, and none is returned: a half-read column would
  // otherwise leave the zero a row never received indistinguishable from a
  // stored zero, which is exactly what a reader cannot afford. The chunk is
  // still reported through `complete` false, so the caller learns the run is
  // short.
  const auto joint_selected = [projection](std::uint32_t joint) {
    if (projection == nullptr || projection->joints.empty()) {
      return true;
    }
    return std::binary_search(projection->joints.begin(),
                              projection->joints.end(), joint);
  };
  for (int column = 0; column < 9; ++column) {
    if (projection != nullptr &&
        (projection->fields_mask & (1U << column)) == 0) {
      if (!cursor.Skip(static_cast<std::size_t>(row_count) * joint_count *
                       sizeof(double))) {
        rows->clear();
        return true;
      }
      continue;
    }
    for (std::uint32_t row = 0; row < row_count; ++row) {
      for (std::uint32_t joint = 0; joint < joint_count; ++joint) {
        if (!joint_selected(joint)) {
          if (!cursor.Skip(sizeof(double))) {
            rows->clear();
            return true;
          }
          continue;
        }
        double value = 0.0;
        if (!cursor.Double(&value)) {
          rows->clear();
          return true;
        }
        RecordSample &sample = decoded[row];
        switch (column) {
          case 0:
            sample.q[joint] = value;
            break;
          case 1:
            sample.dq[joint] = value;
            break;
          case 2:
            sample.tau_ff[joint] = value;
            break;
          case 3:
            sample.kp[joint] = value;
            break;
          case 4:
            sample.kd[joint] = value;
            break;
          case 5:
            sample.measured_q[joint] = value;
            break;
          case 6:
            sample.measured_dq[joint] = value;
            break;
          case 7:
            sample.output_torque[joint] = value;
            break;
          default:
            sample.measured_tau_est[joint] = value;
            break;
        }
      }
    }
  }
  // The validity block is row-major, after every double column: one byte per
  // joint of a row. A truncation here leaves the validity of that row and every
  // row after it unknown, so no row is returned - a value behind a guessed flag
  // would be indistinguishable from a measurement.
  for (std::uint32_t row = 0; row < row_count; ++row) {
    for (std::uint32_t joint = 0; joint < joint_count; ++joint) {
      std::uint8_t valid = 0;
      if (!cursor.U8(&valid)) {
        rows->clear();
        return true;
      }
      if (joint_selected(joint)) {
        decoded[row].joint_valid[joint] = valid != 0;
      }
    }
  }
  // A version-5 run ends every row with the fixed-width paired-observation
  // extension. Its width was validated against the header's payload length
  // before a row was decoded, but the bytes can still end early: a chunk cut
  // inside the extension leaves no row with a complete extension, so no row is
  // returned. The run is still named as truncated rather than silently
  // presenting the version-4 part as if the pair had been observed.
  const std::uint32_t binding_count = ParallelBindingCount(metadata);
  if (binding_count != 0) {
    for (std::uint32_t row = 0; row < row_count; ++row) {
      std::uint32_t count = 0;
      if (!cursor.U32(&count) || count > binding_count) {
        if (count > binding_count) {
          *corrupt = true;
          *error = "a row declares more parallel bindings than the run";
        }
        rows->clear();
        return true;
      }
      RecordSample &sample = decoded[row];
      sample.parallel.count = count;
      for (std::uint32_t binding = 0; binding < binding_count; ++binding) {
        ParallelBindingSample &group = sample.parallel.bindings[binding];
        const auto read_axis = [&cursor](ParallelAxisSample *axis) {
          std::uint8_t position_valid = 0;
          std::uint8_t velocity_valid = 0;
          std::uint8_t torque_valid = 0;
          std::uint32_t source = 0;
          if (!cursor.U8(&position_valid) || !cursor.Double(&axis->position) ||
              !cursor.U8(&velocity_valid) || !cursor.Double(&axis->velocity) ||
              !cursor.U8(&torque_valid) ||
              !cursor.Double(&axis->feedback_torque) || !cursor.U32(&source)) {
            return false;
          }
          axis->position_valid = position_valid != 0;
          axis->velocity_valid = velocity_valid != 0;
          axis->feedback_torque_valid = torque_valid != 0;
          axis->source = static_cast<ParallelFeedbackSource>(source);
          return true;
        };
        bool ok = true;
        for (ParallelAxisSample &axis : group.actuators) {
          ok = ok && read_axis(&axis);
        }
        for (ParallelAxisSample &axis : group.logical_joints) {
          ok = ok && read_axis(&axis);
        }
        std::uint8_t pair_valid = 0;
        std::uint8_t stamps_valid = 0;
        if (ok) {
          ok = cursor.U8(&pair_valid) && cursor.U8(&stamps_valid) &&
               cursor.U64(&group.motor_rx_stamp_us[0]) &&
               cursor.U64(&group.motor_rx_stamp_us[1]) &&
               cursor.U64(&group.motor_skew_us);
        }
        for (ParallelRotorSample &rotor : group.rotor) {
          std::uint8_t available = 0;
          if (!ok || !cursor.U8(&available) ||
              !cursor.Double(&rotor.position_rad) ||
              !cursor.Double(&rotor.velocity_rad_s) ||
              !cursor.Double(&rotor.current_a) ||
              !cursor.U64(&rotor.rx_stamp_us)) {
            ok = false;
            continue;
          }
          rotor.available = available != 0;
        }
        if (!ok) {
          rows->clear();
          return true;
        }
        group.pair_valid = pair_valid != 0;
        group.motor_stamps_valid = stamps_valid != 0;
      }
    }
  }
  // `whole` is the length's verdict, not the CRC's: a short file whose rows
  // happen to decode is still reported as not the whole chunk, so a caller sees
  // that what follows is missing rather than believing it read the run.
  *complete = whole;
  *rows = std::move(decoded);
  return true;
}

}  // namespace

bool ReadSimulationEvidence(
    const std::filesystem::path &path, const RecordClockIdentity &expected,
    const std::function<void(const std::string &)> &visitor,
    std::string *summary_json, std::string *error) {
  Json summary = {
      {"evidence_complete", false}, {"measured_feedback_complete", false},
      {"footer_present", false},    {"rows", 0},
      {"sequence_gaps", 0},         {"dropped", 0},
      {"write_failures", 0}};
  auto fail = [&](const std::string &why) {
    *error = why;
    summary["evidence_complete"] = false;
    summary["measured_feedback_complete"] = false;
    summary["error"] = why;
    *summary_json = summary.dump();
    return false;
  };
  std::ifstream f(path, std::ios::binary);
  if (!f) return fail("simulation evidence unavailable");
  std::uint64_t last = 0, count = 0, holes = 0, measured_count = 0;
  std::uint64_t required_completed_step = 0;
  bool header = false, footer = false, measured_complete = true;
  try {
    while (true) {
      std::string line;
      char ch;
      bool newline = false;
      while (f.get(ch)) {
        if (ch == '\n') {
          newline = true;
          break;
        }
        if (line.size() >= 65536)
          return fail("oversized simulation evidence line");
        line += ch;
      }
      if (!newline) {
        if (footer && !line.empty())
          return fail("data after simulation footer");
        if (f.bad()) return fail("cannot read simulation evidence");
        break;  // Clean EOF, or incomplete pre-footer tail (no complete
                // footer).
      }
      if (footer) return fail("data after simulation footer");
      const auto row = Json::parse(line);
      if (!row.is_object()) return fail("simulation evidence object required");
      if (!header) {
        if (row.value("schema", std::string()) != "irmv.simulation_evidence" ||
            (row.value("version", 0) != 1 && row.value("version", 0) != 2) ||
            row.value("record_type", std::string()) != "header")
          return fail("unknown simulation evidence schema/version");
        RecordClockIdentity clock;
        if (!DecodeRecordClock(row.at("clock").dump(), &clock) ||
            clock.clock_domain != "simulation" ||
            !SameRecordClock(expected, clock))
          return fail("simulation evidence clock mismatch");
        summary["evidence_version"] = row["version"];
        summary["clock"] = row["clock"];
        summary["provenance"] = row.value("provenance", Json::object());
        summary["feedback_units"] = row.value("feedback_units", Json::object());
        header = true;
        continue;
      }
      if (row.value("record_type", std::string()) == "footer") {
        for (const char *key :
             {"offered", "written", "dropped", "write_failures"})
          if (!row.at(key).is_number_unsigned())
            return fail("invalid simulation footer");
        summary["dropped"] = row["dropped"];
        summary["write_failures"] = row["write_failures"];
        summary["offered"] = row["offered"];
        summary["written"] = row["written"];
        summary["evidence_complete"] =
            row["written"] == count && row["offered"] == count &&
            row["dropped"] == 0 && row["write_failures"] == 0 && holes == 0;
        footer = true;
        continue;
      }
      for (const char *key :
           {"sequence", "logical_us", "control_step", "phase"})
        if (!row.at(key).is_number_unsigned())
          return fail("invalid simulation event identity");
      const auto sequence = row["sequence"].get<std::uint64_t>();
      const auto step = row["control_step"].get<std::uint64_t>();
      if (row.value("record_type", std::string()) != "event" ||
          sequence <= last || row["phase"].get<std::uint64_t>() > 4 ||
          step > (UINT64_MAX - expected.logical_origin_us) /
                     expected.control_dt_us ||
          row["logical_us"] !=
              expected.logical_origin_us + step * expected.control_dt_us)
        return fail("invalid simulation event identity");
      // State sequence is independent: only completed step identities set
      // the required measurement horizon. AppliedToStep carries its originating
      // control step and the actual completed physics end separately.
      required_completed_step = std::max(required_completed_step, step);
      if (row.value("kind", std::string()) == "AppliedToStep" ||
          (row.contains("frame") && row["frame"].is_object() &&
           row["frame"].value("name", std::string()) == "AppliedToStep")) {
        const auto &end = row.at("frame").at("payload").at("physics_step_end");
        const auto ratio = expected.control_dt_us / expected.physics_dt_us;
        if (!end.is_number_unsigned() || end.get<std::uint64_t>() == 0 ||
            end.get<std::uint64_t>() % ratio != 0)
          return fail("invalid completed physics horizon");
        required_completed_step =
            std::max(required_completed_step, end.get<std::uint64_t>() / ratio);
      }
      if (row.value("kind", std::string()) == "event_feedback") {
        if (row.value("feedback_validated", false)) {
          if (step != measured_count) measured_complete = false;
          ++measured_count;
          const auto &v = row.at("feedback");
          if (!v.is_object()) return fail("missing measured feedback");
          const auto n = v.at("q").size();
          if (n == 0 || n > 64) return fail("invalid measured joints");
          for (const char *key :
               {"q", "dq", "tau", "imu_quaternion", "imu_angular_velocity",
                "imu_specific_force", "base_position", "base_velocity",
                "base_quaternion"}) {
            const auto &values = v.at(key);
            const std::string k = key;
            const std::size_t size =
                (k == "q" || k == "dq" || k == "tau")               ? n
                : (k == "imu_quaternion" || k == "base_quaternion") ? 4
                : k == "base_velocity"                              ? 6
                                                                    : 3;
            if (k == "base_quaternion" && values.is_array() && values.empty()) {
              measured_complete = false;
              continue;
            }
            if (!values.is_array() || values.size() != size)
              return fail("invalid measured feedback shape");
            for (const auto &value : values)
              if (!value.is_number() || !std::isfinite(value.get<double>()))
                return fail("invalid measured feedback value");
          }
          if (!v.at("physics_step").is_number_unsigned() ||
              step > UINT64_MAX /
                         (expected.control_dt_us / expected.physics_dt_us) ||
              v["physics_step"] !=
                  step * (expected.control_dt_us / expected.physics_dt_us))
            return fail("invalid measured step identity");
        } else
          measured_complete = false;
      }
      if (row.value("kind", std::string()) == "runner_final")
        summary["final"] = {{"coordinator_state",
                             row.value("coordinator_state", std::string())},
                            {"stop_proven", row.value("stop_proven", false)},
                            {"failure", row.value("failure", std::string())}};
      holes += sequence - last - 1;
      last = sequence;
      ++count;
      if (visitor) visitor(line);
    }
    if (!header) return fail("missing simulation evidence header");
    summary["measured_feedback_complete"] =
        measured_complete && measured_count > 0 &&
        measured_count - 1 == required_completed_step &&
        summary["evidence_complete"].get<bool>();
    summary["footer_present"] = footer;
    summary["rows"] = count;
    summary["sequence_gaps"] = holes;
    *summary_json = summary.dump();
    error->clear();
    return true;
  } catch (const Json::exception &) {
    return fail("invalid simulation evidence JSON");
  }
}

bool RecordReader::Open(const std::filesystem::path &run_directory,
                        RecordReader *reader, std::string *error) {
  if (reader == nullptr) {
    return false;
  }
  RecordReader opened;
  opened.directory_ = run_directory;
  Json metadata;
  if (!ReadJson(run_directory / std::string(kRecordMetadataFile), &metadata) ||
      !metadata.is_object()) {
    *error = "the run has no readable " + std::string(kRecordMetadataFile);
    return false;
  }
  std::uint64_t declared_version = 0;
  bool version_ok = metadata.contains("schema_version");
  if (version_ok && metadata["schema_version"].is_number_unsigned()) {
    declared_version = metadata["schema_version"].get<std::uint64_t>();
  } else if (version_ok && metadata["schema_version"].is_number_integer()) {
    const std::int64_t signed_version =
        metadata["schema_version"].get<std::int64_t>();
    version_ok = signed_version >= 0;
    declared_version = static_cast<std::uint64_t>(signed_version);
  } else {
    version_ok = false;
  }
  // The declared version is compared at its full width before it is narrowed:
  // 4294967300 is not version 4 and must not become it.
  if (!version_ok ||
      declared_version > std::numeric_limits<std::uint32_t>::max() ||
      !SupportedSchemaVersion(static_cast<std::uint32_t>(declared_version))) {
    // An unknown version is refused rather than reinterpreted: the bytes of
    // another schema mean something else. The versions this build can read are
    // named, and so is the one the run declared, so an operator sees which side
    // has to move.
    *error =
        "the run declares schema version " +
        (metadata.contains("schema_version") ? metadata["schema_version"].dump()
                                             : std::string("null")) +
        "; this build reads " + SupportedSchemaVersions();
    return false;
  }
  const std::uint32_t schema_version =
      static_cast<std::uint32_t>(declared_version);
  opened.metadata_.schema_version = schema_version;
  if (metadata.contains("clock")) {
    if (!DecodeRecordClock(metadata["clock"].dump(), &opened.metadata_.clock)) {
      *error = "invalid record clock identity";
      return false;
    }
  }
  if (metadata.contains("simulation"))
    opened.metadata_.simulation_json = metadata["simulation"].dump();
  opened.metadata_.config_id = metadata.value("config_id", std::string());
  opened.metadata_.layout_id = metadata.value("layout_id", std::string());
  opened.metadata_.backend = metadata.value("backend", std::string());
  opened.metadata_.control_hz = metadata.value("control_hz", 0.0);
  opened.metadata_.sample_hz = metadata.value("sample_hz", 0U);
  opened.metadata_.joint_count = metadata.value("joint_count", 0U);
  if (metadata.contains("joints") && metadata["joints"].is_array()) {
    for (const auto &joint : metadata["joints"]) {
      if (joint.is_string()) {
        opened.metadata_.joints.push_back(joint.get<std::string>());
      }
    }
  }
  if (opened.metadata_.joints.size() != opened.metadata_.joint_count ||
      opened.metadata_.joint_count == 0 ||
      opened.metadata_.joint_count > protocol::kMaxJoints) {
    *error = "the run declares a joint table of another size";
    return false;
  }
  if (metadata.contains("units") && metadata["units"].is_object()) {
    opened.metadata_.units_json = metadata["units"].dump();
  }
  // The IMU conventions are carried as the run's own object: the reader never
  // fills in an axis frame or a gravity convention the run did not state.
  if (metadata.contains("imu") && metadata["imu"].is_object()) {
    opened.metadata_.imu_json = metadata["imu"].dump();
  }
  // The binding declaration fixes the group order and the extension width of
  // every chunk. Version 5 requires it; version 4 must not carry it, because a
  // run with bindings is exactly the run that writes the extension.
  const bool has_bindings = metadata.contains("parallel_bindings");
  if (schema_version == kRecordSchemaVersionParallelFeedback) {
    if (!has_bindings || !metadata["parallel_bindings"].is_array() ||
        metadata["parallel_bindings"].empty() ||
        metadata["parallel_bindings"].size() > kMaxParallelBindings) {
      *error =
          "the version-5 run declares no usable parallel_bindings; a binding "
          "run must declare 1.." +
          std::to_string(kMaxParallelBindings) + " bindings";
      return false;
    }
    const auto read_names = [](const Json &entry, const char *key,
                               std::array<std::string, 2> *out) {
      if (!entry.contains(key) || !entry[key].is_array() ||
          entry[key].size() != 2) {
        return false;
      }
      for (std::size_t axis = 0; axis < 2; ++axis) {
        if (!entry[key][axis].is_string() ||
            entry[key][axis].get<std::string>().empty()) {
          return false;
        }
        (*out)[axis] = entry[key][axis].get<std::string>();
      }
      return true;
    };
    for (const Json &entry : metadata["parallel_bindings"]) {
      if (!entry.is_object()) {
        *error = "a parallel binding declaration is not an object";
        return false;
      }
      ParallelBindingMetadata binding;
      binding.name = entry.value("name", std::string());
      if (binding.name.empty() ||
          !read_names(entry, "actuators", &binding.actuator_names) ||
          !read_names(entry, "logical_joints", &binding.logical_joint_names)) {
        *error =
            "a parallel binding must name itself and both ordered axis pairs";
        return false;
      }
      binding.control_space = entry.value("control_space", std::string());
      if (binding.control_space != "direct_motor" &&
          binding.control_space != "logical_joint") {
        *error = "a parallel binding declares an unknown control_space";
        return false;
      }
      if (entry.contains("sources")) {
        if (!entry["sources"].is_object()) {
          *error = "a parallel binding sources declaration is not an object";
          return false;
        }
        const Json &sources = entry["sources"];
        if (sources.contains("actuators") &&
            !read_names(sources, "actuators", &binding.actuator_sources)) {
          *error = "a parallel binding actuator sources are not two names";
          return false;
        }
        if (sources.contains("logical_joints") &&
            !read_names(sources, "logical_joints",
                        &binding.logical_joint_sources)) {
          *error = "a parallel binding logical-joint sources are not two names";
          return false;
        }
      }
      opened.metadata_.parallel_bindings.push_back(std::move(binding));
    }
  } else if (has_bindings && metadata["parallel_bindings"].is_array() &&
             !metadata["parallel_bindings"].empty()) {
    *error =
        "the version-4 run declares parallel_bindings; only a version-5 run "
        "carries the paired observation";
    return false;
  }

  Json index;
  const bool have_index =
      ReadJson(run_directory / std::string(kRecordIndexFile), &index) &&
      index.is_object();
  if (have_index) {
    if (index.value("schema_version", 0U) != schema_version) {
      *error =
          "the run index declares schema version " +
          (index.contains("schema_version") ? index["schema_version"].dump()
                                            : std::string("null")) +
          ", the run declares " + std::to_string(schema_version);
      return false;
    }
    opened.complete_ = index.value("complete", false);
    if (index.contains("chunks") && index["chunks"].is_array()) {
      for (const auto &chunk : index["chunks"]) {
        ChunkInfo info;
        info.file = chunk.value("file", std::string());
        info.rows = chunk.value("rows", 0U);
        info.first_stamp_us = chunk.value("first_stamp_us", 0ULL);
        info.last_stamp_us = chunk.value("last_stamp_us", 0ULL);
        info.first_state_seq = chunk.value("first_state_seq", 0ULL);
        info.last_state_seq = chunk.value("last_state_seq", 0ULL);
        if (info.file.empty()) {
          *error = "the run index names a chunk without a file";
          return false;
        }
        opened.chunks_.push_back(std::move(info));
      }
    }
    if (index.contains("gaps") && index["gaps"].is_array()) {
      for (const auto &gap : index["gaps"]) {
        RecordGap entry;
        entry.first_seq = gap.value("first_seq", 0ULL);
        entry.last_seq = gap.value("last_seq", 0ULL);
        entry.first_stamp_us = gap.value("first_stamp_us", 0ULL);
        entry.last_stamp_us = gap.value("last_stamp_us", 0ULL);
        entry.dropped = gap.value("dropped", 0ULL);
        const std::string reason = gap.value("reason", std::string("none"));
        if (reason == "queue_full") {
          entry.reason = RecordGapReason::QueueFull;
        } else if (reason == "write_failed") {
          entry.reason = RecordGapReason::WriteFailed;
        } else if (reason == "stopped") {
          entry.reason = RecordGapReason::Stopped;
        } else {
          entry.reason = RecordGapReason::None;
        }
        opened.gaps_.push_back(entry);
      }
    }
  }

  // A committed chunk is a fact on disk whether or not the last index
  // replacement reached it. Merge every whole chunk the index does not name,
  // so a crash between the chunk rename and the index write leaves the run
  // readable. An unreadable index is not fatal when chunks exist; the run is
  // reported as unfinished instead.
  std::vector<ChunkInfo> recovered;
  std::error_code directory_code;
  for (std::filesystem::directory_iterator iterator(run_directory,
                                                    directory_code);
       !directory_code && iterator != std::filesystem::directory_iterator();
       iterator.increment(directory_code)) {
    if (!iterator->is_regular_file(directory_code) || directory_code) {
      continue;
    }
    const std::string name = iterator->path().filename().string();
    if (name.rfind(std::string(kRecordChunkPrefix), 0) != 0 ||
        name.size() < std::string(kRecordChunkSuffix).size() ||
        name.compare(name.size() - std::string(kRecordChunkSuffix).size(),
                     std::string(kRecordChunkSuffix).size(),
                     kRecordChunkSuffix) != 0) {
      continue;
    }
    bool known = false;
    for (const ChunkInfo &chunk : opened.chunks_) {
      known = known || chunk.file == name;
    }
    if (known) {
      continue;
    }
    ChunkInfo info;
    std::string failure;
    if (ReadChunkInfo(iterator->path(), opened.metadata_, &info, &failure)) {
      recovered.push_back(std::move(info));
    } else {
      // The file has a final chunk name and is not a temporary file, so its
      // failure is a fact about this run. Keep the name and the reason: a
      // missing index must not turn a damaged committed chunk into silence.
      if (failure.empty()) {
        failure = name + ": not a committed chunk";
      } else if (failure.rfind(name, 0) != 0) {
        failure = name + ": " + failure;
      }
      opened.damaged_chunks_.push_back(std::move(failure));
    }
  }
  opened.chunks_.insert(opened.chunks_.end(),
                        std::make_move_iterator(recovered.begin()),
                        std::make_move_iterator(recovered.end()));
  std::stable_sort(opened.chunks_.begin(), opened.chunks_.end(),
                   [](const ChunkInfo &left, const ChunkInfo &right) {
                     if (left.first_stamp_us != right.first_stamp_us) {
                       return left.first_stamp_us < right.first_stamp_us;
                     }
                     return left.first_state_seq < right.first_state_seq;
                   });
  if (!have_index && opened.chunks_.empty() && opened.damaged_chunks_.empty()) {
    *error = "the run has no readable " + std::string(kRecordIndexFile) +
             " and no committed chunk";
    return false;
  }
  // The session sidecar is optional: a v2 run writes one (possibly empty), and
  // a run without it reports no sessions rather than failing to open.
  Json sessions;
  if (ReadJson(run_directory / std::string(kRecordSessionsFile), &sessions) &&
      sessions.is_array()) {
    for (const auto &entry : sessions) {
      if (!entry.is_object()) {
        continue;
      }
      RecordSessionEvent event;
      event.schema_version = entry.value("schema_version", schema_version);
      IdFromHex(entry.value("runtime_id", std::string()), &event.runtime_id);
      IdFromHex(entry.value("session_id", std::string()), &event.session_id);
      IdFromHex(entry.value("producer_id", std::string()), &event.producer_id);
      event.epoch = entry.value("epoch", 0ULL);
      event.stamp_us = entry.value("stamp_us", 0ULL);
      event.state_seq = entry.value("state_seq", 0ULL);
      event.joint_count = entry.value("joint_count", 0U);
      if (event.joint_count > protocol::kMaxJoints) {
        event.joint_count = protocol::kMaxJoints;
      }
      const auto read_gains =
          [&entry](const char *key,
                   std::array<double, protocol::kMaxJoints> *out) {
            if (!entry.contains(key)) {
              return;
            }
            const Json &values = entry[key];
            if (!values.is_array()) {
              return;
            }
            // The gains are written in the configuration's joint order; a stray
            // extra value is ignored rather than written past the capacity.
            const std::size_t count =
                std::min(values.size(), protocol::kMaxJoints);
            for (std::size_t index = 0; index < count; ++index) {
              if (values[index].is_number()) {
                (*out)[index] = values[index].get<double>();
              }
            }
          };
      read_gains("kp", &event.kp);
      read_gains("kd", &event.kd);
      const std::string digest = entry.value("model_sha256", std::string());
      const std::size_t digest_size =
          std::min(digest.size(), kModelDigestBytes - 1);
      std::memcpy(event.model_sha256.data(), digest.data(), digest_size);
      event.model_sha256[digest_size] = '\0';
      opened.sessions_.push_back(event);
    }
  }
  *reader = std::move(opened);
  return true;
}

bool RecordReader::ReadRange(protocol::TimeUs begin_us, protocol::TimeUs end_us,
                             RecordRange *range) const {
  if (range == nullptr) {
    return false;
  }
  RecordRange result;
  RecordRange summary;
  const bool ok = VisitRange(
      begin_us, end_us,
      [&result](const RecordSample &sample) {
        result.samples.push_back(sample);
        return true;
      },
      &summary);
  if (!ok) {
    return false;
  }
  result.ok = summary.ok;
  result.error = std::move(summary.error);
  result.gaps = std::move(summary.gaps);
  result.truncated = summary.truncated;
  result.corrupt = summary.corrupt;
  *range = std::move(result);
  return true;
}

bool RecordReader::VisitRange(protocol::TimeUs begin_us,
                              protocol::TimeUs end_us,
                              const SampleVisitor &visitor,
                              RecordRange *summary) const {
  return VisitRangeProjected(begin_us, end_us, ChunkProjection{{}, 0x1FFU},
                             visitor, summary);
}

bool RecordReader::VisitRangeProjected(protocol::TimeUs begin_us,
                                       protocol::TimeUs end_us,
                                       const ChunkProjection &projection,
                                       const SampleVisitor &visitor,
                                       RecordRange *summary) const {
  RecordRange result;
  if (end_us <= begin_us) {
    // An empty range reads nothing and is not an error: a caller asking for a
    // window that holds no time is asking a question with an empty answer.
    result.ok = true;
    if (summary != nullptr) {
      *summary = std::move(result);
    }
    return true;
  }
  for (const std::string &damaged : damaged_chunks_) {
    // A damaged committed chunk has no trustworthy time span, so it cannot be
    // filtered by the requested range. The run is corrupt wherever it is read,
    // and the error names the file the recovery scan could not validate.
    result.corrupt = true;
    if (result.error.empty()) {
      result.error = damaged;
    } else {
      result.error += "; ";
      result.error += damaged;
    }
  }
  bool keep_going = true;
  for (const ChunkInfo &chunk : chunks_) {
    if (!keep_going) {
      break;
    }
    if (chunk.last_stamp_us < begin_us || chunk.first_stamp_us >= end_us) {
      continue;
    }
    std::vector<std::uint8_t> bytes;
    if (!ReadFile(directory_ / chunk.file, &bytes)) {
      result.truncated = true;
      continue;
    }
    std::vector<RecordSample> rows;
    bool complete = false;
    bool corrupt = false;
    std::string decode_error;
    if (!DecodeChunk(bytes, metadata_, &projection, &rows, &complete, &corrupt,
                     &decode_error)) {
      if (corrupt) {
        // A chunk whose checksum did not match is corrupt, not a truncation:
        // it contributes no rows and is named, but `truncated` is left alone so
        // a caller can tell a short run from a damaged one. The intact chunks
        // around it are still read.
        result.corrupt = true;
      } else {
        result.truncated = true;
      }
      // A chunk of another schema version is named with the version it
      // declares; a chunk that is simply short or corrupt has no message of its
      // own beyond the one the decoder wrote.
      if (result.error.empty() && !decode_error.empty()) {
        result.error = chunk.file + ": " + decode_error;
      }
      continue;
    }
    if (!complete) {
      result.truncated = true;
    }
    for (const RecordSample &sample : rows) {
      if (sample.stamp_us >= begin_us && sample.stamp_us < end_us) {
        if (visitor && !visitor(sample)) {
          keep_going = false;
          break;
        }
      }
    }
  }
  for (const RecordGap &gap : gaps_) {
    // A gap is reported when it touches the range at all: the caller asked
    // about a stretch of time, and a stretch that is missing inside it is part
    // of the answer.
    if ((gap.last_stamp_us != 0 && gap.last_stamp_us < begin_us) ||
        (gap.first_stamp_us != 0 && gap.first_stamp_us >= end_us)) {
      continue;
    }
    result.gaps.push_back(gap);
  }
  result.ok = true;
  if (summary != nullptr) {
    *summary = std::move(result);
  }
  return true;
}

}  // namespace irmv::telemetry
