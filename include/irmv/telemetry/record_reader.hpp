#pragma once

#include <array>
#include <cstddef>
#include <cstdint>
#include <filesystem>
#include <functional>
#include <string>
#include <vector>

#include "irmv/protocol/types.hpp"
#include "irmv/telemetry/record.hpp"
#include "irmv/telemetry/record_context.hpp"

// The read side of a recorded run: the metadata, the chunks and the gaps a run
// left behind, read by time rather than by replaying the run.
//
// The reader is a pure consumer of files: it opens nothing but the run
// directory, takes no DDS endpoint, publishes nothing and cannot command a
// machine. A range read returns the samples whose controller stamp lies inside
// it, in the order the run recorded them, together with every gap that overlaps
// the range - so a caller can tell "the machine did nothing here" from "nothing
// was recorded here".
//
// Every structural fact is checked against the schema version and the run's own
// metadata before a row is handed out: an unknown version, a chunk that is
// short, over-long or of another joint count, and a chunk that was never
// renamed into place (a `.part` file) are refused or reported as a truncation
// instead of being reinterpreted. Every chunk's header checksum and payload
// checksum are verified as it is read, so a chunk that was corrupted in place
// is reported as corrupt - named, with none of its rows returned - and never
// silently decoded into data the run never recorded.
namespace irmv::telemetry {

// Streaming sidecar read: at most 64 KiB per line, no retained event history.
// Validates the declared clock against the owning run; missing footer/loss is
// explicitly incomplete. Visitor receives only structurally valid event JSON.
bool ReadSimulationEvidence(
    const std::filesystem::path &, const RecordClockIdentity &,
    const std::function<void(const std::string &)> &visitor,
    std::string *summary_json, std::string *error);

// One binding as a version-5 run declares it in `meta.json`: the declaration
// order is the group order and each name array keeps the binding's own axis
// order. The expected per-axis feedback sources let a consumer label an axis
// without inventing one the run did not state.
struct ParallelBindingMetadata {
  std::string name;
  std::array<std::string, 2> actuator_names;
  std::array<std::string, 2> logical_joint_names;
  std::string control_space;
  std::array<std::string, 2> actuator_sources;
  std::array<std::string, 2> logical_joint_sources;
};

// What one run declares about itself.
struct RunMetadata {
  RecordClockIdentity clock;
  std::string simulation_json;
  std::uint32_t schema_version{0};
  std::string config_id;
  std::string layout_id;
  std::string backend;
  double control_hz{0.0};
  std::uint32_t sample_hz{0};
  std::uint32_t joint_count{0};
  std::vector<std::string> joints;
  std::string units_json;
  // The run's own IMU convention object, copied verbatim from meta.json. It is
  // opaque to the reader - the axis frame and gravity conventions may be
  // "unknown" - so a consumer sees exactly what the run declared.
  std::string imu_json;
  // Empty for a version-4 run. A version-5 run declares at least one binding,
  // and the declaration order is the order of every stored sample's extension.
  std::vector<ParallelBindingMetadata> parallel_bindings;
};

// Which joint columns a range read needs. A read of six joints of a 64-joint
// run skips the other columns instead of decoding them into every row. An empty
// joint list with a non-zero field mask means every joint; a zero mask means no
// joint column is needed at all.
struct ChunkProjection {
  std::vector<std::uint32_t> joints;
  std::uint32_t fields_mask{0};
};

// One chunk as the index describes it.
struct ChunkInfo {
  std::string file;
  std::uint32_t rows{0};
  protocol::TimeUs first_stamp_us{0};
  protocol::TimeUs last_stamp_us{0};
  protocol::Sequence first_state_seq{0};
  protocol::Sequence last_state_seq{0};
};

// One read of a time range.
struct RecordRange {
  bool ok{false};
  std::string error;
  // The samples inside the range, ordered by the controller's stamp.
  std::vector<RecordSample> samples;
  // The gaps overlapping the range. A gap whose bounds fall outside it is
  // reported whole: a caller that reads a sub-range is told about the stretch
  // it asked about, and the gap's own bounds say what was missing.
  std::vector<RecordGap> gaps;
  // True when a chunk was short or a file was missing: the samples it did yield
  // are in `samples`, and what follows is not the whole run.
  bool truncated{false};
  // True when a chunk failed its length or checksum check: `error` names the
  // file and why, and not one row of that chunk is in `samples`. It is not
  // `truncated` - a damaged chunk and a short file call for different answers -
  // and the intact chunks around it are still read.
  bool corrupt{false};
};

class RecordReader {
 public:
  // Opens one run directory: the metadata must exist, parse, and declare a
  // schema version this build implements. The index is used when present, but
  // committed chunks are also scanned and merged, so a crash between a chunk's
  // rename and the index replacement does not hide it. A run with neither a
  // readable index nor a committed chunk is refused.
  static bool Open(const std::filesystem::path &run_directory,
                   RecordReader *reader, std::string *error);

  const RunMetadata &metadata() const { return metadata_; }
  const std::vector<ChunkInfo> &chunks() const { return chunks_; }
  const std::vector<RecordGap> &gaps() const { return gaps_; }
  // False while the recorder is still open or after it was killed before its
  // worker finalized. A reader can still return every committed chunk; the flag
  // says the run has no final loss table and its last chunk may be a tail.
  bool complete() const { return complete_; }
  // The session events the run's `sessions.json` sidecar holds, in arrival
  // order. A run records one per authorization context the runtime adopted; a
  // run with no sidecar (or none adopted) reports none.
  const std::vector<RecordSessionEvent> &sessions() const { return sessions_; }
  const std::filesystem::path &directory() const { return directory_; }

  // Reads the samples whose controller stamp is in `[begin_us, end_us)`. An
  // empty or inverted range reads nothing and is not an error; a range beyond
  // the run reads everything.
  bool ReadRange(protocol::TimeUs begin_us, protocol::TimeUs end_us,
                 RecordRange *range) const;

  // The streaming form of ReadRange: one decoded chunk at a time, with the
  // visitor called for every sample inside the range. The visitor returns false
  // to stop early. `summary` receives the range's gaps, truncation and
  // corruption facts but no samples; it may be null. This keeps a range query
  // on a long run from materialising every row of every overlapping chunk.
  using SampleVisitor = std::function<bool(const RecordSample &)>;
  bool VisitRange(protocol::TimeUs begin_us, protocol::TimeUs end_us,
                  const SampleVisitor &visitor, RecordRange *summary) const;

  // VisitRange with a projection: the joint columns outside `projection` are
  // skipped, not decoded. The fixed per-row fields and the chunk checksums are
  // always read.
  bool VisitRangeProjected(protocol::TimeUs begin_us, protocol::TimeUs end_us,
                           const ChunkProjection &projection,
                           const SampleVisitor &visitor,
                           RecordRange *summary) const;

 private:
  std::filesystem::path directory_;
  RunMetadata metadata_;
  std::vector<ChunkInfo> chunks_;
  std::vector<RecordGap> gaps_;
  std::vector<RecordSessionEvent> sessions_;
  // Final chunk filenames the recovery scan found on disk but could not
  // validate. They are not silently ignored: every range reports the run as
  // corrupt and names them.
  std::vector<std::string> damaged_chunks_;
  bool complete_{false};
};

}  // namespace irmv::telemetry
