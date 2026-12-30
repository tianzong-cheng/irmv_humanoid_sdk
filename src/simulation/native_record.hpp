#pragma once

#include <cstdint>
#include <filesystem>
#include <memory>
#include <nlohmann/json_fwd.hpp>
#include <optional>
#include <string_view>

#include "irmv/simulation/protocol.hpp"

namespace irmv::simulation {

struct NativeFacts {
  std::uint64_t control_step{};
  std::uint32_t phase{};
  std::uint64_t logical_us{1};
  std::uint64_t host_observed_us{};
  std::uint32_t peer{};
  bool released{};
  std::uint64_t host_operation_start_us{};
  std::uint64_t host_operation_duration_us{};
  std::uint64_t host_release_duration_us{};
  bool feedback_validated{};
  bool physics_in_flight{};
  bool stop_proven{};
  std::optional<Frame> frame;
  std::optional<Feedback> feedback;
  std::optional<A4> base_quaternion;
};

// Views need only remain valid through Offer. A frame supplies its own
// identity.
struct NativeRow : NativeFacts {
  std::string_view kind;
  std::string_view coordinator_state;
  std::string_view release_state;
  std::string_view reason;
  std::string_view failure;
};

nlohmann::json FramePayloadJson(const Frame& frame);

class NativeRecord {
 public:
  NativeRecord(const std::filesystem::path& path,
               const nlohmann::json& bootstrap);
  ~NativeRecord();

  // Single producer. Close drains accepted rows and reports any evidence loss.
  bool Offer(const NativeRow& row) noexcept;
  bool Close();

 private:
  struct Impl;
  std::unique_ptr<Impl> impl_;
};

}  // namespace irmv::simulation
