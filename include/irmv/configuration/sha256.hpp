#pragma once

#include <array>
#include <cstddef>
#include <cstdint>
#include <string>
#include <string_view>

namespace irmv::configuration {

// Incremental SHA-256 over bytes that arrive in more than one piece. A file
// artifact is hashed while it is read, so its size is never bounded by the
// memory of the process that verifies it.
class Sha256Hasher {
 public:
  Sha256Hasher();

  // Adds the next bytes. A hasher that was finalized must not be updated.
  void Update(std::string_view input);

  // Appends the padding of the message length seen so far and returns the
  // lower-case hexadecimal digest. The hasher is finalized by this call.
  std::string Final();

 private:
  void Transform(const std::uint8_t *block);
  void AppendByte(std::uint8_t byte);

  std::array<std::uint32_t, 8> state_;
  std::array<std::uint8_t, 64> buffer_{};
  std::size_t buffered_{0};
  std::uint64_t length_{0};  // bytes seen, before padding
  bool finalized_{false};
};

// The one-shot form of the same hash, kept for the callers that already hold
// the whole input.
std::string Sha256(std::string_view input);

}  // namespace irmv::configuration
