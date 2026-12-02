#include "irmv/configuration/sha256.hpp"

#include <array>
#include <cstdint>
#include <cstring>

namespace irmv::configuration {
namespace {

constexpr std::array<std::uint32_t, 64> kRoundConstants{
    0x428a2f98U, 0x71374491U, 0xb5c0fbcfU, 0xe9b5dba5U, 0x3956c25bU,
    0x59f111f1U, 0x923f82a4U, 0xab1c5ed5U, 0xd807aa98U, 0x12835b01U,
    0x243185beU, 0x550c7dc3U, 0x72be5d74U, 0x80deb1feU, 0x9bdc06a7U,
    0xc19bf174U, 0xe49b69c1U, 0xefbe4786U, 0x0fc19dc6U, 0x240ca1ccU,
    0x2de92c6fU, 0x4a7484aaU, 0x5cb0a9dcU, 0x76f988daU, 0x983e5152U,
    0xa831c66dU, 0xb00327c8U, 0xbf597fc7U, 0xc6e00bf3U, 0xd5a79147U,
    0x06ca6351U, 0x14292967U, 0x27b70a85U, 0x2e1b2138U, 0x4d2c6dfcU,
    0x53380d13U, 0x650a7354U, 0x766a0abbU, 0x81c2c92eU, 0x92722c85U,
    0xa2bfe8a1U, 0xa81a664bU, 0xc24b8b70U, 0xc76c51a3U, 0xd192e819U,
    0xd6990624U, 0xf40e3585U, 0x106aa070U, 0x19a4c116U, 0x1e376c08U,
    0x2748774cU, 0x34b0bcb5U, 0x391c0cb3U, 0x4ed8aa4aU, 0x5b9cca4fU,
    0x682e6ff3U, 0x748f82eeU, 0x78a5636fU, 0x84c87814U, 0x8cc70208U,
    0x90befffaU, 0xa4506cebU, 0xbef9a3f7U, 0xc67178f2U};

std::uint32_t RotateRight(std::uint32_t value, std::uint32_t count) {
  return (value >> count) | (value << (32U - count));
}

}  // namespace

Sha256Hasher::Sha256Hasher()
    : state_{0x6a09e667U, 0xbb67ae85U, 0x3c6ef372U, 0xa54ff53aU,
             0x510e527fU, 0x9b05688cU, 0x1f83d9abU, 0x5be0cd19U} {}

void Sha256Hasher::Transform(const std::uint8_t *block) {
  std::array<std::uint32_t, 64> words{};
  for (std::size_t index = 0; index < 16U; ++index) {
    const std::size_t offset = index * 4U;
    words[index] = (static_cast<std::uint32_t>(block[offset]) << 24U) |
                   (static_cast<std::uint32_t>(block[offset + 1U]) << 16U) |
                   (static_cast<std::uint32_t>(block[offset + 2U]) << 8U) |
                   static_cast<std::uint32_t>(block[offset + 3U]);
  }
  for (std::size_t index = 16; index < words.size(); ++index) {
    const std::uint32_t s0 = RotateRight(words[index - 15U], 7U) ^
                             RotateRight(words[index - 15U], 18U) ^
                             (words[index - 15U] >> 3U);
    const std::uint32_t s1 = RotateRight(words[index - 2U], 17U) ^
                             RotateRight(words[index - 2U], 19U) ^
                             (words[index - 2U] >> 10U);
    words[index] = words[index - 16U] + s0 + words[index - 7U] + s1;
  }

  std::uint32_t a = state_[0];
  std::uint32_t b = state_[1];
  std::uint32_t c = state_[2];
  std::uint32_t d = state_[3];
  std::uint32_t e = state_[4];
  std::uint32_t f = state_[5];
  std::uint32_t g = state_[6];
  std::uint32_t h = state_[7];
  for (std::size_t index = 0; index < words.size(); ++index) {
    const std::uint32_t sum1 =
        RotateRight(e, 6U) ^ RotateRight(e, 11U) ^ RotateRight(e, 25U);
    const std::uint32_t choice = (e & f) ^ (~e & g);
    const std::uint32_t temporary1 =
        h + sum1 + choice + kRoundConstants[index] + words[index];
    const std::uint32_t sum0 =
        RotateRight(a, 2U) ^ RotateRight(a, 13U) ^ RotateRight(a, 22U);
    const std::uint32_t majority = (a & b) ^ (a & c) ^ (b & c);
    const std::uint32_t temporary2 = sum0 + majority;
    h = g;
    g = f;
    f = e;
    e = d + temporary1;
    d = c;
    c = b;
    b = a;
    a = temporary1 + temporary2;
  }
  state_[0] += a;
  state_[1] += b;
  state_[2] += c;
  state_[3] += d;
  state_[4] += e;
  state_[5] += f;
  state_[6] += g;
  state_[7] += h;
}

void Sha256Hasher::AppendByte(std::uint8_t byte) {
  buffer_[buffered_++] = byte;
  if (buffered_ == buffer_.size()) {
    Transform(buffer_.data());
    buffered_ = 0;
  }
}

void Sha256Hasher::Update(std::string_view input) {
  // A finalized hash cannot absorb more bytes without changing the message it
  // already committed to. The caller is expected to make a new hasher; this
  // implementation simply ignores the late update rather than silently
  // producing a digest of a different message.
  if (finalized_) {
    return;
  }
  length_ += static_cast<std::uint64_t>(input.size());
  const std::uint8_t *bytes =
      reinterpret_cast<const std::uint8_t *>(input.data());
  std::size_t index = 0;
  if (buffered_ != 0) {
    // Complete the one pending block, then fall through to the bulk path
    // instead of continuing byte by byte for the rest of the input.
    const std::size_t pending = buffer_.size() - buffered_;
    const std::size_t remaining = input.size();
    const std::size_t take = pending < remaining ? pending : remaining;
    if (take != 0) {
      std::memcpy(buffer_.data() + buffered_, bytes, take);
      buffered_ += take;
      index += take;
    }
    if (buffered_ == buffer_.size()) {
      Transform(buffer_.data());
      buffered_ = 0;
    }
  }
  while (input.size() - index >= buffer_.size()) {
    Transform(bytes + index);
    index += buffer_.size();
  }
  if (index < input.size()) {
    const std::size_t remaining = input.size() - index;
    std::memcpy(buffer_.data(), bytes + index, remaining);
    buffered_ = remaining;
  }
}

std::string Sha256Hasher::Final() {
  if (finalized_) {
    return {};
  }
  const std::uint64_t bit_length = length_ * 8U;
  AppendByte(0x80U);
  while (buffered_ != 56U) {
    AppendByte(0x00U);
  }
  for (int shift = 56; shift >= 0; shift -= 8) {
    AppendByte(static_cast<std::uint8_t>(bit_length >> shift));
  }
  finalized_ = true;

  constexpr std::string_view kHexDigits = "0123456789abcdef";
  std::string output;
  output.reserve(state_.size() * 8U);
  for (const std::uint32_t value : state_) {
    for (int shift = 28; shift >= 0; shift -= 4) {
      output.push_back(kHexDigits[(value >> shift) & 0x0fU]);
    }
  }
  return output;
}

std::string Sha256(std::string_view input) {
  Sha256Hasher hasher;
  hasher.Update(input);
  return hasher.Final();
}

}  // namespace irmv::configuration
