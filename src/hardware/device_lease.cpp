#include "irmv/hardware/device_lease.hpp"

#include <fcntl.h>
#include <sys/file.h>
#include <sys/stat.h>
#include <unistd.h>

#include <algorithm>
#include <cerrno>
#include <cstdlib>
#include <cstring>
#include <stdexcept>
#include <string>
#include <string_view>
#include <utility>

namespace irmv::hardware {
namespace {

std::string Sanitize(std::string_view value) {
  std::string result;
  result.reserve(value.size());
  for (const char character : value) {
    const bool safe = (character >= 'a' && character <= 'z') ||
                      (character >= 'A' && character <= 'Z') ||
                      (character >= '0' && character <= '9') ||
                      character == '-' || character == '_' || character == '.';
    result.push_back(safe ? character : '_');
  }
  return result;
}

// A lock directory another user can write is a lock directory another user can
// pre-create, replace or hard-link around. The lease is advisory against
// cooperating SDK processes, so the directory and every lock file it accepts
// must be owned by this process and not writable by any other user.
void RequireSafeDirectory(const std::filesystem::path &directory) {
  struct stat info {};
  if (::lstat(directory.c_str(), &info) != 0) {
    throw std::runtime_error("cannot inspect the device lock directory " +
                             directory.string() + ": " + std::strerror(errno));
  }
  if (!S_ISDIR(info.st_mode)) {
    throw std::runtime_error("the device lock directory " + directory.string() +
                             " is not a directory");
  }
  const uid_t user = ::geteuid();
  if (info.st_uid != user) {
    throw std::runtime_error("the device lock directory " + directory.string() +
                             " is not owned by this user");
  }
  if ((info.st_mode & (S_IWGRP | S_IWOTH)) != 0) {
    throw std::runtime_error("the device lock directory " + directory.string() +
                             " is group- or world-writable");
  }
}

void RequireSafeLockFile(int descriptor, const std::filesystem::path &path,
                         const std::string &identity) {
  struct stat info {};
  if (::fstat(descriptor, &info) != 0) {
    throw std::runtime_error("cannot inspect the lock for device " + identity +
                             " at " + path.string() + ": " +
                             std::strerror(errno));
  }
  if (!S_ISREG(info.st_mode)) {
    throw std::runtime_error("the lock for device " + identity + " at " +
                             path.string() + " is not a regular file");
  }
  if (info.st_nlink != 1) {
    throw std::runtime_error("the lock for device " + identity + " at " +
                             path.string() + " has multiple hard links");
  }
  if (info.st_uid != ::geteuid()) {
    throw std::runtime_error("the lock for device " + identity + " at " +
                             path.string() + " is not owned by this user");
  }
  if ((info.st_mode & (S_IWGRP | S_IWOTH)) != 0) {
    throw std::runtime_error("the lock for device " + identity + " at " +
                             path.string() + " is group- or world-writable");
  }
}

std::vector<std::string> Identities(
    const configuration::HardwareConfig &config) {
  std::vector<std::string> identities;
  for (const configuration::BusConfig &bus : config.buses) {
    identities.push_back("can-" + std::to_string(bus.device_type) + "-" +
                         std::to_string(bus.device_index));
  }
  if (config.imu) {
    identities.push_back("imu-" + Sanitize(config.imu->hardware_id));
  }
  std::sort(identities.begin(), identities.end());
  identities.erase(std::unique(identities.begin(), identities.end()),
                   identities.end());
  return identities;
}

}  // namespace

std::filesystem::path DeviceLease::DefaultDirectory() {
  const char *configured = std::getenv("IRMV_LOCK_DIR");
  if (configured != nullptr && configured[0] != '\0') {
    return std::filesystem::path(configured);
  }
  return std::filesystem::path("/run/lock/irmv");
}

DeviceLease DeviceLease::Acquire(const configuration::HardwareConfig &config) {
  return Acquire(config, DefaultDirectory());
}

DeviceLease DeviceLease::Acquire(const configuration::HardwareConfig &config,
                                 const std::filesystem::path &directory) {
  const bool existed = std::filesystem::exists(directory);
  std::error_code error;
  std::filesystem::create_directories(directory, error);
  if (error) {
    throw std::runtime_error("cannot create the device lock directory " +
                             directory.string() + ": " + error.message());
  }
  if (!existed && ::chmod(directory.c_str(), 0700) != 0) {
    throw std::runtime_error("cannot protect the device lock directory " +
                             directory.string() + ": " + std::strerror(errno));
  }
  RequireSafeDirectory(directory);

  DeviceLease lease;
  for (const std::string &identity : Identities(config)) {
    const std::filesystem::path path = directory / (identity + ".lock");
    // O_NOFOLLOW refuses a symlink planted in the lock directory; O_CLOEXEC
    // keeps the descriptor out of every child the runtime starts.
    const int descriptor =
        ::open(path.c_str(), O_RDWR | O_CREAT | O_CLOEXEC | O_NOFOLLOW, 0600);
    if (descriptor < 0) {
      throw std::runtime_error("cannot open the lock for device " + identity +
                               " at " + path.string() + ": " +
                               std::strerror(errno));
    }
    try {
      RequireSafeLockFile(descriptor, path, identity);
    } catch (...) {
      ::close(descriptor);
      throw;
    }
    if (::flock(descriptor, LOCK_EX | LOCK_NB) != 0) {
      const int lock_error = errno;
      ::close(descriptor);
      throw std::runtime_error("device " + identity +
                               " is already owned by another process (" +
                               std::strerror(lock_error) + ")");
    }
    lease.descriptors_.push_back(descriptor);
    lease.identities_.push_back(identity);
  }
  return lease;
}

DeviceLease::~DeviceLease() { Release(); }

DeviceLease::DeviceLease(DeviceLease &&other) noexcept
    : descriptors_(std::move(other.descriptors_)),
      identities_(std::move(other.identities_)) {
  other.descriptors_.clear();
  other.identities_.clear();
}

DeviceLease &DeviceLease::operator=(DeviceLease &&other) noexcept {
  if (this != &other) {
    Release();
    descriptors_ = std::move(other.descriptors_);
    identities_ = std::move(other.identities_);
    other.descriptors_.clear();
    other.identities_.clear();
  }
  return *this;
}

void DeviceLease::Release() noexcept {
  for (const int descriptor : descriptors_) {
    // Closing the descriptor releases the flock; LOCK_UN is explicit so the
    // intent is visible even if a future change keeps a descriptor around.
    static_cast<void>(::flock(descriptor, LOCK_UN));
    ::close(descriptor);
  }
  descriptors_.clear();
  identities_.clear();
}

}  // namespace irmv::hardware
