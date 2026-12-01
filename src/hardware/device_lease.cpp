#include "irmv/hardware/device_lease.hpp"

#include <fcntl.h>
#include <sys/file.h>
#include <sys/stat.h>
#include <unistd.h>

#include <algorithm>
#include <cerrno>
#include <cstdlib>
#include <cstring>
#include <deque>
#include <stdexcept>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

namespace irmv::hardware {
namespace {

// Linux O_PATH opens an ancestor for use as a dirfd without requiring read
// permission on it, so a directory that grants only search (execute) can still
// be traversed. The POSIX fallback asks for read as well; nothing else differs.
#ifdef O_PATH
constexpr int kDirectoryOpenFlags =
    O_PATH | O_DIRECTORY | O_NOFOLLOW | O_CLOEXEC;
#else
constexpr int kDirectoryOpenFlags =
    O_RDONLY | O_DIRECTORY | O_NOFOLLOW | O_CLOEXEC;
#endif

class UniqueFd {
 public:
  UniqueFd() = default;
  explicit UniqueFd(int descriptor) : descriptor_(descriptor) {}
  ~UniqueFd() { Reset(); }

  UniqueFd(const UniqueFd &) = delete;
  UniqueFd &operator=(const UniqueFd &) = delete;

  UniqueFd(UniqueFd &&other) noexcept : descriptor_(other.Release()) {}
  UniqueFd &operator=(UniqueFd &&other) noexcept {
    if (this != &other) {
      Reset(other.Release());
    }
    return *this;
  }

  int get() const noexcept { return descriptor_; }
  explicit operator bool() const noexcept { return descriptor_ >= 0; }
  int Release() noexcept {
    const int descriptor = descriptor_;
    descriptor_ = -1;
    return descriptor;
  }
  void Reset(int descriptor = -1) noexcept {
    if (descriptor_ >= 0) {
      ::close(descriptor_);
    }
    descriptor_ = descriptor;
  }

 private:
  int descriptor_ = -1;
};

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

std::string CanonicalPath(const std::vector<std::string> &components) {
  std::string path;
  for (const std::string &component : components) {
    path.push_back('/');
    path.append(component);
  }
  return path.empty() ? "/" : path;
}

// A lock directory another user can modify is a lock directory another user can
// pre-create or replace. The lock directory itself must belong to this user and
// be owner-only. Every ancestor must be owned by this user or root; a writable
// ancestor is accepted only when it is sticky, because the sticky bit prevents
// another user from replacing this process's entry. The conventional /run/lock
// is root-owned and sticky on an ordinary Linux installation; an installation
// without such a directory must configure a private one with IRMV_LOCK_DIR.
void RequireSafeAncestor(const struct stat &info,
                         const std::vector<std::string> &components,
                         const std::filesystem::path &requested) {
  const uid_t user = ::geteuid();
  if (info.st_uid != user && info.st_uid != 0) {
    throw std::runtime_error("the device lock directory " + requested.string() +
                             " has an ancestor " + CanonicalPath(components) +
                             " owned by another user");
  }
  const bool writable = (info.st_mode & (S_IWGRP | S_IWOTH)) != 0;
  const bool sticky = (info.st_mode & S_ISVTX) != 0;
  if (writable && !sticky) {
    throw std::runtime_error("the device lock directory " + requested.string() +
                             " has an unsafe ancestor " +
                             CanonicalPath(components) +
                             " that is group- or world-writable");
  }
}

void RequireSafeDirectory(int descriptor,
                          const std::filesystem::path &requested) {
  struct stat info {};
  if (::fstat(descriptor, &info) != 0) {
    throw std::runtime_error("cannot inspect the device lock directory " +
                             requested.string() + ": " + std::strerror(errno));
  }
  if (!S_ISDIR(info.st_mode)) {
    throw std::runtime_error("the device lock directory " + requested.string() +
                             " is not a directory");
  }
  if (info.st_uid != ::geteuid()) {
    throw std::runtime_error("the device lock directory " + requested.string() +
                             " is not owned by this user");
  }
  if ((info.st_mode & (S_IWGRP | S_IWOTH)) != 0) {
    throw std::runtime_error("the device lock directory " + requested.string() +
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

std::deque<std::string> SplitComponents(std::string_view path) {
  std::deque<std::string> components;
  std::size_t begin = 0;
  while (begin <= path.size()) {
    const std::size_t separator = path.find('/', begin);
    const std::size_t end =
        separator == std::string_view::npos ? path.size() : separator;
    if (end > begin) {
      components.emplace_back(path.substr(begin, end - begin));
    }
    if (separator == std::string_view::npos) {
      break;
    }
    begin = separator + 1;
  }
  return components;
}

// Opens the canonical, symlink-free lock directory component by component,
// creating missing components with mkdirat(0700). Every component is opened
// with O_DIRECTORY | O_NOFOLLOW, so a symlink anywhere in the path fails closed
// instead of redirecting the lock. The descriptor is kept only for the duration
// of acquisition and every lock-file openat is relative to it.
UniqueFd OpenLockDirectory(const std::filesystem::path &directory) {
  if (!directory.is_absolute()) {
    throw std::runtime_error("the device lock directory " + directory.string() +
                             " must be an absolute path");
  }
  std::deque<std::string> pending = SplitComponents(directory.string());
  if (pending.empty()) {
    throw std::runtime_error(
        "the device lock directory cannot be the filesystem root");
  }

  UniqueFd current(::open("/", kDirectoryOpenFlags));
  if (!current) {
    throw std::runtime_error(std::string("cannot open the filesystem root: ") +
                             std::strerror(errno));
  }
  struct stat root_info {};
  if (::fstat(current.get(), &root_info) != 0) {
    throw std::runtime_error(
        std::string("cannot inspect the filesystem root: ") +
        std::strerror(errno));
  }
  RequireSafeAncestor(root_info, {}, directory);

  std::vector<std::string> resolved;
  while (!pending.empty()) {
    std::string name = std::move(pending.front());
    pending.pop_front();
    if (name == "." || name == "..") {
      throw std::runtime_error("the device lock directory " +
                               directory.string() +
                               " must not contain '.' or '..' components");
    }

    int descriptor = ::openat(current.get(), name.c_str(), kDirectoryOpenFlags);
    if (descriptor < 0 && errno == ENOENT) {
      if (::mkdirat(current.get(), name.c_str(), 0700) != 0 &&
          errno != EEXIST) {
        throw std::runtime_error("cannot create the device lock directory " +
                                 directory.string() + ": " +
                                 std::strerror(errno));
      }
      // Exactly one reopen after the mkdirat, whether this process won the
      // mkdirat or another first acquirer did. A component that disappears
      // again fails below instead of being retried indefinitely.
      descriptor = ::openat(current.get(), name.c_str(), kDirectoryOpenFlags);
      if (descriptor < 0 && errno == ENOENT) {
        throw std::runtime_error("the device lock directory " +
                                 directory.string() +
                                 " disappeared while it was being created");
      }
    }
    if (descriptor < 0) {
      const int error = errno;
      struct stat link_info {};
      const bool symbolic =
          (error == ELOOP || (error == ENOTDIR &&
                              ::fstatat(current.get(), name.c_str(), &link_info,
                                        AT_SYMLINK_NOFOLLOW) == 0 &&
                              S_ISLNK(link_info.st_mode)));
      if (symbolic) {
        throw std::runtime_error(
            "the device lock directory " + directory.string() +
            " contains a symbolic link at " +
            (resolved.empty() ? std::string("/") + name
                              : CanonicalPath(resolved) + "/" + name) +
            "; a canonical path is required");
      }
      if (error == ENOTDIR) {
        throw std::runtime_error("the device lock directory " +
                                 directory.string() + " is not a directory");
      }
      throw std::runtime_error("cannot open the device lock directory " +
                               directory.string() + ": " +
                               std::strerror(error));
    }

    current = UniqueFd(descriptor);
    resolved.push_back(std::move(name));
    if (pending.empty()) {
      RequireSafeDirectory(current.get(), directory);
    } else {
      struct stat info {};
      if (::fstat(current.get(), &info) != 0) {
        throw std::runtime_error("cannot inspect the device lock directory " +
                                 directory.string() + ": " +
                                 std::strerror(errno));
      }
      if (!S_ISDIR(info.st_mode)) {
        throw std::runtime_error("the device lock directory " +
                                 directory.string() + " is not a directory");
      }
      RequireSafeAncestor(info, resolved, directory);
    }
  }
  return current;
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
  UniqueFd directory_fd = OpenLockDirectory(directory);

  DeviceLease lease;
  for (const std::string &identity : Identities(config)) {
    const std::string filename = identity + ".lock";
    const std::filesystem::path path = directory / filename;
    // O_NOFOLLOW refuses a symlink planted in the lock directory; O_CLOEXEC
    // keeps the descriptor out of every child the runtime starts. The openat
    // is relative to the validated directory descriptor, so a path replacement
    // after validation cannot redirect it.
    const int descriptor =
        ::openat(directory_fd.get(), filename.c_str(),
                 O_RDWR | O_CREAT | O_CLOEXEC | O_NOFOLLOW, 0600);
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
