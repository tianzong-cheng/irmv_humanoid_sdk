#include "irmv/hardware/device_lease.hpp"

#include <fcntl.h>
#include <sys/stat.h>
#include <sys/wait.h>
#include <unistd.h>

#include <cstdlib>
#include <filesystem>
#include <string>
#include <string_view>
#include <vector>

#include "support/check.hpp"

namespace {

using irmv::configuration::BusConfig;
using irmv::configuration::HardwareConfig;
using irmv::hardware::DeviceLease;

class TemporaryLockDirectory {
 public:
  TemporaryLockDirectory() {
    static unsigned int next_id = 0;
    path_ = std::filesystem::temp_directory_path() /
            ("irmv-lock-test-" + std::to_string(::getpid()) + "-" +
             std::to_string(next_id++));
    std::filesystem::create_directories(path_);
    // The lease refuses a group- or world-writable directory; the test's own
    // temporary root must be as protected as the installed one.
    ::chmod(path_.c_str(), 0700);
  }
  ~TemporaryLockDirectory() {
    std::error_code ignored;
    std::filesystem::remove_all(path_, ignored);
  }
  const std::filesystem::path &path() const { return path_; }

 private:
  std::filesystem::path path_;
};

class EnvironmentVariable {
 public:
  EnvironmentVariable(const char *name, const std::string &value)
      : name_(name) {
    ::setenv(name_.c_str(), value.c_str(), 1);
  }
  ~EnvironmentVariable() { ::unsetenv(name_.c_str()); }
  EnvironmentVariable(const EnvironmentVariable &) = delete;
  EnvironmentVariable &operator=(const EnvironmentVariable &) = delete;

 private:
  std::string name_;
};

BusConfig Bus(std::uint32_t device_index, std::uint32_t channel) {
  BusConfig bus;
  bus.device_type = 41;
  bus.device_index = device_index;
  bus.channel = channel;
  bus.arbitration_bps = 1000000;
  bus.data_bps = 5000000;
  return bus;
}

HardwareConfig OneBus(const std::string &name, std::uint32_t device_index,
                      std::uint32_t channel) {
  HardwareConfig config;
  BusConfig bus = Bus(device_index, channel);
  bus.name = name;
  config.buses.push_back(std::move(bus));
  return config;
}

bool CreateFile(const std::filesystem::path &path, mode_t mode) {
  const int descriptor =
      ::open(path.c_str(), O_WRONLY | O_CREAT | O_TRUNC | O_CLOEXEC, 0600);
  if (descriptor < 0) {
    return false;
  }
  ::close(descriptor);
  return ::chmod(path.c_str(), mode) == 0;
}

std::filesystem::path FreshDirectory(const std::filesystem::path &root,
                                     const std::string &name,
                                     mode_t mode = 0700) {
  const std::filesystem::path directory = root / name;
  std::filesystem::create_directories(directory);
  ::chmod(directory.c_str(), mode);
  return directory;
}

bool IsDirectoryOwnedByCurrentUser(const std::filesystem::path &path) {
  struct stat info {};
  return ::stat(path.c_str(), &info) == 0 && S_ISDIR(info.st_mode) &&
         info.st_uid == ::geteuid() &&
         (info.st_mode & (S_IWGRP | S_IWOTH)) == 0;
}

mode_t ModeOf(const std::filesystem::path &path) {
  struct stat info {};
  if (::stat(path.c_str(), &info) != 0) {
    return 0;
  }
  return info.st_mode & 07777;
}

// Runs one acquisition in a child. Returns the child's result byte: 0 held, 1
// threw, 2 Acquire returned an empty lease; 100 means the child exited without
// reporting (the abnormal-exit case).
int ChildResult(const std::filesystem::path &directory,
                const HardwareConfig &config, bool report) {
  int descriptors[2];
  if (::pipe(descriptors) != 0) {
    return 101;
  }
  const pid_t child = ::fork();
  if (child == 0) {
    ::close(descriptors[0]);
    int result = 0;
    try {
      DeviceLease lease = DeviceLease::Acquire(config, directory);
      if (!lease.held()) {
        result = 2;
      }
    } catch (const std::exception &) {
      result = 1;
    }
    if (report) {
      const char byte = static_cast<char>(result);
      const ssize_t written = ::write(descriptors[1], &byte, 1);
      static_cast<void>(written);
    }
    ::_exit(0);
  }
  ::close(descriptors[1]);
  char byte = static_cast<char>(100);
  const ssize_t received = ::read(descriptors[0], &byte, 1);
  ::close(descriptors[0]);
  int status = 0;
  static_cast<void>(::waitpid(child, &status, 0));
  return received == 1 ? static_cast<int>(byte) : 100;
}

bool WriteByte(int descriptor, char byte) {
  return ::write(descriptor, &byte, 1) == 1;
}

int ReadByte(int descriptor) {
  char byte = 0;
  return ::read(descriptor, &byte, 1) == 1 ? static_cast<int>(byte) : -1;
}

// Starts a child that waits for one byte before it calls Acquire, so two
// children can enter the first-acquire path together. Result bytes:
//   'A' first acquisition held, 'C' genuine contention, 'E' setup failure;
//   'D' the winner released its lease on request;
//   'R'/'F' the reacquisition result after the parent starts the second phase.
struct WaitingChild {
  pid_t pid = -1;
  int start_fd = -1;
  int release_fd = -1;
  int result_fd = -1;
};

WaitingChild SpawnWaitingChild(const std::filesystem::path &directory,
                               const HardwareConfig &config) {
  WaitingChild child;
  int start_pipe[2];
  int release_pipe[2];
  int result_pipe[2];
  if (::pipe(start_pipe) != 0) {
    return child;
  }
  if (::pipe(release_pipe) != 0) {
    ::close(start_pipe[0]);
    ::close(start_pipe[1]);
    return child;
  }
  if (::pipe(result_pipe) != 0) {
    ::close(start_pipe[0]);
    ::close(start_pipe[1]);
    ::close(release_pipe[0]);
    ::close(release_pipe[1]);
    return child;
  }
  const pid_t pid = ::fork();
  if (pid == 0) {
    ::close(start_pipe[1]);
    ::close(release_pipe[1]);
    ::close(result_pipe[0]);
    if (ReadByte(start_pipe[0]) < 0) {
      ::_exit(0);
    }
    ::close(start_pipe[0]);

    DeviceLease lease;
    char first_phase = 'E';
    try {
      lease = DeviceLease::Acquire(config, directory);
      first_phase = lease.held() ? 'A' : 'E';
    } catch (const std::exception &error) {
      const bool contention = std::string_view(error.what())
                                  .find("already owned by another process") !=
                              std::string_view::npos;
      first_phase = contention ? 'C' : 'E';
    }
    static_cast<void>(WriteByte(result_pipe[1], first_phase));
    if (first_phase == 'E') {
      ::_exit(0);
    }

    if (first_phase == 'A') {
      if (ReadByte(release_pipe[0]) < 0) {
        ::_exit(0);
      }
      lease.Release();
      static_cast<void>(WriteByte(result_pipe[1], 'D'));
    }
    // The loser waits for the parent's go byte; the winner was released above
    // and waits for the same go byte before the second acquisition round.
    if (ReadByte(release_pipe[0]) < 0) {
      ::_exit(0);
    }

    // Keep the reacquired lease alive (via _exit, which skips destructors)
    // until the parent has both second-phase results.
    DeviceLease again;
    bool reacquired = false;
    try {
      again = DeviceLease::Acquire(config, directory);
      reacquired = again.held();
    } catch (const std::exception &) {
    }
    static_cast<void>(WriteByte(result_pipe[1], reacquired ? 'R' : 'F'));
    // Block so the other child attempts while this lease is still held.
    static_cast<void>(ReadByte(release_pipe[0]));
    ::_exit(0);
  }
  ::close(start_pipe[0]);
  ::close(release_pipe[0]);
  ::close(result_pipe[1]);
  child.pid = pid;
  child.start_fd = start_pipe[1];
  child.release_fd = release_pipe[1];
  child.result_fd = result_pipe[0];
  return child;
}

bool AcquireFails(const HardwareConfig &config,
                  const std::filesystem::path &directory,
                  std::string_view expected) {
  try {
    static_cast<void>(DeviceLease::Acquire(config, directory));
  } catch (const std::exception &error) {
    return std::string_view(error.what()).find(expected) !=
           std::string_view::npos;
  }
  return false;
}

bool AcquireDefaultFails(const HardwareConfig &config,
                         std::string_view expected) {
  try {
    static_cast<void>(DeviceLease::Acquire(config));
  } catch (const std::exception &error) {
    return std::string_view(error.what()).find(expected) !=
           std::string_view::npos;
  }
  return false;
}

}  // namespace

int main() {
  const TemporaryLockDirectory lock_directory;

  // One physical device is one lock, whatever channel or bus name the document
  // chooses.
  {
    DeviceLease parent =
        DeviceLease::Acquire(OneBus("can0", 0, 0), lock_directory.path());
    CHECK(parent.held());
    CHECK(parent.identities() == std::vector<std::string>{"can-41-0"});
    CHECK(ChildResult(lock_directory.path(), OneBus("can0", 0, 1), true) == 1);
    CHECK(ChildResult(lock_directory.path(), OneBus("left_leg", 0, 0), true) ==
          1);
  }

  // A different device index coexists.
  {
    DeviceLease parent =
        DeviceLease::Acquire(OneBus("can0", 0, 0), lock_directory.path());
    CHECK(ChildResult(lock_directory.path(), OneBus("can2", 1, 0), true) == 0);
  }

  // A failed second acquisition releases the first. The child holds device 1
  // for a moment; this process asks for device 0 then device 1 and must fail on
  // the second, after which device 0 is free again.
  {
    int ready_pipe[2];
    int release_pipe[2];
    CHECK(::pipe(ready_pipe) == 0);
    CHECK(::pipe(release_pipe) == 0);
    const pid_t child = ::fork();
    if (child == 0) {
      ::close(ready_pipe[0]);
      ::close(release_pipe[1]);
      DeviceLease lease =
          DeviceLease::Acquire(OneBus("held", 1, 0), lock_directory.path());
      static_cast<void>(WriteByte(ready_pipe[1], 'r'));
      // Hold device 1 until the parent has observed the failed combined
      // acquisition and the free device 0.
      static_cast<void>(ReadByte(release_pipe[0]));
      ::_exit(0);
    }
    ::close(ready_pipe[1]);
    ::close(release_pipe[0]);
    CHECK(ReadByte(ready_pipe[0]) == 'r');
    ::close(ready_pipe[0]);

    HardwareConfig both;
    both.buses.push_back(Bus(0, 0));
    both.buses[0].name = "a";
    both.buses.push_back(Bus(1, 0));
    both.buses[1].name = "b";
    CHECK(AcquireFails(both, lock_directory.path(), "can-41-1"));
    {
      DeviceLease free_after_failure =
          DeviceLease::Acquire(OneBus("a", 0, 0), lock_directory.path());
      CHECK(free_after_failure.held());
    }
    CHECK(WriteByte(release_pipe[1], 'x'));
    ::close(release_pipe[1]);
    int status = 0;
    static_cast<void>(::waitpid(child, &status, 0));
  }

  // A normal exit releases the lock.
  {
    CHECK(ChildResult(lock_directory.path(), OneBus("can0", 0, 0), true) == 0);
    DeviceLease lease =
        DeviceLease::Acquire(OneBus("can0", 0, 0), lock_directory.path());
    CHECK(lease.held());
    lease.Release();
    CHECK(!lease.held());
  }

  // An exit that never runs a destructor releases it too: the OS owns the
  // flock, not the C++ object.
  {
    CHECK(ChildResult(lock_directory.path(), OneBus("can0", 0, 0), false) ==
          100);
    DeviceLease lease =
        DeviceLease::Acquire(OneBus("can0", 0, 0), lock_directory.path());
    CHECK(lease.held());
  }

  // Re-entering Acquire from one process contends like another process would.
  {
    DeviceLease first =
        DeviceLease::Acquire(OneBus("can0", 0, 0), lock_directory.path());
    CHECK(
        AcquireFails(OneBus("can0", 0, 0), lock_directory.path(), "can-41-0"));
  }

  // The IMU is part of the same lease, keyed by its normalised identity.
  {
    HardwareConfig with_imu = OneBus("can0", 0, 0);
    with_imu.imu = irmv::configuration::ImuConfig{"YIS/IMU 0", 921600};
    DeviceLease lease = DeviceLease::Acquire(with_imu, lock_directory.path());
    CHECK(lease.identities() ==
          (std::vector<std::string>{"can-41-0", "imu-YIS_IMU_0"}));
  }

  // A missing lock directory is created atomically with owner-only access,
  // never world-writable-then-chmodded. Every missing component is created the
  // same way, not with the caller's default umask-derived directory mode.
  {
    const auto directory =
        lock_directory.path() / "created-owner-only" / "nested" / "lease";
    CHECK(!std::filesystem::exists(directory));
    DeviceLease lease = DeviceLease::Acquire(OneBus("can0", 0, 0), directory);
    CHECK(lease.held());
    CHECK(IsDirectoryOwnedByCurrentUser(directory));
    CHECK(IsDirectoryOwnedByCurrentUser(directory.parent_path()));
    CHECK(IsDirectoryOwnedByCurrentUser(directory.parent_path().parent_path()));
  }

  // A group- or world-writable lock directory lets another user plant the lock
  // file this process would trust, so it is refused before any lock is taken.
  // The lease must not "repair" an existing directory by chmodding it.
  {
    const auto directory =
        FreshDirectory(lock_directory.path(), "writable-directory", 0777);
    CHECK(AcquireFails(OneBus("can0", 0, 0), directory,
                       "group- or world-writable"));
    CHECK(ModeOf(directory) == 0777);
  }
  {
    const auto directory =
        FreshDirectory(lock_directory.path(), "group-writable-directory", 0770);
    CHECK(AcquireFails(OneBus("can0", 0, 0), directory,
                       "group- or world-writable"));
    CHECK(ModeOf(directory) == 0770);
  }

  // A regular file where the lock directory belongs is not a directory.
  {
    const auto file = lock_directory.path() / "directory-is-a-file";
    CHECK(CreateFile(file, 0600));
    CHECK(AcquireFails(OneBus("can0", 0, 0), file, "is not a directory"));
  }

  // A relative directory is not accepted: it would depend on the caller's
  // working directory and could silently name a different lock scope.
  {
    CHECK(AcquireFails(OneBus("can0", 0, 0), "relative-locks",
                       "must be an absolute path"));
  }

  // "." and ".." components are refused: the lease requires the canonical
  // absolute spelling instead of resolving them itself.
  {
    CHECK(AcquireFails(OneBus("can0", 0, 0), lock_directory.path() / "..",
                       "'.' or '..'"));
    CHECK(AcquireFails(OneBus("can0", 0, 0), lock_directory.path() / ".",
                       "'.' or '..'"));
  }

  // A lock-directory symlink is refused, even when it points at a safe
  // directory. The target must not be opened, locked, or modified.
  {
    const auto target = FreshDirectory(lock_directory.path(), "symlink-target");
    const auto link = lock_directory.path() / "alias-link";
    CHECK(::symlink(target.c_str(), link.c_str()) == 0);
    CHECK(AcquireFails(OneBus("can0", 0, 0), link, "symbolic link"));
    CHECK(!std::filesystem::exists(target / "can-41-0.lock"));
    CHECK(ModeOf(target) == 0700);
    CHECK(std::filesystem::is_symlink(link));
  }

  // A symlink among the ancestors is refused before anything below it is
  // created or modified.
  {
    const auto target = FreshDirectory(lock_directory.path(), "parent-target");
    const auto link = lock_directory.path() / "parent-link";
    CHECK(::symlink(target.c_str(), link.c_str()) == 0);
    CHECK(AcquireFails(OneBus("can0", 0, 0), link / "lease", "symbolic link"));
    CHECK(!std::filesystem::exists(target / "lease"));
    CHECK(ModeOf(target) == 0700);
  }

  // A symlink to a regular file fails closed as a symlink.
  {
    const auto file = lock_directory.path() / "symlink-target-file";
    CHECK(CreateFile(file, 0600));
    const auto link = lock_directory.path() / "symlink-to-file";
    CHECK(::symlink(file.c_str(), link.c_str()) == 0);
    CHECK(AcquireFails(OneBus("can0", 0, 0), link, "symbolic link"));
  }

  // A symlink loop is refused instead of followed forever.
  {
    const auto first = lock_directory.path() / "loop-a";
    const auto second = lock_directory.path() / "loop-b";
    CHECK(::symlink(second.c_str(), first.c_str()) == 0);
    CHECK(::symlink(first.c_str(), second.c_str()) == 0);
    CHECK(AcquireFails(OneBus("can0", 0, 0), first, "symbolic link"));
  }

  // A planted lock-file symlink is refused by O_NOFOLLOW.
  {
    const auto directory =
        FreshDirectory(lock_directory.path(), "symlink-lock-file");
    const auto target = directory / "target";
    CHECK(CreateFile(target, 0600));
    CHECK(::symlink(target.c_str(), (directory / "can-41-0.lock").c_str()) ==
          0);
    CHECK(
        AcquireFails(OneBus("can0", 0, 0), directory, "cannot open the lock"));
  }

  // A non-regular lock file is refused after the open.
  {
    const auto directory =
        FreshDirectory(lock_directory.path(), "fifo-lock-file");
    CHECK(::mkfifo((directory / "can-41-0.lock").c_str(), 0600) == 0);
    CHECK(
        AcquireFails(OneBus("can0", 0, 0), directory, "is not a regular file"));
  }

  // A hard-linked lock file can be shared outside the lock directory and is
  // refused, even though it is a regular file owned by this user.
  {
    const auto directory =
        FreshDirectory(lock_directory.path(), "hardlink-lock-file");
    const auto path = directory / "can-41-0.lock";
    CHECK(CreateFile(path, 0600));
    CHECK(::link(path.c_str(), (directory / "second-name").c_str()) == 0);
    CHECK(AcquireFails(OneBus("can0", 0, 0), directory, "multiple hard links"));
  }

  // A group- or world-writable lock file that already exists is refused.
  {
    const auto directory =
        FreshDirectory(lock_directory.path(), "writable-lock-file");
    CHECK(CreateFile(directory / "can-41-0.lock", 0666));
    CHECK(AcquireFails(OneBus("can0", 0, 0), directory,
                       "group- or world-writable"));
  }

  // A writable non-sticky ancestor lets another user replace the lock directory
  // itself, even though the directory itself is owner-only. The acquisition is
  // refused before the planted directory is used, and the lock file is never
  // created.
  {
    const auto unsafe =
        FreshDirectory(lock_directory.path(), "unsafe-ancestor", 0777);
    const auto directory = FreshDirectory(unsafe, "lease");
    CHECK(AcquireFails(OneBus("can0", 0, 0), directory,
                       "group- or world-writable"));
    CHECK(!std::filesystem::exists(directory / "can-41-0.lock"));
    CHECK(ModeOf(directory) == 0700);
  }
  {
    const auto unsafe =
        FreshDirectory(lock_directory.path(), "group-unsafe-ancestor", 0770);
    const auto directory = FreshDirectory(unsafe, "lease");
    CHECK(AcquireFails(OneBus("can0", 0, 0), directory,
                       "group- or world-writable"));
  }

  // A sticky writable ancestor is safe: another user cannot replace this
  // process's entry, so the lock below it can be acquired. Ordinary /tmp and
  // /run/lock are of this form.
  {
    const auto sticky =
        FreshDirectory(lock_directory.path(), "sticky-ancestor", 01777);
    const auto directory = FreshDirectory(sticky, "lease");
    DeviceLease lease = DeviceLease::Acquire(OneBus("can0", 0, 0), directory);
    CHECK(lease.held());
    CHECK(std::filesystem::exists(directory / "can-41-0.lock"));
  }

#ifdef O_PATH
  // On Linux O_PATH traversal needs only search (execute) permission on the
  // ancestors, not read permission on the ancestor directory itself.
  {
    const auto restricted =
        FreshDirectory(lock_directory.path(), "execute-only-ancestor", 0711);
    const auto directory = FreshDirectory(restricted, "lease");
    DeviceLease lease = DeviceLease::Acquire(OneBus("can0", 0, 0), directory);
    CHECK(lease.held());
    CHECK(ModeOf(restricted) == 0711);
    lease.Release();
    CHECK(::chmod(restricted.c_str(), 0700) == 0);
  }
#endif

  // Ancestors owned by a third user are not trusted, even when read-only to
  // this process: the owner can rename the lock directory at any time. Fixture
  // creation needs root because the non-root user cannot give a directory away.
  if (::geteuid() == 0) {
    {
      const auto ancestor =
          FreshDirectory(lock_directory.path(), "other-user-ancestor");
      const auto directory = FreshDirectory(ancestor, "lease");
      CHECK(::chown(ancestor.c_str(), 65534, 65534) == 0);
      CHECK(AcquireFails(OneBus("can0", 0, 0), directory,
                         "owned by another user"));
    }

    // A lock directory owned by another user is refused even with safe mode.
    {
      const auto directory =
          FreshDirectory(lock_directory.path(), "other-owner-directory");
      CHECK(::chown(directory.c_str(), 65534, 65534) == 0);
      CHECK(AcquireFails(OneBus("can0", 0, 0), directory,
                         "not owned by this user"));
    }

    // A lock file owned by another user is refused even with safe mode.
    {
      const auto directory =
          FreshDirectory(lock_directory.path(), "other-owner-lock");
      const auto path = directory / "can-41-0.lock";
      CHECK(CreateFile(path, 0600));
      CHECK(::chown(path.c_str(), 65534, 65534) == 0);
      CHECK(AcquireFails(OneBus("can0", 0, 0), directory,
                         "not owned by this user"));
    }
  }

  // The environment override is honoured only when it names a safe absolute
  // directory; an unsafe override is refused, not silently replaced.
  {
    const auto safe = lock_directory.path() / "override-locks";
    {
      const EnvironmentVariable override("IRMV_LOCK_DIR", safe.string());
      DeviceLease lease = DeviceLease::Acquire(OneBus("can0", 0, 0));
      CHECK(lease.held());
      CHECK(IsDirectoryOwnedByCurrentUser(safe));
    }
    const auto unsafe =
        FreshDirectory(lock_directory.path(), "unsafe-override", 0777);
    {
      const EnvironmentVariable override("IRMV_LOCK_DIR", unsafe.string());
      CHECK(AcquireDefaultFails(OneBus("can0", 0, 0),
                                "group- or world-writable"));
    }
    {
      const EnvironmentVariable override("IRMV_LOCK_DIR", "relative-locks");
      CHECK(AcquireDefaultFails(OneBus("can0", 0, 0),
                                "must be an absolute path"));
    }
  }

  // Two processes that enter first acquisition together must create one
  // directory and contest one lock: exactly one acquires, the other reports
  // genuine contention (not a setup error). The winner holds its lease until
  // the parent asks it to release, then both race to reacquire after release:
  // exactly one wins again.
  {
    const auto directory = lock_directory.path() / "simultaneous-first";
    const HardwareConfig config = OneBus("can0", 0, 0);
    WaitingChild first = SpawnWaitingChild(directory, config);
    WaitingChild second = SpawnWaitingChild(directory, config);
    CHECK(first.pid > 0);
    CHECK(second.pid > 0);
    CHECK(WriteByte(first.start_fd, 'x'));
    CHECK(WriteByte(second.start_fd, 'x'));
    ::close(first.start_fd);
    ::close(second.start_fd);

    const int first_phase_first = ReadByte(first.result_fd);
    const int first_phase_second = ReadByte(second.result_fd);
    // A setup failure would be 'E' and is not accepted as contention.
    CHECK(first_phase_first == 'A' || first_phase_first == 'C');
    CHECK(first_phase_second == 'A' || first_phase_second == 'C');
    CHECK((first_phase_first == 'A') != (first_phase_second == 'A'));

    WaitingChild &winner = first_phase_first == 'A' ? first : second;
    CHECK(WriteByte(winner.release_fd, 'r'));
    CHECK(ReadByte(winner.result_fd) == 'D');

    CHECK(WriteByte(first.release_fd, 'g'));
    CHECK(WriteByte(second.release_fd, 'g'));
    const int second_phase_first = ReadByte(first.result_fd);
    const int second_phase_second = ReadByte(second.result_fd);
    CHECK(WriteByte(first.release_fd, 'd'));
    CHECK(WriteByte(second.release_fd, 'd'));
    ::close(first.release_fd);
    ::close(second.release_fd);
    ::close(first.result_fd);
    ::close(second.result_fd);

    int status = 0;
    static_cast<void>(::waitpid(first.pid, &status, 0));
    static_cast<void>(::waitpid(second.pid, &status, 0));
    CHECK(second_phase_first == 'R' || second_phase_first == 'F');
    CHECK(second_phase_second == 'R' || second_phase_second == 'F');
    CHECK((second_phase_first == 'R') != (second_phase_second == 'R'));
    CHECK(IsDirectoryOwnedByCurrentUser(directory));
  }
  return 0;
}
