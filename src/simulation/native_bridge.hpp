#pragma once

#include <fcntl.h>
#include <poll.h>
#include <sys/socket.h>
#include <sys/stat.h>
#include <sys/un.h>
#include <unistd.h>

#include <array>
#include <cerrno>
#include <cstring>
#include <filesystem>
#include <stdexcept>
#include <string>
#include <system_error>

#include "irmv/simulation/codec.hpp"

namespace irmv::simulation {
namespace native {
[[noreturn]] inline void IoError(const char* what) {
  throw std::system_error(errno, std::generic_category(), what);
}
class Descriptor {
 public:
  Descriptor() = default;
  Descriptor(const Descriptor&) = delete;
  Descriptor& operator=(const Descriptor&) = delete;
  ~Descriptor() { Reset(); }
  void Reset(int fd = -1) {
    if (fd_ >= 0) close(fd_);
    fd_ = fd;
  }
  int get() const { return fd_; }

 private:
  int fd_{-1};
};

class Listener {
 public:
  explicit Listener(const std::filesystem::path& path)
      : name_(path.filename()) {
    if (!path.is_absolute() || name_ != "bridge.sock")
      throw std::runtime_error("invalid bridge path");
    directory_.Reset(open("/", O_RDONLY | O_CLOEXEC | O_DIRECTORY));
    for (const auto& part : path.parent_path().relative_path()) {
      if (part == "..") throw std::runtime_error("unsafe bridge path");
      directory_.Reset(openat(directory_.get(), part.c_str(),
                              O_RDONLY | O_CLOEXEC | O_DIRECTORY | O_NOFOLLOW));
      if (directory_.get() < 0) IoError("bridge directory");
    }
    struct stat st {};
    if (fstat(directory_.get(), &st) || st.st_uid != geteuid() ||
        (st.st_mode & 0777) != 0700)
      throw std::runtime_error("bridge directory must be private 0700");
    socket_.Reset(
        socket(AF_UNIX, SOCK_SEQPACKET | SOCK_NONBLOCK | SOCK_CLOEXEC, 0));
    if (fd() < 0) IoError("bridge socket");
    auto pinned =
        "/proc/self/fd/" + std::to_string(directory_.get()) + "/" + name_;
    sockaddr_un addr{};
    addr.sun_family = AF_UNIX;
    if (pinned.size() >= sizeof(addr.sun_path))
      throw std::runtime_error("long bridge path");
    std::memcpy(addr.sun_path, pinned.c_str(), pinned.size() + 1);
    if (bind(fd(), reinterpret_cast<sockaddr*>(&addr), sizeof(addr)))
      IoError("bridge bind");
    if (fstatat(directory_.get(), name_.c_str(), &bound_, AT_SYMLINK_NOFOLLOW))
      IoError("bridge inode");
  }
  ~Listener() {
    struct stat st {};
    if (!fstatat(directory_.get(), name_.c_str(), &st, AT_SYMLINK_NOFOLLOW) &&
        st.st_ino == bound_.st_ino && st.st_dev == bound_.st_dev &&
        S_ISSOCK(st.st_mode))
      unlinkat(directory_.get(), name_.c_str(), 0);
  }
  int fd() const { return socket_.get(); }
  void Listen() {
    if (listen(fd(), 2)) IoError("bridge listen");
  }

 private:
  std::string name_;
  Descriptor directory_, socket_;
  struct stat bound_ {};
};

class Peer {
 public:
  int fd() const { return socket_.get(); }
  Role role = Role::Coordinator;  // Unidentified until the first Hello.
  void Accept(int listener) {
    socket_.Reset(
        accept4(listener, nullptr, nullptr, SOCK_NONBLOCK | SOCK_CLOEXEC));
    if (fd() < 0) IoError("accept");
    ucred cred{};
    socklen_t size = sizeof(cred);
    if (getsockopt(fd(), SOL_SOCKET, SO_PEERCRED, &cred, &size) ||
        size != sizeof(cred) || cred.uid != geteuid() || cred.pid <= 0)
      throw std::runtime_error("invalid peer credentials");
  }
  void Close() { socket_.Reset(); }
  bool pending() const { return count_ != 0; }
  pollfd Watch() const {
    return {fd(), static_cast<short>(POLLIN | (pending() ? POLLOUT : 0)), 0};
  }
  enum class Input { FrameReady, Empty, Eof };
  Input Receive(Frame& frame, ByteBuffer& buffer) {
    const auto n = recv(fd(), buffer.bytes.data(), buffer.bytes.size(),
                        MSG_TRUNC | MSG_DONTWAIT);
    if (n < 0) {
      if (errno == EAGAIN || errno == EINTR) return Input::Empty;
      if (errno == ECONNRESET) return Input::Eof;
      IoError("bridge recv");
    }
    if (n == 0) return Input::Eof;
    if (static_cast<std::size_t>(n) > buffer.bytes.size() ||
        !Decode({buffer.bytes.data(), static_cast<std::size_t>(n)}, &frame))
      throw std::runtime_error("invalid local protocol packet");
    return Input::FrameReady;
  }
  void Send(const Frame& frame, ByteBuffer& buffer) {
    if (!pending() && TrySend(frame, buffer)) return;
    if (count_ == queue_.size())
      throw std::runtime_error("bridge output capacity");
    queue_[(head_ + count_) % queue_.size()] = frame;
    ++count_;
  }
  void Flush(ByteBuffer& buffer) {
    while (pending() && TrySend(queue_[head_], buffer)) {
      head_ = (head_ + 1) % queue_.size();
      --count_;
    }
  }

 private:
  bool TrySend(const Frame& frame, ByteBuffer& buffer) {
    if (!Encode(frame, &buffer))
      throw std::runtime_error("invalid outgoing frame");
    auto n = send(fd(), buffer.bytes.data(), buffer.size,
                  MSG_NOSIGNAL | MSG_DONTWAIT);
    if (n < 0 && (errno == EAGAIN || errno == EINTR)) return false;
    if (n < 0) IoError("bridge send");
    if (static_cast<std::size_t>(n) != buffer.size)
      throw std::runtime_error("short packet");
    return true;
  }
  Descriptor socket_;
  std::array<Frame, kFrameQueueCapacity> queue_;
  std::size_t head_{}, count_{};
};
}  // namespace native
}  // namespace irmv::simulation
