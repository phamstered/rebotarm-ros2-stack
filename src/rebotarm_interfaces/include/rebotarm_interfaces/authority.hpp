#pragma once
#include <fcntl.h>
#include <sys/file.h>
#include <sys/stat.h>
#include <unistd.h>
#include <cstdlib>
#include <filesystem>
#include <stdexcept>
#include <string>

namespace rebotarm_interfaces {
// Cooperative exclusion for the installed user on one host and ROS domain.
// Multiple legacy preview processes can coexist. A motion Runtime requires
// exclusive admission. Only an explicitly read-only gateway bypasses this lock.
inline std::filesystem::path state_directory(size_t domain) {
  const auto *home = std::getenv("HOME");
  if (!home || *home != '/') throw std::runtime_error("Invalid HOME");
  auto dir = std::filesystem::path(home) / ".local/state/rebotarm" /
    ("domain-" + std::to_string(domain));
  std::filesystem::create_directories(dir.parent_path());
  if (mkdir(dir.c_str(), 0700) && errno != EEXIST)
    throw std::runtime_error("Cannot create private Runtime state directory");
  struct stat st{};
  if (lstat(dir.c_str(), &st) || !S_ISDIR(st.st_mode) || st.st_uid != getuid() ||
      (st.st_mode & 0022)) throw std::runtime_error("Unsafe Runtime state directory");
  return dir;
}

class Authority {
 public:
  explicit Authority(size_t domain, bool runtime)
  : dir_(state_directory(domain)) {
    int fd = open((dir_ / "control.lock").c_str(), O_RDWR | O_CREAT | O_NOFOLLOW | O_CLOEXEC, 0600);
    if (fd < 0) throw std::runtime_error("Cannot open control lock");
    if (flock(fd, (runtime ? LOCK_EX : LOCK_SH) | LOCK_NB) != 0) {
      close(fd);
      throw std::runtime_error("已有执行端占用该 ROS 域，请核实原任务并停止旧执行端");
    }
    fd_ = fd;
  }
  Authority(const Authority &) = delete;
  Authority &operator=(const Authority &) = delete;
  ~Authority() { close(fd_); }

  bool unresolved() const {
    struct stat st{};
    return lstat((dir_ / "pending").c_str(), &st) == 0 || errno != ENOENT;
  }

  bool matches(const std::string &id) const {
    if (id.empty() || id.size() > 60) return false;
    int fd = open((dir_ / "pending").c_str(), O_RDONLY | O_NOFOLLOW | O_NONBLOCK | O_CLOEXEC);
    if (fd < 0) return false;
    char data[64]{};
    const auto bytes = read(fd, data, sizeof(data));
    close(fd);
    return bytes == static_cast<ssize_t>(id.size()) && std::string(data, id.size()) == id;
  }
  void mark(const std::string &id) const {
    if (id.empty() || id.size() > 60) throw std::invalid_argument("Invalid task ID");
    int fd = open((dir_ / "pending").c_str(), O_CREAT | O_EXCL | O_WRONLY | O_CLOEXEC, 0600);
    if (fd < 0) throw std::runtime_error("尚有未核验的任务记录");
    const bool saved = write(fd, id.data(), id.size()) == static_cast<ssize_t>(id.size()) && fsync(fd) == 0;
    close(fd);
    if (!saved) throw std::runtime_error("Unable to persist task ID");
    sync_directory();
  }
  void clear(const std::string &id) const {
    if (!matches(id)) throw std::runtime_error("Unrelated or incomplete control checkpoint");
    if (unlink((dir_ / "pending").c_str()) && errno != ENOENT)
      throw std::runtime_error("Cannot remove control checkpoint");
    sync_directory();
  }

 private:
  void sync_directory() const {
    const int fd = open(dir_.c_str(), O_DIRECTORY | O_RDONLY | O_CLOEXEC);
    if (fd < 0) throw std::runtime_error("Unable to open state directory");
    int status = fsync(fd);
    close(fd);
    if (status != 0) throw std::runtime_error("Unable to persist control checkpoint");
  }
  std::filesystem::path dir_;
  int fd_{-1};
};
}  // namespace rebotarm_interfaces
