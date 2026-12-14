#pragma once

#include <sys/prctl.h>
#include <pthread.h>
#include <sys/wait.h>
#include <unistd.h>
#include <cerrno>
#include <csignal>
#include <filesystem>
#include <stdexcept>
#include <string>
#include <vector>

namespace rebotarm_calibration {
namespace fs = std::filesystem;

// Only the sampling client is supervised. Its pre-existing POS_VEL owner is a
// separate safety boundary and requests HOLD if its client vanishes.
class Worker {
 public:
  Worker() = default;
  Worker(const Worker &) = delete;
  Worker &operator=(const Worker &) = delete;
  ~Worker() { if (pid_ > 0) kill(pid_, SIGINT); }

  static void validate(const fs::path &dir) {
    if (!fs::is_directory(dir) || fs::is_symlink(dir))
      throw std::invalid_argument("标定配置目录不存在或为链接");
    for (const auto *name : {"config.json", "origin.json", "seed.json", "robot.urdf"}) {
      const auto path = dir / name;
      if (!fs::is_regular_file(path) || fs::is_symlink(path))
        throw std::invalid_argument(std::string("标定配置缺失或为链接 ") + name);
    }
    if (!fs::is_socket(dir / "owner.sock") || fs::is_symlink(dir / "owner.sock"))
      throw std::invalid_argument("请在现场确认后单独启动标定 owner");
  }

  void start(const fs::path &package_prefix, const fs::path &dir, const fs::path &output) {
    if (pid_ > 0) throw std::logic_error("标定采集已启动");
    validate(dir);
    if (!fs::create_directory(output)) throw std::runtime_error("不能覆盖已有标定记录");
    const std::vector<std::string> args = {
      "/usr/bin/python3", "-s", package_prefix / "lib/rebotarm_calibration/run.py",
      "--owner-socket", dir / "owner.sock", "--config", dir / "config.json",
      "--origin", dir / "origin.json", "--seed-dataset", dir / "seed.json",
      "--urdf", dir / "robot.urdf", "--output", output, "--armed"};
    std::vector<char *> argv;
    for (const auto &arg : args) argv.push_back(const_cast<char *>(arg.c_str()));
    argv.push_back(nullptr);
    const pid_t parent = getpid();
    sigset_t blocked, previous;
    sigemptyset(&blocked);
    sigaddset(&blocked, SIGINT);
    if (pthread_sigmask(SIG_BLOCK, &blocked, &previous))
      throw std::runtime_error("无法设置采集任务取消信号");
    const auto pid = fork();
    if (pid != 0) pthread_sigmask(SIG_SETMASK, &previous, nullptr);
    if (pid < 0) throw std::runtime_error("无法启动标定子进程");
    if (!pid) {
      // Runtime death must close the client socket even while Python is busy.
      if (prctl(PR_SET_PDEATHSIG, SIGKILL) != 0 || getppid() != parent) _exit(126);
      // A cancel racing fork must not run the parent's ROS SIGINT handler.
      struct sigaction action{};
      action.sa_handler = SIG_DFL;
      sigemptyset(&action.sa_mask);
      if (sigaction(SIGINT, &action, nullptr) || sigprocmask(SIG_UNBLOCK, &blocked, nullptr)) _exit(126);
      execv(argv[0], argv.data());
      _exit(127);
    }
    pid_ = pid;
  }

  void cancel() { if (pid_ > 0) kill(pid_, SIGINT); }
  bool exited() {
    if (pid_ < 0) return true;
    int status = 0;
    auto result = waitpid(pid_, &status, WNOHANG);
    if (result == 0 || (result < 0 && errno == EINTR)) return false;
    clean_ = result == pid_ && WIFEXITED(status) && WEXITSTATUS(status) == 0;
    pid_ = -1;
    return true;
  }
  bool clean_exit() const { return clean_; }

 private:
  pid_t pid_{-1};
  bool clean_{false};
};
}  // namespace rebotarm_calibration
