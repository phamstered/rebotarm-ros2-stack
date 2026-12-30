// SPDX-License-Identifier: MIT
#include "microros_stm32h723_bridge/gravity_regressor.hpp"
#include "microros_stm32h723_bridge/gravity_trace.hpp"

#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <fcntl.h>
#include <fstream>
#include <iomanip>
#include <limits>
#include <locale>
#include <openssl/evp.h>
#include <sstream>
#include <filesystem>
#include <stdexcept>
#include <thread>
#include <unistd.h>

namespace microros_stm32h723_bridge::gravity_trace
{
namespace
{
using Clock = std::chrono::steady_clock;
int64_t now_ns() noexcept
{
  return std::chrono::duration_cast<std::chrono::nanoseconds>(
    Clock::now().time_since_epoch()).count();
}

// Separate queues avoid contending with the identification task's own queue.
// A full diagnostic queue invalidates the trace, not the control session.
template<typename T, size_t N>
class Queue
{
  std::array<T, N> rows_{};
  std::atomic<size_t> read_{0}, write_{0}, peak_{0};

public:
  void reset_peak() noexcept {peak_.store(0, std::memory_order_relaxed);}
  size_t peak() const noexcept {return peak_.load(std::memory_order_relaxed);}
  size_t written() const noexcept {return write_.load(std::memory_order_acquire);}
  size_t consumed() const noexcept {return read_.load(std::memory_order_relaxed);}
  bool push(const T & row) noexcept
  {
    const auto i = write_.load(std::memory_order_relaxed);
    const auto size = i - read_.load(std::memory_order_acquire);
    if (size == N) {return false;}
    if (size + 1 > peak()) {peak_.store(size + 1, std::memory_order_relaxed);}
    rows_[i % N] = row;
    write_.store(i + 1, std::memory_order_release);
    return true;
  }
  bool pop(T & row) noexcept
  {
    const auto i = read_.load(std::memory_order_relaxed);
    if (i == write_.load(std::memory_order_acquire)) {return false;}
    row = rows_[i % N];
    read_.store(i + 1, std::memory_order_release);
    return true;
  }
};

enum class Kind {Start, State, Event, End};
struct Row
{
  Kind kind;
  uint64_t token{};
  size_t through{};
  int64_t at{now_ns()};
  Goal goal{};
  Reading sample{};
  SweepFrame sweep{};
  uint8_t phase{};
  size_t pose{}, dropped{}, record_peak{}, command_peak{};
  ArmValues target{};
  std::array<char, 32> name{};
  std::array<char, 4096> message{};
};

struct Publication
{
  uint64_t token;
  int64_t at;
  Command value;
};

// One managed hardware and one gravity controller share this DSO. Outlive
// both instances so that even a late hardware callback cannot access a freed
// controller. Never interleave commands from different goal generations.
static_assert(std::atomic<uint64_t>::is_always_lock_free);
std::atomic_flag owner = ATOMIC_FLAG_INIT;
std::atomic_flag posting = ATOMIC_FLAG_INIT;
std::atomic<uint64_t> active{0}, losses{0};
uint64_t next_token{0};  // exclusive Recorder owner
Queue<Publication, 512> commands;

std::string hex(const unsigned char * bytes, size_t count)
{
  std::ostringstream out;
  for (size_t i = 0; i < count; ++i) {
    out << std::hex << std::setfill('0') << std::setw(2) << static_cast<unsigned>(bytes[i]);
  }
  return out.str();
}

}  // namespace

std::string trace_id(const GoalId & goal)
{
  return hex(goal.data(), goal.size());
}

std::string fingerprint(const std::string & path)
{
  std::ifstream file(path, std::ios::binary);
  std::unique_ptr<EVP_MD_CTX, decltype(&EVP_MD_CTX_free)> hash(EVP_MD_CTX_new(), EVP_MD_CTX_free);
  unsigned char digest[EVP_MAX_MD_SIZE];
  unsigned length{};
  std::array<char, 8192> buf;
  if (!file || !hash || !EVP_DigestInit_ex(hash.get(), EVP_sha256(), nullptr)) {
    throw std::runtime_error("model hash initialization");
  }
  while (file.read(buf.data(), buf.size()) || file.gcount()) {
    if (!EVP_DigestUpdate(hash.get(), buf.data(), file.gcount())) {
      throw std::runtime_error("model hash update");
    }
  }
  if (!file.eof() || !EVP_DigestFinal_ex(hash.get(), digest, &length)) {
    throw std::runtime_error("model hash");
  }
  return hex(digest, length);
}

namespace
{
const char * phase_name(uint8_t phase)
{
  using namespace gravity_identification;
  switch (phase) {
    case PHASE_ARMING: return "ARMING";
    case PHASE_ARMED: return "ARMED";
    case PHASE_MOVING: return "MOVING";
    case PHASE_HOLD_SETTLE: return "HOLD_SETTLE";
    case PHASE_CAPTURING: return "CAPTURING";
    case PHASE_FITTING: return "FITTING";
    case PHASE_ABORTING: return "ABORTING";
    case PHASE_VERIFY_STOP: return "VERIFY_STOP";
    default: return "UNKNOWN";
  }
}

std::string quote(const char * value)
{
  std::string result = "\"";
  for (; *value; ++value) {
    if (*value == '"' || *value == '\\') {result += '\\';}
    if (static_cast<unsigned char>(*value) < 32) {
      result += "\\u00" + hex(reinterpret_cast<const unsigned char *>(value), 1);
    } else {result += *value;}
  }
  return result + '"';
}

// State vectors contain all six arm coordinates. The ten gravity basis
// coefficients must be serialized in full. A wire command also includes a
// seventh motor slot that is logged separately in its own units.
template<typename T, std::size_t N>
std::string vector_json(const std::array<T, N> & values)
{
  std::ostringstream out;
  out.imbue(std::locale::classic());
  out << std::setprecision(17) << '[';
  for (size_t i = 0; i < N; ++i) {
    if (i) {out << ',';}
    if (std::isfinite(values[i])) {out << values[i];} else {out << "null";}
  }
  return out.str() + ']';
}

std::string arm_json(const std::array<float, 7> & slots)
{
  std::array<float, 6> arm;
  std::copy_n(slots.begin(), arm.size(), arm.begin());
  return vector_json(arm);
}

std::string stamp(int64_t ns)
{
  return ns > 0 ? "\"" + std::to_string(ns) + "\"" : "null";
}

std::string serialize(const Publication & p)
{
  const auto & c = p.value;
  std::ostringstream out;
  out.imbue(std::locale::classic());
  out << "{\"kind\":\"command\",\"steady_ns\":" << stamp(p.at)
      << ",\"source_ns\":" << stamp(c.source_ns) << ",\"mode\":" << unsigned(c.mode)
      << ",\"sequence\":" << c.sequence
      << ",\"boot_id\":" << (c.boot_id ? quote(std::to_string(c.boot_id).c_str()) : "null")
      << ",\"status_source_ns\":" << stamp(c.status_source_ns)
      << ",\"control_epoch\":" << (c.boot_id ? std::to_string(c.epoch) : "null")
      << ",\"accepted_sequence\":" << (c.boot_id ? std::to_string(c.accepted) : "null")
      << ",\"fault_code\":" << (c.boot_id ? std::to_string(c.fault) : "null")
      << ",\"q_ref\":" << arm_json(c.q);
  out << ",\"gripper_motor_rad\":";
  if (std::isfinite(c.q[6])) {out << std::setprecision(17) << c.q[6];}
  else {out << "null";}
  if (c.lease_id) {
    out << ",\"drive\":\"POS_VEL\",\"source_id\":\"" << c.source_id << "\""
        << ",\"lease_id\":" << c.lease_id << ",\"velocity_limit\":" << arm_json(c.velocity_limit);
  } else {
    out << ",\"dq_ref\":" << arm_json(c.dq)
        << ",\"kp\":" << arm_json(c.kp) << ",\"kd\":" << arm_json(c.kd)
        << ",\"ff\":" << arm_json(c.ff);
  }
  out << "}\n";
  return out.str();
}

std::string serialize(const Row & row, const std::string & hash)
{
  std::ostringstream out;
  out.imbue(std::locale::classic());
  out << std::setprecision(17) << "{\"steady_ns\":" << stamp(row.at);
  if (row.kind == Kind::Start) {
    const auto & g = row.goal;
    const bool pos_vel = gravity_identification::pos_vel_profile(g.mode);
    out << ",\"kind\":\"start\",\"schema\":\"rebotarm.gravity.trace." << (pos_vel ? "v2" : "v1") << "\""
        << ",\"drive\":\"" << (pos_vel ? "POS_VEL" : "MIT") << "\""
        << ",\"gravity_table_version\":2,\"plan_min_mm\":" << gravity_identification::table::kPlanMm
        << ",\"live_min_mm\":" << gravity_identification::table::kLiveMm
        << ",\"goal_uuid\":\"" << trace_id(g.uuid) << "\""
        << ",\"command_id\":" << quote(g.command_id.data())
        << ",\"preview_id\":" << quote(g.preview_id.data())
        << ",\"profile\":\"" << (g.triple ? "triple" :
          (g.mode == gravity_identification::kManagedWide ||
          g.mode == gravity_identification::kManagedPosVelWide ? "wide" : "standard")) << "\""
        << ",\"feedback_timeout_ms\":" << g.timeout_ms << ",\"transition_speed_rad_s\":" << g.transition_speed
        << ",\"urdf_sha256\":\"" << hash << "\",\"mode\":" << g.mode
        << ",\"task_kind\":\"" << (g.friction ? "friction" : "gravity")
        << "\",\"pose_count\":" << g.count << ",\"boot_id\":\"" << g.boot
        << "\",\"source_id\":\"" << g.source << "\",\"control_epoch\":" << g.epoch
        << ",\"lease_id\":" << g.lease << ",\"learned_gravity\":" << (g.learned_gravity ? "true" : "false")
        << ",\"joint_mask\":" << g.mask << ",\"settle_s\":" << g.settle
        << ",\"window_s\":" << g.window << ",\"tolerance_rad\":" << g.tolerance
        << ",\"speed_rad_s\":" << g.speed << ",\"drift_rad\":" << g.drift
        << ",\"max_effort_nm\":" << g.limit;
    out << ",\"compensation_revision\":" << g.compensation_revision
        << ",\"gravity_model_id\":\"" << gravity_identification::kBasis << "/" << hash << "\""
        << ",\"gravity_source\":\"" << (pos_vel ? "none" : (g.learned_gravity ? "regressor" : "urdf")) << "\"";
    if (g.learned_gravity) {out << ",\"gravity_beta\":" << vector_json(g.gravity_beta);}
    const bool measured = g.mode == gravity_identification::kManagedMeasuredJ123;
    if (pos_vel && g.plateau) {
      using Obs = gravity_identification::PlateauObservation;
      out << ",\"sampling_policy\":\"pos_vel_plateau\",\"observation_s\":" << Obs::duration
          << ",\"observation_range_rad\":" << Obs::range
          << ",\"observation_speed_rad_s\":" << Obs::speed << ",\"max_gap_s\":" << Obs::gap;
    }
    if (measured || g.mode == gravity_identification::kManagedMeasured) {
      using gravity_identification::Sampling;
      if (measured) {out << ",\"sampling_policy\":\"measured_j123\"";}
      const gravity_identification::PoseError error{{}, {}, g.tolerance,
        measured ? Sampling::MeasuredJ123 : Sampling::RelaxJ13};
      out << ",\"tolerance_by_joint_rad\":" << vector_json(error.limits());
    }
  } else if (row.kind == Kind::End) {
    out << ",\"kind\":\"end\",\"outcome\":" << quote(row.name.data())
        << ",\"message\":" << quote(row.message.data()) << ",\"dropped\":" << row.dropped
        << ",\"record_queue_peak\":" << row.record_peak
        << ",\"command_queue_peak\":" << row.command_peak;
  } else {
    out << ",\"pose\":" << (row.pose ? std::to_string(row.pose) : "null")
        << ",\"target\":" << (row.pose ? vector_json(row.target) : "null");
    if (row.kind == Kind::State) {
      const auto & r = row.sample;
      const auto ns = r.source_ns > 0 ? r.source_ns : r.stamp > 0 && r.stamp < 9.e9 ? std::llround(r.stamp * 1.e9) : 0;
      out << ",\"kind\":\"state\",\"phase\":\"" << phase_name(row.phase)
          << "\",\"source_ns\":" << stamp(ns) << ",\"q\":" << vector_json(r.position)
          << ",\"dq\":" << vector_json(r.velocity) << ",\"effort\":" << vector_json(r.measured)
          << ",\"gravity\":" << vector_json(r.model)
          << ",\"cycle\":" << r.cycle << ",\"gripper\":"
          << (std::isfinite(r.gripper) ? std::to_string(r.gripper) : "null");
      if (row.sweep.origin_ns > 0) {
        out << ",\"sweep_origin_ns\":" << stamp(row.sweep.origin_ns)
            << ",\"sweep_band\":" << row.sweep.band
            << ",\"target_speed_rad_s\":" << row.sweep.target_speed;
      }
    } else {
      out << ",\"kind\":\"event\",\"event\":" << quote(row.name.data())
          << ",\"message\":" << quote(row.message.data());
    }
  }
  return out.str() + "}\n";
}

// Files are private and never replaced. A crash or write error leaves only an
// explicitly incomplete .part file. No I/O on the hardware or action threads.
class File
{
public:
  explicit File(int directory) : directory_(directory) {}
  ~File() {abandon();}
  void abandon()
  {
    if (fd_ >= 0) {::close(fd_); fd_ = -1;}
  }
  void open(const Goal & goal)
  {
    abandon();
    name_ = trace_id(goal.uuid) + ".jsonl";
    // The 24-pose wide run can exceed 128 MiB at 250 Hz. Keep the
    // original cap for short runs and allocate no memory proportional to it.
    max_bytes_ = (goal.count == 24 ? 256U : 128U) * 1024 * 1024;
    part_ = name_ + ".part";
    bytes_ = 0;
    fd_ = ::openat(directory_, part_.c_str(), O_CREAT | O_EXCL | O_WRONLY | O_NOFOLLOW | O_CLOEXEC, 0600);
    if (fd_ < 0) {throw std::runtime_error("create trace");}
  }
  void write(const std::string & line)
  {
    if (fd_ < 0) {return;}
    bytes_ += line.size();
    if (bytes_ > max_bytes_ ||
      ::write(fd_, line.data(), line.size()) != static_cast<ssize_t>(line.size()))
    {
      throw std::runtime_error("trace size limit or write failure");
    }
  }
  void finish()
  {
    if (fd_ < 0) {return;}
    const int fd = fd_;
    fd_ = -1;
    if (::close(fd) || ::linkat(directory_, part_.c_str(), directory_, name_.c_str(), 0)) {
      throw std::runtime_error("trace close or publish");
    }
    ::unlinkat(directory_, part_.c_str(), 0);
  }
private:
  int directory_, fd_{-1};
  size_t bytes_{0}, max_bytes_{0};
  std::string name_, part_;
};
}  // namespace

uint64_t active_goal() noexcept {return active.load(std::memory_order_acquire);}

void published(uint64_t token, const Command & command) noexcept
{
  if (!token) {return;}
  if (posting.test_and_set(std::memory_order_acquire)) {
    losses.fetch_add(1, std::memory_order_relaxed);
    return;
  }
  if (token == active_goal() && !commands.push({token, now_ns(), command})) {
    losses.fetch_add(1, std::memory_order_relaxed);
  }
  posting.clear(std::memory_order_release);
}

struct Recorder::Impl
{
  std::string hash;
  int directory;
  Queue<Row, 512> rows;
  uint64_t token{};
  std::atomic<uint64_t> opened{0}, completed{0};
  uint64_t finished_token{};
  std::atomic<bool> failed{false};
  double last_stamp{-1};
  std::atomic<bool> stopping{false};
  std::thread writer;

  Impl(const char * path, const std::string & model)
  : hash(fingerprint(model)), directory(::open(path, O_RDONLY | O_DIRECTORY | O_NOFOLLOW | O_CLOEXEC))
  {
    if (directory < 0) {throw std::runtime_error("open trace directory");}
    try {
      writer = std::thread([this] {run();});
    } catch (...) {
      ::close(directory);
      throw;
    }
  }
  ~Impl()
  {
    active.store(0, std::memory_order_release);
    stopping.store(true, std::memory_order_release);
    writer.join();
    ::close(directory);
  }

  bool emit(Row & row) noexcept
  {
    row.token = token;
    // Snapshot the command producer cursor for each controller row. This lets
    // the writer drain commands up to the end marker even across rapid goals.
    row.through = commands.written();
    if (rows.push(row)) {return true;}
    losses.fetch_add(1, std::memory_order_relaxed);
    return false;
  }

  void run() noexcept
  {
    File file(directory);
    while (!stopping.load(std::memory_order_acquire) || rows.consumed() != rows.written()) {
      Row row{};
      if (!rows.pop(row)) {
        std::this_thread::sleep_for(std::chrono::milliseconds(5));
        continue;
      }
      try {
        if (row.kind == Kind::Start) {file.open(row.goal);}
        Publication p;
        while (commands.consumed() != row.through && commands.pop(p)) {
          if (p.token == row.token) {file.write(serialize(p));}
        }
        file.write(serialize(row, hash));
        if (row.kind == Kind::Start) {opened.store(row.token);}
        if (row.kind == Kind::End) {file.finish(); completed.store(row.token);}
      } catch (...) {
        file.abandon();
        failed.store(true);
        std::fprintf(stderr, "[gravity trace] file incomplete, check directory, size and free space\n");
      }
    }
  }

  void annotate(Row & row, const char * name, const char * message) noexcept
  {
    if (std::strlen(name) < row.name.size() && std::strlen(message) < row.message.size()) {
      std::strcpy(row.name.data(), name);
      std::strcpy(row.message.data(), message);
    } else {
      losses.fetch_add(1, std::memory_order_relaxed);
      std::strcpy(row.name.data(), "oversize");
    }
  }
};

Recorder::Recorder(const char * path, const std::string & model)
: impl_(std::make_unique<Impl>(path, model)) {}

std::unique_ptr<Recorder> Recorder::from_environment(const std::string & model) noexcept
{
  const char * path = std::getenv("REBOTARM_DYNAMICS_TRACE_DIR");
  if (!path || !*path) {return nullptr;}
  if (*path != '/' || owner.test_and_set(std::memory_order_acquire)) {
    std::fprintf(stderr, "[gravity trace] requires absolute directory and one controller\n");
    return nullptr;
  }
  try {
    return std::unique_ptr<Recorder>(new Recorder(path, model));
  } catch (...) {
    owner.clear(std::memory_order_release);
    std::fprintf(stderr, "[gravity trace] disabled: cannot initialize recorder\n");
    return nullptr;
  }
}

std::unique_ptr<Recorder> Recorder::for_task(const std::string & model)
{
  const auto * configured = std::getenv("REBOTARM_DYNAMICS_TRACE_DIR");
  if (configured && *configured) {return from_environment(model);}
  const auto * home = std::getenv("HOME");
  if (!home || home[0] != '/') {return nullptr;}
  const auto dir = std::filesystem::path(home) / ".ros/rebotarm/identification";
  std::filesystem::create_directories(dir);
  if (owner.test_and_set(std::memory_order_acquire)) {return nullptr;}
  try {
    return std::unique_ptr<Recorder>(new Recorder(dir.c_str(), model));
  } catch (...) {
    owner.clear(std::memory_order_release);
    throw;
  }
}

bool Recorder::started() const noexcept
{
  return impl_->token && impl_->opened.load() == impl_->token && intact();
}

bool Recorder::flushed() const noexcept
{
  return impl_->finished_token && impl_->completed.load() == impl_->finished_token && intact();
}

Recorder::~Recorder()
{
  impl_.reset();
  owner.clear(std::memory_order_release);
}

void Recorder::start(const Goal & goal) noexcept
{
  Row row{Kind::Start};
  row.goal = goal;
  impl_->token = ++next_token;
  impl_->finished_token = 0;
  impl_->failed.store(false);
  impl_->last_stamp = -1;
  losses.store(0, std::memory_order_relaxed);
  commands.reset_peak();
  impl_->rows.reset_peak();
  if (impl_->emit(row)) {active.store(impl_->token, std::memory_order_release);}
  else {impl_->token = 0;}
}

void Recorder::state(
  const Reading & r, uint8_t phase, size_t pose, const ArmValues * target,
  SweepFrame sweep) noexcept
{
  if (!impl_->token || r.stamp == impl_->last_stamp) {return;}
  impl_->last_stamp = r.stamp;
  Row row{Kind::State};
  row.phase = phase;
  row.sample = r;
  row.sweep = sweep;
  if (target) {row.pose = pose + 1; row.target = *target;}
  impl_->emit(row);
}

void Recorder::event(const char * name, size_t pose, const ArmValues * target, const char * message) noexcept
{
  if (!impl_->token) {return;}
  Row row{Kind::Event};
  if (target) {row.pose = pose + 1; row.target = *target;}
  impl_->annotate(row, name, message);
  impl_->emit(row);
}

bool Recorder::intact() const noexcept
{
  return !impl_->failed.load() && !losses.load();
}

void Recorder::finish(const char * outcome, const char * message) noexcept
{
  if (!impl_->token) {return;}
  active.store(0, std::memory_order_release);
  // Never wait on a racing publisher. Mark the file as lossy in that case.
  if (posting.test_and_set(std::memory_order_acquire)) {losses.fetch_add(1);}
  else {posting.clear(std::memory_order_release);}
  Row row{Kind::End};
  impl_->annotate(row, outcome, message);
  row.dropped = losses.load(std::memory_order_relaxed);
  row.record_peak = impl_->rows.peak();
  row.command_peak = commands.peak();
  impl_->finished_token = impl_->token;
  impl_->emit(row);
  impl_->token = 0;
}
}  // namespace microros_stm32h723_bridge::gravity_trace
