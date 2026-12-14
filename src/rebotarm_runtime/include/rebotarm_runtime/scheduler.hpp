#pragma once

#include <sqlite3.h>
#include <algorithm>
#include <chrono>
#include <memory>
#include <optional>
#include <stdexcept>
#include <string>
#include <utility>

namespace rebotarm_runtime {
using Clock = std::chrono::steady_clock;
using Time = Clock::time_point;

struct Request {
  std::string id, kind, plan, confirmation, session;
  uint64_t generation{}, sequence{}, object{};
};
struct State {
  std::string id, kind, plan, phase{"idle"}, stage, message;
  bool supervised{};
  uint64_t revision{};
  bool terminal() const {
    return phase == "succeeded" || phase == "failed" || phase == "canceled";
  }
  bool busy() const { return !id.empty() && !terminal(); }
};

inline bool identifier(const std::string &s, size_t limit = 64) {
  return !s.empty() && s.size() <= limit &&
    s.find_first_not_of("0123456789abcdefghijklmnopqrstuvwxyzABCDEFGHIJKLMNOPQRSTUVWXYZ-") ==
        std::string::npos;
}

// One append-only log is also the idempotency index. The acceptance row commits
// before dispatch. An interrupted call cannot be confused with a rejected goal.
class Journal {
 public:
  explicit Journal(const std::string &path) {
    sqlite3 *raw = nullptr;
    int rc = sqlite3_open_v2(path.c_str(), &raw, SQLITE_OPEN_READWRITE | SQLITE_OPEN_CREATE |
                            SQLITE_OPEN_FULLMUTEX, nullptr);
    db_.reset(raw);
    if (rc != SQLITE_OK) throw std::runtime_error("Cannot open Runtime journal");
    exec("PRAGMA synchronous=FULL");
    exec("CREATE TABLE IF NOT EXISTS events (rev INTEGER PRIMARY KEY AUTOINCREMENT,"
         "id TEXT NOT NULL,kind TEXT NOT NULL,plan TEXT NOT NULL,phase TEXT NOT NULL,"
         "stage TEXT NOT NULL,message TEXT NOT NULL,supervised INTEGER NOT NULL,"
         "created TEXT NOT NULL DEFAULT(strftime('%Y-%m-%dT%H:%M:%fZ','now')))");
    exec("CREATE INDEX IF NOT EXISTS history ON events(id,rev)");
    exec("CREATE UNIQUE INDEX IF NOT EXISTS once_per_command ON events(id) WHERE phase='accepted'");
  }

  std::optional<State> lookup(const std::string &id) const {
    std::string q = "SELECT id,kind,plan,phase,stage,message,supervised,rev FROM events ";
    if (!id.empty()) q += "WHERE id=? ";
    auto stmt = prepare(q + "ORDER BY rev DESC LIMIT 1");
    if (!id.empty()) bind(stmt.get(), 1, id);
    const int rc = sqlite3_step(stmt.get());
    if (rc == SQLITE_DONE) return {};
    if (rc != SQLITE_ROW) fail();
    auto get = [&](int n) {
      const auto *data = sqlite3_column_text(stmt.get(), n);
      if (!data) throw std::runtime_error("Invalid journal row");
      return std::string(reinterpret_cast<const char *>(data));
    };
    return State{get(0), get(1), get(2), get(3), get(4), get(5),
      sqlite3_column_int(stmt.get(), 6) != 0,
      static_cast<uint64_t>(sqlite3_column_int64(stmt.get(), 7))};
  }

  void append(State &s) {
    auto stmt = prepare("INSERT INTO events(id,kind,plan,phase,stage,message,supervised)"
                        " VALUES(?,?,?,?,?,?,?)");
    int i = 1;
    for (auto *field : {&s.id, &s.kind, &s.plan, &s.phase, &s.stage, &s.message})
      bind(stmt.get(), i++, *field);
    if (sqlite3_bind_int(stmt.get(), i, s.supervised) != SQLITE_OK ||
        sqlite3_step(stmt.get()) != SQLITE_DONE) fail();
    s.revision = static_cast<uint64_t>(sqlite3_last_insert_rowid(db_.get()));
  }

 private:
  std::unique_ptr<sqlite3, decltype(&sqlite3_close)> db_{nullptr, sqlite3_close};
  using Statement = std::unique_ptr<sqlite3_stmt, decltype(&sqlite3_finalize)>;
  [[noreturn]] void fail() const { throw std::runtime_error(sqlite3_errmsg(db_.get())); }
  void exec(const char *sql) {
    if (sqlite3_exec(db_.get(), sql, nullptr, nullptr, nullptr) != SQLITE_OK) fail();
  }
  Statement prepare(const std::string &sql) const {
    sqlite3_stmt *stmt = nullptr;
    if (sqlite3_prepare_v2(db_.get(), sql.c_str(), -1, &stmt, nullptr) != SQLITE_OK) fail();
    return Statement(stmt, sqlite3_finalize);
  }
  void bind(sqlite3_stmt *s, int idx, const std::string &text) const {
    if (sqlite3_bind_text(s, idx, text.c_str(), static_cast<int>(text.size()), SQLITE_TRANSIENT)
        != SQLITE_OK) fail();
  }
};

// Calls are serialized by the Runtime executor. Worker callbacks enqueue evidence
// only. An observation, journal read or process restart never renews a lease.
class Scheduler {
 public:
  explicit Scheduler(const std::string &file) : log_(file) {
    current_ = log_.lookup("").value_or(State{});
    if (current_.busy() && current_.phase != "uncertain") {
      if (current_.kind == "inspect") record("failed", "interrupted", "观测因进程退出中断");
      else record("uncertain", "recovery", "进程退出前没有终态证据，禁止重放");
    }
  }
  const State &state() const { return current_; }
  std::optional<State> lookup(const std::string &id) const {
    if (id.empty() || id == current_.id) return current_;
    return log_.lookup(id);
  }

  static void validate(const Request &r, const std::string &profile) {
    if (!identifier(r.id, 60) || (!r.session.empty() && !identifier(r.session)))
      throw std::invalid_argument("无效的操作编号或会话");
    const bool pick = r.kind == "pick";
    if (pick != (r.generation && r.sequence && r.object) ||
        (!pick && (r.generation || r.sequence || r.object)))
      throw std::invalid_argument("抓取必须指定同帧目标的代次、序号和编号");
    if (r.kind == "group" || r.kind == "calibrate") {
      if (!identifier(r.plan)) throw std::invalid_argument("请选择已安装的任务配置");
    } else if (!r.plan.empty()) throw std::invalid_argument("该任务不接受配置名称");
    if (r.kind == "inspect") return;
    if (r.confirmation != "ARMED") throw std::invalid_argument("缺少运动安全确认");
    if ((pick || r.kind == "group") && profile == "motion") return;
    if (r.kind == "calibrate" && profile == "calibration" && r.session.empty()) return;
    throw std::invalid_argument("运行配置未授权此类任务");
  }
  void start(const Request &r, const std::string &profile, Time now) {
    validate(r, profile);
    if (current_.busy()) throw std::runtime_error("已有任务或停止结果尚未核实");
    if (log_.lookup(r.id)) throw std::runtime_error("操作编号已使用，请按编号查询结果");
    State next{r.id, r.kind, r.plan, "accepted", "admission", "已受理", !r.session.empty()};
    log_.append(next);
    current_ = std::move(next);
    owner_ = r.session;
    last_touch_ = now;
  }
  bool owns(const std::string &id, const std::string &session) const {
    return current_.busy() && current_.id == id && current_.phase != "uncertain" &&
        owner_ == session;
  }
  bool expired(Time now) const {
    return current_.supervised && current_.busy() && current_.phase != "uncertain" &&
           now - last_touch_ >= std::chrono::seconds(3);
  }
  bool heartbeat(const std::string &id, const std::string &session, Time now) {
    if (session.empty() || !owns(id, session) || expired(now) || current_.phase == "stopping")
      return false;
    last_touch_ = now;
    return true;
  }
  bool stop(const std::string &id, const std::string &reason) {
    if (!current_.busy() || id != current_.id || current_.phase == "stopping" ||
        current_.phase == "uncertain") return false;
    record("stopping", "cancel_requested", reason);
    return true;
  }

  // Only execution adapters with evidence of a terminal state may release ownership.
  bool update(const std::string &id, std::string phase, const std::string &stage,
              const std::string &message, bool terminal) {
    if (!current_.busy() || id != current_.id || current_.phase == "uncertain") return false;
    if (terminal) {
      if (phase != "succeeded" && phase != "failed" && phase != "canceled") return false;
    } else {
      if (phase != "stopping" && phase != "running" && phase != "paused") return false;
      if (current_.phase == "stopping" && phase != "stopping") return false;
    }
    if (current_.phase == phase && current_.stage == stage && current_.message == message) return false;
    record(phase, stage, message);
    return true;
  }
  bool resolve(const std::string &id, bool verified_disabled) {
    if (id != current_.id || !verified_disabled || current_.phase != "uncertain") return false;
    record("failed", "verified_disabled", "已核实执行器退出和关闭输出，原任务未恢复");
    return true;
  }

 private:
  void record(const std::string &phase, const std::string &stage, const std::string &message) {
    State next = current_;
    next.phase = phase;
    next.stage = stage;
    next.message = message;
    log_.append(next);
    current_ = std::move(next);
  }
  Journal log_;
  State current_;
  std::string owner_;
  Time last_touch_{};
};
}  // namespace rebotarm_runtime
