#ifndef MICROROS_STM32H723_BRIDGE__CONTROL_TIMING_HPP_
#define MICROROS_STM32H723_BRIDGE__CONTROL_TIMING_HPP_

#include <algorithm>
#include <array>
#include <atomic>
#include <chrono>
#include <cstdint>
#include <sstream>
#include <string>

namespace microros_stm32h723_bridge
{
// Each series has one writer. Readers take a rolling snapshot without
// acquiring a control lock. Only the diagnostic service formats strings.
class ControlTiming
{
public:
  using Clock = std::chrono::steady_clock;
  using Time = Clock::time_point;
  enum Metric {
    Read, ReadLock, UpdateWindow, Write, PublishLock, Publish, FeedbackCallback,
    FeedbackLock, FeedbackAge, ReadPeriod, PublishPeriod, Count
  };
  struct Summary
  {
    uint64_t count{}, p50{}, p95{}, p99{}, max{};
  };

  void observe(Metric metric, Time start, Time end) noexcept
  {
    if (end < start) {return;}
    const auto us = static_cast<uint64_t>(
      std::chrono::ceil<std::chrono::microseconds>(end - start).count());
    auto & series = series_[metric];
    const auto index = std::lower_bound(bounds_.begin(), bounds_.end(), us) - bounds_.begin();
    if (us > series.max.load(std::memory_order_relaxed)) {
      series.max.store(us, std::memory_order_relaxed);
    }
    series.bins[index].fetch_add(1, std::memory_order_release);
  }

  Summary summary(Metric metric) const noexcept
  {
    const auto & series = series_[metric];
    Summary out;
    std::array<uint64_t, bounds_.size() + 1> totals{};
    for (size_t i = 0; i < totals.size(); ++i) {
      out.count += series.bins[i].load(std::memory_order_acquire);
      totals[i] = out.count;
    }
    out.max = series.max.load(std::memory_order_relaxed);
    auto percentile = [&](uint64_t p) -> uint64_t {
        if (!out.count) {return 0;}
        const auto rank = (p * out.count + 99) / 100;
        const size_t i = std::lower_bound(totals.begin(), totals.end(), rank) - totals.begin();
        return i < bounds_.size() ? std::min(bounds_[i], out.max) : out.max;
      };
    out.p50 = percentile(50);
    out.p95 = percentile(95);
    out.p99 = percentile(99);
    return out;
  }

  // Lifecycle callbacks request a reset. Only the synchronous control thread
  // touches the interval anchors so inactive time never becomes a period.
  void activated() noexcept {reset_.store(true);}

  class Scope
  {
  public:
    Scope(ControlTiming * owner, Metric metric) noexcept
    : owner_(owner), metric_(metric)
    {
      if (!owner_) {return;}
      start_ = Clock::now();
      if (metric == Read) {
        if (owner_->reset_.exchange(false)) {
          owner_->last_read_ = owner_->last_publish_ = owner_->read_end_ = {};
        }
        owner_->period(ReadPeriod, owner_->last_read_, start_);
      } else if (metric == Write && owner_->read_end_ != Time{}) {
        owner_->observe(UpdateWindow, owner_->read_end_, start_);
        owner_->read_end_ = {};
      }
    }
    Scope(const Scope &) = delete;
    Scope & operator=(const Scope &) = delete;
    void finish() noexcept
    {
      if (!owner_) {return;}
      const auto end = Clock::now();
      owner_->observe(metric_, start_, end);
      if (metric_ == Read) {owner_->read_end_ = end;}
      owner_ = nullptr;
    }
    ~Scope() {finish();}
  private:
    ControlTiming * owner_;
    Metric metric_;
    Time start_{};
  };

  template<class Send>
  static void publish(ControlTiming * owner, uint32_t sequence, Send && send)
  {
    if (!owner) {send(); return;}
    const auto start = Clock::now();
    send();
    owner->observe(Publish, start, Clock::now());
    owner->period(PublishPeriod, owner->last_publish_, start);
    owner->version_.fetch_add(1);
    owner->sequence_.store(sequence);
    owner->sent_us_.store(std::chrono::duration_cast<std::chrono::microseconds>(
        start.time_since_epoch()).count());
    owner->version_.fetch_add(1);
  }

  std::string json() const
  {
    static constexpr const char * names[Count] = {
      "read", "read_lock", "update_window", "write", "publish_lock", "publish",
      "feedback_callback", "feedback_lock", "feedback_age", "read_period", "publish_period"};
    std::ostringstream out;
    out << "{\"clock\":\"steady\",\"unit\":\"us\"";
    const auto version = version_.load();
    const auto sequence = sequence_.load();
    const auto sent = sent_us_.load();
    if (!(version & 1) && version == version_.load() && sent != 0) {
      out << ",\"last_sequence\":" << sequence << ",\"last_publish_us\":" << sent;
    }
    for (size_t i = 0; i < Count; ++i) {
      const auto s = summary(static_cast<Metric>(i));
      out << ",\"" << names[i] << "\":{\"count\":" << s.count << ",\"p50\":" << s.p50
          << ",\"p95\":" << s.p95 << ",\"p99\":" << s.p99 << ",\"max\":" << s.max << "}";
    }
    return out.str() + "}";
  }

private:
  static_assert(std::atomic<uint64_t>::is_always_lock_free);
  static constexpr std::array<uint64_t, 48> bounds_ = {{
    0, 1, 2, 3, 4, 5, 6, 8, 10, 12, 16, 20, 25, 32, 40, 50, 64, 80, 100, 125, 160,
    200, 250, 320, 400, 500, 640, 800, 1000, 1500, 2000, 2500, 3000, 3500,
    4000, 4250, 4500, 5000, 5250, 5500, 6000, 8000, 10000, 10500, 11000, 15000, 20000, 50000}};
  struct Series
  {
    std::array<std::atomic<uint64_t>, bounds_.size() + 1> bins{};
    std::atomic<uint64_t> max{0};
  };
  void period(Metric metric, Time & anchor, Time now) noexcept
  {
    if (anchor != Time{}) {observe(metric, anchor, now);}
    anchor = now;
  }
  std::array<Series, Count> series_{};
  std::atomic<bool> reset_{false};
  Time last_read_{}, last_publish_{}, read_end_{};
  std::atomic<uint64_t> version_{0}, sent_us_{0};
  std::atomic<uint32_t> sequence_{0};
};
}  // namespace microros_stm32h723_bridge
#endif
