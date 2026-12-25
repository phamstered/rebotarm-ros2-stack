#include <cassert>
#include <chrono>
#include <string>

#include "microros_stm32h723_bridge/control_timing.hpp"

int main()
{
  using namespace std::chrono_literals;
  using T = microros_stm32h723_bridge::ControlTiming;
  T t;
  const T::Time origin{};
  assert(t.summary(T::Publish).count == 0);
  for (int i = 0; i < 100; ++i) {
    t.observe(T::FeedbackAge, origin,
      origin + (i < 50 ? 1us : i < 95 ? 29us : i < 99 ? 4200us : 150ms));
  }
  t.observe(T::FeedbackAge, origin + 1us, origin);
  const auto age = t.summary(T::FeedbackAge);
  assert(age.count == 100 && age.p50 == 1 && age.p95 == 32 &&
    age.p99 == 4250 && age.max == 150000);
  int sends = 0;
  T::publish(nullptr, 1, [&] {++sends;});
  for (int i = 0; i < 4; ++i) {
    if (i == 2) {t.activated();}
    {T::Scope read(&t, T::Read);}
    T::Scope write(&t, T::Write);
    T::publish(&t, i + 1, [&] {++sends;});
    write.finish();
  }
  assert(sends == 5 && t.summary(T::Publish).count == 4 && t.summary(T::Write).count == 4);
  assert(t.summary(T::ReadPeriod).count == 2 && t.summary(T::PublishPeriod).count == 2);
  assert(t.summary(T::UpdateWindow).count == 4);
  assert(t.json().find("\"last_sequence\":4,") != std::string::npos);
}
