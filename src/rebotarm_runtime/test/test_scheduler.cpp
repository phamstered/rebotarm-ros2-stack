#include "rebotarm_runtime/evidence.hpp"
#include <rebotarm_interfaces/authority.hpp>
#include <cassert>
#include <chrono>
#include <filesystem>
#include <iostream>
using namespace rebotarm_runtime;
using namespace std::chrono_literals;
template <typename Fn> void rejects(Fn fn) {
  bool failed = false;
  try { fn(); } catch (const std::exception &) { failed = true; }
  assert(failed);
}
int main() {
  char path[] = "/tmp/runtime-test-XXXXXX";
  assert(mkdtemp(path));
  setenv("HOME", path, 1);
  using Lock = rebotarm_interfaces::Authority;
  {
    Lock legacy(123, false);
    Lock second(123, false);
    rejects([] { Lock conflicting(123, true); });
  }
  {
    Lock runtime(123, true);
    runtime.mark("current");
    rejects([&] { runtime.mark("duplicate"); });
    rejects([&] { runtime.clear("unrelated"); });
    rejects([] { Lock legacy(123, false); });
  }
  {
    Lock runtime(123, true);
    assert(runtime.unresolved());
    assert(runtime.matches("current"));
    runtime.clear("current");
    assert(!runtime.unresolved());
  }
  const auto file = std::string(path) + "/db";
  const Time now = Clock::now();
  Request remote{"job-A","group","test","ARMED","session-1"};
  Request local{"job-B","pick","","ARMED","",4,10,3};
  {
    Scheduler s(file);
    assert(!s.state().busy());
    rejects([&] { s.start(remote, "observe", now); });
    for (const auto &wrong : {Request{"a","group","../../file","ARMED",""},
                              Request{"a","pick","","ARMED","",4,10,0},
                              Request{"a","group","ok","",""},
                              Request{"a","unknown","","ARMED",""}})
      rejects([&] { s.start(wrong, "motion", now); });
    s.start(remote, "motion", now);
    assert(!s.heartbeat("job-A","session-2", now+1s));
    assert(s.heartbeat("job-A","session-1", now+2s));
    assert(!s.expired(now+4999ms));
    assert(s.lookup("")->busy());
    assert(s.expired(now+5s) && !s.heartbeat("job-A","session-1", now+5s));
    rejects([&] { s.start(local, "motion", now); });
    assert(!s.stop("job-B", "wrong"));
    assert(s.stop("job-A","lease"));
    assert(!s.update("job-A","running","motion","late",false));
    assert(!s.update("job-A","failed","unknown","no evidence",false));
    assert(s.state().busy());
    assert(s.update("job-A","canceled","idle","verified",true));
    rejects([&] { s.start(remote, "motion", now); });
    s.start(local, "motion", now);
    assert(!s.expired(now+48h));
    assert(!s.update("job-A","failed","old","late",true));
  }
  {
    Scheduler s(file);
    assert(s.lookup("job-A")->terminal());
    assert(s.state().phase == "uncertain" && s.state().busy());
    rejects([&]{ s.start({"new","inspect","","",""}, "observe", now); });
    assert(!s.resolve("job-B", false) && !s.resolve("job-A", true));
    assert(s.resolve("job-B", true));
    rejects([&] { s.start(local,"motion",now); });
    s.start({"observe-id","inspect","","",""}, "observe", now);
  }
  Scheduler recovered(file);
  assert(recovered.state().phase == "failed" && !recovered.state().busy());
  struct Stamp { int32_t sec; uint32_t nanosec; };
  assert(source_ns(Stamp{3, 5}) == 3000000005LL);
  assert(source_ns(Stamp{-1, 999999999}) == 0);
  assert(source_ns(Stamp{2, 1000000000}) == 0);
  Proof proof;
  for (int i=1; i<=3; ++i) proof.observe(true, i, i, now);
  assert(proof.ready(now,3) && !proof.ready(now+500ms,3));
  assert(!proof.ready(now,500000003));
  proof.observe(true,3,4,now);
  assert(!proof.ready(now,4));
  proof.observe(true,4,600000000,now);
  assert(proof.count == 0);
  // A late good sample must not erase a newer indication of motion.
  proof.observe(false,1000,1000,now);
  for (int i=900; i<=903; ++i) proof.observe(true,i,1001,now);
  assert(proof.count == 0 && proof.stamp == 1000);
  proof.reset(2000);  // Worker exit, before delivery of queued status.
  for (int i=1001; i<=1003; ++i) proof.observe(true,i,2000,now);
  assert(proof.count == 0);
  proof.observe(true,50002001,2000,now);
  assert(proof.count == 0 && proof.stamp == 2000);
  for (int i=2001; i<=2003; ++i) proof.observe(true,i,i,now);
  assert(proof.ready(now,2003));
  proof.observe(true,2004,2004,now+500ms);
  assert(!proof.ready(now+500ms,2004));
  std::filesystem::remove_all(path);
  std::cout << "scheduler, leases, authority and restart evidence passed\n";
}
