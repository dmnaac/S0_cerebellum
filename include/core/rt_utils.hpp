#pragma once

#include <chrono>
#include <cstdint>
#include <string>

namespace cerebellum {
namespace core {

// Prefault thread stack, optionally lock process memory (mlockall), set SCHED_FIFO
// real-time priority, and optionally pin the calling thread to a specific CPU core
// (e.g., RK3588 Cortex-A76 cores 4..7). Non-fatal if CAP_SYS_NICE is absent (logs warning).
bool configureRealtimeThread(const std::string& name,
                             int priority,
                             int cpu_core = -1,
                             bool lock_memory = true);

// Deterministic periodic timer backed by Linux timerfd (CLOCK_MONOTONIC) with
// runtime & period jitter statistics and overrun tracking.
class RealtimeLoopTimer {
public:
    explicit RealtimeLoopTimer(double frequency_hz, std::string name = "loop");
    ~RealtimeLoopTimer();

    RealtimeLoopTimer(const RealtimeLoopTimer&) = delete;
    RealtimeLoopTimer& operator=(const RealtimeLoopTimer&) = delete;

    // Call at the beginning of each iteration to measure execution time.
    void beginIteration();

    // Call at the end of each iteration; sleeps until next period boundary.
    // Returns number of missed periods (0 = on time).
    uint64_t endIterationAndWait();

    double lastRuntimeUs() const { return last_runtime_us_; }
    double maxRuntimeUs() const { return max_runtime_us_; }
    double periodUs() const { return period_us_; }
    uint64_t overrunCount() const { return overrun_count_; }
    void resetStats();

private:
    std::string name_;
    double period_us_ = 1000.0;
    int timer_fd_ = -1;
    std::chrono::steady_clock::time_point iter_start_;
    std::chrono::steady_clock::time_point next_wakeup_;
    double last_runtime_us_ = 0.0;
    double max_runtime_us_ = 0.0;
    uint64_t overrun_count_ = 0;
};

} // namespace core
} // namespace cerebellum
