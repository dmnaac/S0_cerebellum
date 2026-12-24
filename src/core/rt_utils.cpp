#include "core/rt_utils.hpp"

#include <algorithm>
#include <cerrno>
#include <cstring>
#include <iostream>
#include <thread>

#ifdef __linux__
#include <pthread.h>
#include <sched.h>
#include <sys/mman.h>
#include <sys/timerfd.h>
#include <unistd.h>
#endif

namespace cerebellum {
namespace core {

namespace {

void prefaultStack() {
    constexpr std::size_t kStackPrefaultBytes = 64 * 1024;
    volatile unsigned char dummy[kStackPrefaultBytes];
    std::memset(const_cast<unsigned char*>(dummy), 0, sizeof(dummy));
}

} // namespace

bool configureRealtimeThread(const std::string& name,
                             int priority,
                             int cpu_core,
                             bool lock_memory) {
    prefaultStack();
    bool ok = true;

#ifdef __linux__
    if (lock_memory) {
        if (mlockall(MCL_CURRENT | MCL_FUTURE) != 0) {
            std::cerr << "[" << name << "] mlockall failed (" << std::strerror(errno)
                      << "); continuing without memory lock" << std::endl;
            ok = false;
        }
    }

    if (cpu_core >= 0) {
        cpu_set_t cpuset;
        CPU_ZERO(&cpuset);
        CPU_SET(cpu_core, &cpuset);
        const int rc = pthread_setaffinity_np(pthread_self(), sizeof(cpu_set_t), &cpuset);
        if (rc != 0) {
            std::cerr << "[" << name << "] CPU affinity to core " << cpu_core
                      << " failed (" << std::strerror(rc) << ")" << std::endl;
            ok = false;
        }
    }

    if (priority > 0) {
        const int max_prio = sched_get_priority_max(SCHED_FIFO);
        const int min_prio = sched_get_priority_min(SCHED_FIFO);
        sched_param param{};
        param.sched_priority = std::clamp(priority, min_prio, max_prio);
        const int rc = pthread_setschedparam(pthread_self(), SCHED_FIFO, &param);
        if (rc != 0) {
            std::cerr << "[" << name << "] SCHED_FIFO priority " << param.sched_priority
                      << " failed (" << std::strerror(rc)
                      << "); run with CAP_SYS_NICE for hard RT" << std::endl;
            ok = false;
        }
    }
#else
    (void)name;
    (void)priority;
    (void)cpu_core;
    (void)lock_memory;
#endif

    return ok;
}

RealtimeLoopTimer::RealtimeLoopTimer(double frequency_hz, std::string name)
    : name_(std::move(name)),
      period_us_(frequency_hz > 0.0 ? (1e6 / frequency_hz) : 1000.0) {
#ifdef __linux__
    timer_fd_ = timerfd_create(CLOCK_MONOTONIC, TFD_CLOEXEC);
    if (timer_fd_ >= 0) {
        const int64_t period_ns = static_cast<int64_t>(period_us_ * 1000.0);
        itimerspec spec{};
        spec.it_value.tv_sec = period_ns / 1000000000LL;
        spec.it_value.tv_nsec = period_ns % 1000000000LL;
        spec.it_interval = spec.it_value;
        if (timerfd_settime(timer_fd_, 0, &spec, nullptr) != 0) {
            close(timer_fd_);
            timer_fd_ = -1;
        }
    }
#endif
    next_wakeup_ = std::chrono::steady_clock::now() +
                   std::chrono::microseconds(static_cast<int64_t>(period_us_));
}

RealtimeLoopTimer::~RealtimeLoopTimer() {
#ifdef __linux__
    if (timer_fd_ >= 0) {
        close(timer_fd_);
        timer_fd_ = -1;
    }
#endif
}

void RealtimeLoopTimer::beginIteration() {
    iter_start_ = std::chrono::steady_clock::now();
}

uint64_t RealtimeLoopTimer::endIterationAndWait() {
    const auto now = std::chrono::steady_clock::now();
    last_runtime_us_ = std::chrono::duration<double, std::micro>(now - iter_start_).count();
    max_runtime_us_ = std::max(max_runtime_us_, last_runtime_us_);

    uint64_t missed = 0;
#ifdef __linux__
    if (timer_fd_ >= 0) {
        uint64_t expirations = 0;
        const ssize_t n = read(timer_fd_, &expirations, sizeof(expirations));
        if (n == static_cast<ssize_t>(sizeof(expirations)) && expirations > 1) {
            missed = expirations - 1;
            overrun_count_ += missed;
        }
        return missed;
    }
#endif

    const auto period = std::chrono::microseconds(static_cast<int64_t>(period_us_));
    if (now > next_wakeup_) {
        missed = 1;
        overrun_count_ += 1;
        next_wakeup_ = now + period;
    } else {
        std::this_thread::sleep_until(next_wakeup_);
        next_wakeup_ += period;
    }
    return missed;
}

void RealtimeLoopTimer::resetStats() {
    last_runtime_us_ = 0.0;
    max_runtime_us_ = 0.0;
    overrun_count_ = 0;
}

} // namespace core
} // namespace cerebellum
