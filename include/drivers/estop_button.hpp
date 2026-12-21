#pragma once

#include "core/robot_config.hpp"

#include <chrono>
#include <optional>

struct gpiod_chip;
struct gpiod_line;

namespace cerebellum {
namespace drivers {

struct EstopState {
    int raw_level = 0;
    bool pressed = false;
    bool changed = false;
};

class EstopDebouncer {
public:
    using Clock = std::chrono::steady_clock;

    EstopDebouncer(bool active_low, int debounce_ms, int initial_raw, Clock::time_point now);

    EstopState update(int raw_level, Clock::time_point now);
    bool pressed() const;

private:
    bool active_low_;
    int debounce_ms_;
    int stable_raw_;
    int candidate_raw_;
    Clock::time_point candidate_since_;
};

class EstopButton {
public:
    EstopButton() = default;
    ~EstopButton();

    EstopButton(const EstopButton&) = delete;
    EstopButton& operator=(const EstopButton&) = delete;

    bool init(const core::EstopConfig& config);
    int poll();

    bool pressed() const;
    bool changed() const;
    bool hasError() const;

private:
    gpiod_chip* chip_ = nullptr;
    gpiod_line* line_ = nullptr;
    core::EstopConfig config_;
    std::optional<EstopDebouncer> debouncer_;
    EstopDebouncer::Clock::time_point next_poll_{};
    bool changed_ = false;
    bool error_ = false;
};

} // namespace drivers
} // namespace cerebellum
