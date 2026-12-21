#include "drivers/estop_button.hpp"

#include <gpiod.h>

#include <cerrno>
#include <cstring>
#include <iostream>

namespace cerebellum {
namespace drivers {

namespace {

unsigned int biasFlags(const std::string& bias, bool& valid) {
    valid = true;
    if (bias == "disable") return GPIOD_LINE_REQUEST_FLAG_BIAS_DISABLE;
    if (bias == "pull-up") return GPIOD_LINE_REQUEST_FLAG_BIAS_PULL_UP;
    if (bias == "pull-down") return GPIOD_LINE_REQUEST_FLAG_BIAS_PULL_DOWN;
    valid = false;
    return 0;
}

} // namespace

EstopDebouncer::EstopDebouncer(bool active_low, int debounce_ms, int initial_raw,
                               Clock::time_point now)
    : active_low_(active_low),
      debounce_ms_(debounce_ms),
      stable_raw_(initial_raw != 0 ? 1 : 0),
      candidate_raw_(stable_raw_),
      candidate_since_(now) {
}

EstopState EstopDebouncer::update(int raw_level, Clock::time_point now) {
    const int raw = raw_level != 0 ? 1 : 0;
    bool changed = false;

    if (raw != candidate_raw_) {
        candidate_raw_ = raw;
        candidate_since_ = now;
    }

    if (candidate_raw_ != stable_raw_ &&
        std::chrono::duration_cast<std::chrono::milliseconds>(now - candidate_since_).count() >=
            debounce_ms_) {
        stable_raw_ = candidate_raw_;
        changed = true;
    }

    return {stable_raw_, pressed(), changed};
}

bool EstopDebouncer::pressed() const {
    return (stable_raw_ != 0) != active_low_;
}

EstopButton::~EstopButton() {
    if (line_) gpiod_line_release(line_);
    if (chip_) gpiod_chip_close(chip_);
}

bool EstopButton::init(const core::EstopConfig& config) {
    config_ = config;
    if (config_.poll_interval_ms <= 0 || config_.debounce_ms < 0) {
        std::cerr << "estop_button: poll_interval_ms must be positive and debounce_ms non-negative"
                  << std::endl;
        return false;
    }

    bool valid_bias = false;
    const unsigned int flags = biasFlags(config_.bias, valid_bias);
    if (!valid_bias) {
        std::cerr << "estop_button: invalid bias '" << config_.bias << "'" << std::endl;
        return false;
    }

    chip_ = gpiod_chip_open(config_.chip.c_str());
    if (!chip_) {
        std::cerr << "estop_button: cannot open " << config_.chip << ": "
                  << std::strerror(errno) << std::endl;
        return false;
    }

    line_ = gpiod_chip_get_line(chip_, config_.line);
    if (!line_) {
        std::cerr << "estop_button: cannot get line " << config_.line << " on " << config_.chip
                  << ": " << std::strerror(errno) << std::endl;
        return false;
    }

    if (gpiod_line_request_input_flags(line_, "cerebellum_estop", flags) < 0) {
        std::cerr << "estop_button: cannot request " << config_.chip << " line " << config_.line
                  << " as input: " << std::strerror(errno) << std::endl;
        return false;
    }

    const int raw = gpiod_line_get_value(line_);
    if (raw < 0) {
        std::cerr << "estop_button: cannot read initial level: " << std::strerror(errno)
                  << std::endl;
        return false;
    }

    const auto now = EstopDebouncer::Clock::now();
    debouncer_.emplace(config_.active_low, config_.debounce_ms, raw, now);
    next_poll_ = now + std::chrono::milliseconds(config_.poll_interval_ms);
    error_ = false;
    changed_ = false;

    std::cout << "estop_button: " << config_.chip << " line " << config_.line
              << ", active=" << (config_.active_low ? "low" : "high")
              << ", initial=" << (raw ? "HIGH" : "LOW")
              << " (" << (pressed() ? "pressed" : "released") << ")" << std::endl;
    return true;
}

int EstopButton::poll() {
    changed_ = false;
    if (!line_ || !debouncer_) return -1;

    const auto now = EstopDebouncer::Clock::now();
    if (now < next_poll_) return 0;
    next_poll_ = now + std::chrono::milliseconds(config_.poll_interval_ms);

    const int raw = gpiod_line_get_value(line_);
    if (raw < 0) {
        error_ = true;
        std::cerr << "estop_button: read failed: " << std::strerror(errno) << std::endl;
        return -1;
    }

    error_ = false;
    const EstopState state = debouncer_->update(raw, now);
    changed_ = state.changed;
    return 1;
}

bool EstopButton::pressed() const {
    return debouncer_ && debouncer_->pressed();
}

bool EstopButton::changed() const {
    return changed_;
}

bool EstopButton::hasError() const {
    return error_;
}

} // namespace drivers
} // namespace cerebellum
