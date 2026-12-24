#include "drivers/sbus_rc_driver.hpp"

#include <algorithm>
#include <cmath>
#include <iostream>

namespace cerebellum {
namespace drivers {

namespace {

int channelValue(const sbus::Frame& frame, int index, int fallback) {
    if (index < 0 || index >= static_cast<int>(sbus::kChannelCount)) {
        return fallback;
    }
    return static_cast<int>(frame.channels[static_cast<std::size_t>(index)]);
}

double normalizeStick(int raw, const core::RcConfig& cfg, bool invert) {
    double norm = 0.0;
    if (raw >= cfg.raw_center) {
        const double span = static_cast<double>(std::max(1, cfg.raw_max - cfg.raw_center));
        norm = static_cast<double>(raw - cfg.raw_center) / span;
    } else {
        const double span = static_cast<double>(std::max(1, cfg.raw_center - cfg.raw_min));
        norm = -static_cast<double>(cfg.raw_center - raw) / span;
    }
    norm = std::clamp(norm, -1.0, 1.0);
    if (invert) {
        norm = -norm;
    }
    const double db = std::clamp(cfg.deadband, 0.0, 0.95);
    if (std::abs(norm) <= db) {
        return 0.0;
    }
    const double sign = (norm > 0.0) ? 1.0 : -1.0;
    return sign * (std::abs(norm) - db) / (1.0 - db);
}

} // namespace

RcCommand mapSbusFrame(const sbus::Frame& frame, const core::RcConfig& cfg) {
    RcCommand cmd;
    cmd.failsafe = frame.failsafe;
    cmd.frame_lost = frame.frame_lost;
    cmd.valid = true;

    const int arm_raw = channelValue(frame, cfg.ch_arm, cfg.raw_min);
    const bool arm_high = (arm_raw >= cfg.switch_high_thresh);

    // Failsafe or disarmed switch immediately forces passive + E-Stop and zeroes velocities.
    if (frame.failsafe || !arm_high) {
        cmd.armed = false;
        cmd.e_stop = true;
        cmd.state_name = "passive";
        cmd.vx = 0.0f;
        cmd.vy = 0.0f;
        cmd.yaw_rate = 0.0f;
        return cmd;
    }

    cmd.armed = true;
    cmd.e_stop = false;

    const double vx_norm = normalizeStick(channelValue(frame, cfg.ch_vx, cfg.raw_center),
                                          cfg, cfg.invert_vx);
    const double vy_norm = normalizeStick(channelValue(frame, cfg.ch_vy, cfg.raw_center),
                                          cfg, cfg.invert_vy);
    const double yaw_norm = normalizeStick(channelValue(frame, cfg.ch_yaw, cfg.raw_center),
                                           cfg, cfg.invert_yaw);

    cmd.vx = static_cast<float>(vx_norm * cfg.max_vx);
    cmd.vy = static_cast<float>(vy_norm * cfg.max_vy);
    cmd.yaw_rate = static_cast<float>(yaw_norm * cfg.max_yaw_rate);

    const int mode_raw = channelValue(frame, cfg.ch_mode, cfg.raw_min);
    const int aux_raw = channelValue(frame, cfg.ch_aux, cfg.raw_min);

    if (mode_raw <= cfg.switch_low_thresh) {
        cmd.state_name = cfg.mode_low_state;
        cmd.vx = 0.0f;
        cmd.vy = 0.0f;
        cmd.yaw_rate = 0.0f;
    } else if (mode_raw >= cfg.switch_high_thresh) {
        cmd.state_name = cfg.mode_high_state;
    } else {
        if (!cfg.aux_high_state.empty() && aux_raw >= cfg.switch_high_thresh) {
            cmd.state_name = cfg.aux_high_state;
        } else {
            cmd.state_name = cfg.mode_mid_state;
        }
        cmd.vx = 0.0f;
        cmd.vy = 0.0f;
        cmd.yaw_rate = 0.0f;
    }

    return cmd;
}

bool SbusRcDriver::init(const core::RcConfig& config) {
    config_ = config;
    if (!receiver_.open(config_.port.c_str())) {
        std::cerr << "SbusRcDriver: failed to open " << config_.port
                  << ": " << receiver_.lastError() << std::endl;
        return false;
    }
    return true;
}

int SbusRcDriver::read(RcCommand& out, int timeout_ms) {
    sbus::Frame frame{};
    const int ret = receiver_.read(frame, timeout_ms);
    if (ret <= 0) {
        return ret;
    }
    out = mapSbusFrame(frame, config_);
    return 1;
}

void SbusRcDriver::close() {
    receiver_.close();
}

std::string SbusRcDriver::lastError() const {
    return receiver_.lastError();
}

std::unique_ptr<RcDriver> createRcDriver(const core::RcConfig& config) {
    if (config.protocol == "sbus") {
        return std::make_unique<SbusRcDriver>();
    }
    return nullptr;
}

} // namespace drivers
} // namespace cerebellum
