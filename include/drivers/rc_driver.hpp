#pragma once

#include "core/robot_config.hpp"

#include <memory>
#include <string>

namespace cerebellum {
namespace drivers {

struct RcCommand {
    float vx = 0.0f;
    float vy = 0.0f;
    float yaw_rate = 0.0f;
    std::string state_name = "passive";
    bool armed = false;
    bool e_stop = true;
    bool failsafe = false;
    bool frame_lost = false;
    bool valid = false;
};

class RcDriver {
public:
    virtual ~RcDriver() = default;

    virtual bool init(const core::RcConfig& config) = 0;
    // Returns 1 when a new frame is decoded, 0 on timeout, -1 on port error.
    virtual int read(RcCommand& out, int timeout_ms) = 0;
    virtual void close() = 0;
    virtual std::string lastError() const = 0;
};

std::unique_ptr<RcDriver> createRcDriver(const core::RcConfig& config);

} // namespace drivers
} // namespace cerebellum
