#pragma once

#include "drivers/rc_driver.hpp"
#include "sbus/sbus_parser.hpp"
#include "sbus/sbus_serial.hpp"

namespace cerebellum {
namespace drivers {

// Pure, hardware-independent mapping from a decoded SBUS frame into an RcCommand
// (applies channel normalization, deadband, arm/E-Stop switch, 3-pos mode switch,
// and SBUS failsafe handling). Exposed for offline unit testing.
RcCommand mapSbusFrame(const sbus::Frame& frame, const core::RcConfig& config);

// Adapter wrapping the vendored, unmodified sbus::SerialReceiver (third_party/RC)
// behind the RcDriver interface.
class SbusRcDriver : public RcDriver {
public:
    SbusRcDriver() = default;
    ~SbusRcDriver() override { close(); }

    bool init(const core::RcConfig& config) override;
    int read(RcCommand& out, int timeout_ms) override;
    void close() override;
    std::string lastError() const override;

private:
    core::RcConfig config_;
    sbus::SerialReceiver receiver_;
};

} // namespace drivers
} // namespace cerebellum
