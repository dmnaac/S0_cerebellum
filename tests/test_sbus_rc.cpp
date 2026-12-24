#include "core/robot_config.hpp"
#include "drivers/sbus_rc_driver.hpp"
#include "sbus/sbus_parser.hpp"

#include <cmath>
#include <iostream>
#include <string>

namespace {

int g_failures = 0;

void expect(bool cond, const std::string& msg) {
    if (!cond) {
        std::cerr << "[FAIL] " << msg << std::endl;
        ++g_failures;
    }
}

void expectNear(double a, double b, double tol, const std::string& msg) {
    if (std::abs(a - b) > tol) {
        std::cerr << "[FAIL] " << msg << " (got " << a << ", expected " << b
                  << ", tol " << tol << ")" << std::endl;
        ++g_failures;
    }
}

} // namespace

int main() {
    cerebellum::core::RcConfig cfg;
    cfg.mode_low_state = "passive";
    cfg.mode_mid_state = "stand";
    cfg.mode_high_state = "roll";
    cfg.aux_high_state = "crouch";
    cfg.max_vx = 1.0;
    cfg.max_vy = 0.5;
    cfg.max_yaw_rate = 1.2;
    cfg.deadband = 0.05;

    // 1. SBUS encode -> parser stream feed -> decode round-trip
    sbus::Frame tx{};
    tx.channels.fill(static_cast<uint16_t>(cfg.raw_center));
    tx.channels[cfg.ch_arm] = 1700;   // armed
    tx.channels[cfg.ch_mode] = 1700;  // high -> roll
    tx.channels[cfg.ch_vx] = static_cast<uint16_t>(cfg.raw_max);
    tx.channels[cfg.ch_vy] = static_cast<uint16_t>(cfg.raw_center);
    tx.channels[cfg.ch_yaw] = static_cast<uint16_t>(cfg.raw_min);
    tx.failsafe = false;

    const sbus::RawFrame raw = sbus::EncodeFrame(tx);
    // Feed junk prefix bytes + frame to verify Parser re-synchronization
    std::vector<uint8_t> stream = {0xAA, 0x55, 0x0F, 0x11};
    stream.insert(stream.end(), raw.begin(), raw.end());

    sbus::Parser parser;
    const auto decoded = parser.Feed(stream);
    expect(decoded.size() == 1, "SBUS parser resyncs and decodes 1 frame");
    if (decoded.empty()) return 1;

    // 2. Armed high-mode full-forward + full-negative-yaw mapping
    auto cmd = cerebellum::drivers::mapSbusFrame(decoded[0], cfg);
    expect(cmd.valid && cmd.armed && !cmd.e_stop, "armed frame clears E-Stop");
    expect(cmd.state_name == "roll", "mode high maps to 'roll'");
    expectNear(cmd.vx, 1.0, 1e-4, "full forward stick -> +max_vx");
    expectNear(cmd.vy, 0.0, 1e-4, "centered vy stick -> 0");
    expectNear(cmd.yaw_rate, -1.2, 1e-4, "min yaw stick -> -max_yaw_rate");

    // 3. Deadband filtering near center
    sbus::Frame db_frame = tx;
    db_frame.channels[cfg.ch_vx] = static_cast<uint16_t>(cfg.raw_center + 20);  // ~2.4% < 5%
    auto db_cmd = cerebellum::drivers::mapSbusFrame(db_frame, cfg);
    expectNear(db_cmd.vx, 0.0, 1e-6, "stick inside deadband outputs 0");

    // 4. Mid mode -> stand (and aux high -> crouch), velocities zeroed
    sbus::Frame mid_frame = tx;
    mid_frame.channels[cfg.ch_mode] = 992;
    mid_frame.channels[cfg.ch_aux] = 300;
    auto mid_cmd = cerebellum::drivers::mapSbusFrame(mid_frame, cfg);
    expect(mid_cmd.state_name == "stand", "mode mid maps to 'stand'");
    expectNear(mid_cmd.vx, 0.0, 1e-6, "static stand mode zeroes vx");

    mid_frame.channels[cfg.ch_aux] = 1700;
    auto aux_cmd = cerebellum::drivers::mapSbusFrame(mid_frame, cfg);
    expect(aux_cmd.state_name == "crouch", "mode mid + aux high maps to 'crouch'");

    // 5. Disarmed switch forces E-Stop + passive
    sbus::Frame disarm_frame = tx;
    disarm_frame.channels[cfg.ch_arm] = 300;
    auto disarm_cmd = cerebellum::drivers::mapSbusFrame(disarm_frame, cfg);
    expect(!disarm_cmd.armed && disarm_cmd.e_stop, "disarmed switch asserts E-Stop");
    expect(disarm_cmd.state_name == "passive", "disarmed switch requests passive");
    expectNear(disarm_cmd.vx, 0.0, 1e-6, "disarmed zeroes vx");

    // 6. SBUS hardware failsafe flag forces E-Stop + passive even if arm switch was high
    sbus::Frame fs_frame = tx;
    fs_frame.failsafe = true;
    auto fs_cmd = cerebellum::drivers::mapSbusFrame(fs_frame, cfg);
    expect(!fs_cmd.armed && fs_cmd.e_stop && fs_cmd.failsafe, "SBUS failsafe asserts E-Stop");
    expect(fs_cmd.state_name == "passive", "SBUS failsafe requests passive");

    if (g_failures == 0) {
        std::cout << "test_sbus_rc: ALL PASSED" << std::endl;
        return 0;
    }
    std::cerr << "test_sbus_rc: " << g_failures << " FAILED" << std::endl;
    return 1;
}
