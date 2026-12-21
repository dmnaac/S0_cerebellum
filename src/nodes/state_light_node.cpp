#include <lcm/lcm-cpp.hpp>
#include <quad/safety_status_t.hpp>
#include <quad/state_status_t.hpp>

#include "core/robot_config.hpp"
#include "drivers/state_light.hpp"

#include <chrono>
#include <csignal>
#include <cstdint>
#include <iostream>
#include <string>
#include <thread>

namespace {

volatile std::sig_atomic_t g_stop = 0;

void onSignal(int) {
    g_stop = 1;
}

int64_t monotonicMs() {
    return std::chrono::duration_cast<std::chrono::milliseconds>(
               std::chrono::steady_clock::now().time_since_epoch())
        .count();
}

struct StateLightContext {
    lcm::LCM lcm;
    int64_t last_state_ms = 0;
    int64_t last_safety_ms = 0;
    bool state_received = false;
    bool safety_received = false;
    bool in_transition = false;
    int safety_level = 0;
    bool e_stop = false;
};

bool validateConfig(const cerebellum::core::StateLightConfig& config) {
    if (config.speed_hz == 0 || config.brightness < 0 || config.brightness > 255 ||
        config.update_period_ms <= 0 || config.state_timeout_ms <= 0 ||
        config.safety_timeout_ms <= 0) {
        std::cerr << "state_light_node: invalid state_light configuration" << std::endl;
        return false;
    }
    return true;
}

} // namespace

int main(int argc, char** argv) {
    std::signal(SIGINT, onSignal);
    std::signal(SIGTERM, onSignal);

    const std::string config_file = argc > 1 ? argv[1] : "config/robot.yaml";
    cerebellum::core::RobotConfig config;
    if (!cerebellum::core::loadRobotConfig(config_file, config)) {
        std::cerr << "state_light_node: failed to load " << config_file << std::endl;
        return 1;
    }
    if (!config.state_light.enabled) {
        std::cout << "state_light_node: disabled by configuration" << std::endl;
        return 0;
    }
    if (!validateConfig(config.state_light)) return 1;

    StateLightContext ctx;
    if (!ctx.lcm.good()) {
        std::cerr << "state_light_node: LCM init failed" << std::endl;
        return 1;
    }

    cerebellum::drivers::StateLight light;
    if (!light.init(config.state_light.device, config.state_light.speed_hz)) return 1;

    lcm::LCM::HandlerFunction<quad::state_status_t> stateHandler =
        [&ctx](const lcm::ReceiveBuffer*, const std::string&, const quad::state_status_t* msg) {
            ctx.last_state_ms = monotonicMs();
            ctx.state_received = true;
            ctx.in_transition = msg->in_transition;
        };
    lcm::LCM::HandlerFunction<quad::safety_status_t> safetyHandler =
        [&ctx](const lcm::ReceiveBuffer*, const std::string&, const quad::safety_status_t* msg) {
            ctx.last_safety_ms = monotonicMs();
            ctx.safety_received = true;
            ctx.safety_level = msg->level;
            ctx.e_stop = msg->e_stop;
        };
    ctx.lcm.subscribe("STATE_STATUS", stateHandler);
    ctx.lcm.subscribe("SAFETY_STATUS", safetyHandler);

    std::cout << "state_light_node started" << std::endl;
    const int64_t started_ms = monotonicMs();
    const auto period = std::chrono::milliseconds(config.state_light.update_period_ms);

    while (!g_stop) {
        const auto loop_start = std::chrono::steady_clock::now();
        ctx.lcm.handleTimeout(0);

        const int64_t now_ms = monotonicMs();
        cerebellum::drivers::StateLightInputs inputs;
        inputs.state_received = ctx.state_received;
        inputs.state_fresh = ctx.state_received &&
                             now_ms - ctx.last_state_ms <= config.state_light.state_timeout_ms;
        inputs.in_transition = ctx.in_transition;
        inputs.safety_received = ctx.safety_received;
        inputs.safety_fresh = ctx.safety_received &&
                              now_ms - ctx.last_safety_ms <= config.state_light.safety_timeout_ms;
        inputs.safety_level = ctx.safety_level;
        inputs.e_stop = ctx.e_stop;

        const auto mode = cerebellum::drivers::selectStateLightMode(inputs);
        const bool illuminated =
            cerebellum::drivers::stateLightIlluminated(mode, now_ms - started_ms);
        const auto frame = cerebellum::drivers::makeStateLightFrame(
            mode, static_cast<uint8_t>(config.state_light.brightness), illuminated);
        if (!light.show(frame)) {
            std::cerr << "state_light_node: stopping after SPI output failure" << std::endl;
            return 1;
        }

        std::this_thread::sleep_until(loop_start + period);
    }

    return 0;
}
