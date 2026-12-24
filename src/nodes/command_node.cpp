#include <lcm/lcm-cpp.hpp>
#include <quad/user_cmd_t.hpp>

#include "core/robot_config.hpp"
#include "core/rt_utils.hpp"
#include "drivers/rc_driver.hpp"

#include <algorithm>
#include <chrono>
#include <csignal>
#include <iostream>
#include <memory>
#include <string>

namespace {

volatile std::sig_atomic_t g_stop = 0;

void onSignal(int) {
    g_stop = 1;
}

int64_t monotonicUs() {
    return std::chrono::duration_cast<std::chrono::microseconds>(
               std::chrono::steady_clock::now().time_since_epoch())
        .count();
}

} // namespace

int main(int argc, char** argv) {
    std::signal(SIGINT, onSignal);
    std::signal(SIGTERM, onSignal);

    std::string config_file = "config/robot.yaml";
    if (argc > 1) {
        config_file = argv[1];
    }

    cerebellum::core::RobotConfig config;
    if (!cerebellum::core::loadRobotConfig(config_file, config)) {
        std::cerr << "command_node: failed to load " << config_file << std::endl;
        return -1;
    }

    lcm::LCM lcm;
    if (!lcm.good()) {
        std::cerr << "command_node: LCM init failed" << std::endl;
        return -1;
    }

    std::unique_ptr<cerebellum::drivers::RcDriver> rc;
    if (config.rc.enabled) {
        rc = cerebellum::drivers::createRcDriver(config.rc);
        if (!rc) {
            std::cerr << "command_node: unsupported RC protocol '" << config.rc.protocol
                      << "'" << std::endl;
            return -1;
        }
        if (!rc->init(config.rc)) {
            std::cerr << "command_node: failed to initialize RC driver on "
                      << config.rc.port << std::endl;
            return -1;
        }
        std::cout << "command_node: SBUS RC initialized on " << config.rc.port << std::endl;
    } else {
        std::cout << "command_node: RC disabled by config; publishing safe passive command"
                  << std::endl;
    }

    quad::user_cmd_t cmd{};
    cmd.vx = 0.0f;
    cmd.vy = 0.0f;
    cmd.yaw_rate = 0.0f;
    cmd.mode = 0;
    cmd.state_name = "passive";
    cmd.e_stop = config.rc.enabled;  // Start in E-Stop until a valid armed RC frame arrives

    cerebellum::drivers::RcCommand latest_rc{};
    int64_t last_valid_frame_us = 0;
    bool have_frame = false;
    bool link_lost_warned = false;

    const double alpha = std::clamp(config.rc.smoothing_alpha, 0.01, 1.0);
    const int64_t signal_timeout_us = static_cast<int64_t>(config.rc.signal_timeout_ms) * 1000LL;
    double filt_vx = 0.0;
    double filt_vy = 0.0;
    double filt_yaw = 0.0;

    cerebellum::core::RealtimeLoopTimer timer(50.0, "command_node");
    std::cout << "command_node started (50 Hz)" << std::endl;

    while (!g_stop) {
        timer.beginIteration();
        const int64_t now_us = monotonicUs();

        if (rc) {
            // Drain all buffered SBUS frames so we always use the freshest stick/switch sample.
            cerebellum::drivers::RcCommand sample{};
            bool got_new = false;
            int ret = rc->read(sample, 0);
            while (ret == 1) {
                latest_rc = sample;
                got_new = true;
                ret = rc->read(sample, 0);
            }
            if (ret < 0) {
                std::cerr << "command_node: RC read error: " << rc->lastError() << std::endl;
                latest_rc.e_stop = true;
                latest_rc.armed = false;
                latest_rc.state_name = "passive";
                have_frame = false;
            } else if (got_new) {
                last_valid_frame_us = now_us;
                have_frame = true;
                if (link_lost_warned) {
                    std::cout << "command_node: RC link restored" << std::endl;
                    link_lost_warned = false;
                }
            }

            const bool timed_out = !have_frame || (now_us - last_valid_frame_us > signal_timeout_us);
            if (timed_out) {
                if (!link_lost_warned) {
                    std::cerr << "command_node: RC signal timeout / waiting for transmitter -> E-Stop"
                              << std::endl;
                    link_lost_warned = true;
                }
                filt_vx = 0.0;
                filt_vy = 0.0;
                filt_yaw = 0.0;
                cmd.vx = 0.0f;
                cmd.vy = 0.0f;
                cmd.yaw_rate = 0.0f;
                cmd.state_name = "passive";
                cmd.e_stop = true;
            } else if (latest_rc.e_stop || !latest_rc.armed) {
                filt_vx = 0.0;
                filt_vy = 0.0;
                filt_yaw = 0.0;
                cmd.vx = 0.0f;
                cmd.vy = 0.0f;
                cmd.yaw_rate = 0.0f;
                cmd.state_name = "passive";
                cmd.e_stop = true;
            } else {
                filt_vx += alpha * (static_cast<double>(latest_rc.vx) - filt_vx);
                filt_vy += alpha * (static_cast<double>(latest_rc.vy) - filt_vy);
                filt_yaw += alpha * (static_cast<double>(latest_rc.yaw_rate) - filt_yaw);
                cmd.vx = static_cast<float>(filt_vx);
                cmd.vy = static_cast<float>(filt_vy);
                cmd.yaw_rate = static_cast<float>(filt_yaw);
                cmd.state_name = latest_rc.state_name;
                cmd.e_stop = false;
            }
        } else {
            // Safe idle when RC hardware is disabled in config
            cmd.vx = 0.0f;
            cmd.vy = 0.0f;
            cmd.yaw_rate = 0.0f;
            cmd.state_name = "passive";
            cmd.e_stop = false;
        }

        cmd.utime = now_us;
        lcm.publish("USER_CMD", &cmd);

        timer.endIterationAndWait();
    }

    if (rc) {
        rc->close();
    }
    return 0;
}
