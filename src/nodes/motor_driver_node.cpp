#include <lcm/lcm-cpp.hpp>
#include <quad/joint_state_t.hpp>
#include <quad/motor_cmd_t.hpp>

#include "core/robot_config.hpp"
#include "drivers/joint_motor.hpp"

#include <algorithm>
#include <chrono>
#include <csignal>
#include <iostream>
#include <memory>
#include <thread>
#include <vector>

namespace {

volatile std::sig_atomic_t g_stop = 0;

void onSignal(int) {
    g_stop = 1;
}

} // namespace

struct MotorDriverContext {
    lcm::LCM lcm;
    cerebellum::core::RobotConfig config;
    std::vector<std::unique_ptr<cerebellum::drivers::JointMotor>> motors;
    quad::motor_cmd_t latest_cmd{};
    quad::joint_state_t joint_state{};
    bool cmd_ready = false;
};

void motorCmdHandler(const lcm::ReceiveBuffer* /*rbuf*/, const std::string& /*channel*/,
                     const quad::motor_cmd_t* msg, MotorDriverContext* ctx) {
    ctx->latest_cmd = *msg;
    ctx->cmd_ready = true;
}

int main(int argc, char** argv) {
    std::string config_file = "config/motors.yaml";
    if (argc > 1) {
        config_file = argv[1];
    }

    std::signal(SIGINT, onSignal);
    std::signal(SIGTERM, onSignal);

    MotorDriverContext ctx;
    if (!ctx.lcm.good()) {
        std::cerr << "motor_driver_node: LCM init failed" << std::endl;
        return -1;
    }

    if (!cerebellum::core::loadRobotConfig(config_file, ctx.config)) {
        std::cerr << "motor_driver_node: failed to load " << config_file << std::endl;
        return -1;
    }
    if (ctx.config.motors.empty()) {
        std::cerr << "motor_driver_node: no motors in config" << std::endl;
        return -1;
    }
    // loadRobotConfig sorts motors by CAN ID, so index i maps to canonical motor index i.
    const size_t num_motors = ctx.config.motors.size();

    ctx.joint_state.num_joints = static_cast<int32_t>(num_motors);
    ctx.joint_state.position.assign(num_motors, 0.0f);
    ctx.joint_state.velocity.assign(num_motors, 0.0f);
    ctx.joint_state.torque.assign(num_motors, 0.0f);
    ctx.joint_state.temperature.assign(num_motors, 0.0f);
    ctx.joint_state.error.assign(num_motors, 0);

    ctx.motors.reserve(num_motors);
    for (const auto& mc : ctx.config.motors) {
        auto motor = cerebellum::drivers::createMotor(mc);
        if (!motor) {
            std::cerr << "motor_driver_node: unsupported protocol '" << mc.protocol
                      << "' for motor " << mc.name << std::endl;
            return -1;
        }
        if (!motor->init(mc)) {
            std::cerr << "motor_driver_node: failed to init motor " << mc.name << std::endl;
            return -1;
        }
        ctx.motors.push_back(std::move(motor));
    }

    std::cout << "motor_driver_node: enabling " << num_motors << " motors..." << std::endl;
    for (auto& m : ctx.motors) {
        m->enable();
    }

    ctx.lcm.subscribeFunction("MOTOR_CMD", &motorCmdHandler, &ctx);
    std::cout << "motor_driver_node started (" << num_motors << " joints)" << std::endl;

    while (!g_stop) {
        auto start = std::chrono::steady_clock::now();

        ctx.lcm.handleTimeout(0);

        if (ctx.cmd_ready) {
            const size_t cmd_n = std::min<size_t>(
                num_motors, static_cast<size_t>(std::max(0, ctx.latest_cmd.num_joints)));
            for (size_t i = 0; i < num_motors; ++i) {
                float pos = 0.0f;
                float vel = 0.0f;
                float kp = 0.0f;
                float kd = 0.0f;
                float tau = 0.0f;
                int8_t mode = static_cast<int8_t>(ctx.config.motors[i].default_mode);

                if (i < cmd_n) {
                    if (i < ctx.latest_cmd.position.size()) pos = ctx.latest_cmd.position[i];
                    if (i < ctx.latest_cmd.velocity.size()) vel = ctx.latest_cmd.velocity[i];
                    if (i < ctx.latest_cmd.kp.size()) kp = ctx.latest_cmd.kp[i];
                    if (i < ctx.latest_cmd.kd.size()) kd = ctx.latest_cmd.kd[i];
                    if (i < ctx.latest_cmd.torque.size()) tau = ctx.latest_cmd.torque[i];
                    if (i < ctx.latest_cmd.control_mode.size()) mode = ctx.latest_cmd.control_mode[i];
                }

                // Enforce MIT-mode semantics for velocity / torque joints (e.g. continuous wheels)
                const auto jmode = static_cast<cerebellum::core::JointControlMode>(mode);
                if (jmode == cerebellum::core::JointControlMode::VELOCITY) {
                    pos = 0.0f;
                    kp = 0.0f;
                } else if (jmode == cerebellum::core::JointControlMode::TORQUE) {
                    pos = 0.0f;
                    vel = 0.0f;
                    kp = 0.0f;
                    kd = 0.0f;
                }

                ctx.motors[i]->setCommand(pos, vel, kp, kd, tau);

                cerebellum::drivers::JointState js{};
                ctx.motors[i]->readState(js);
                ctx.joint_state.position[i] = static_cast<float>(js.position);
                ctx.joint_state.velocity[i] = static_cast<float>(js.velocity);
                ctx.joint_state.torque[i] = static_cast<float>(js.torque);
                ctx.joint_state.temperature[i] = static_cast<float>(js.temperature);
                ctx.joint_state.error[i] = js.error;
            }

            ctx.joint_state.utime = std::chrono::duration_cast<std::chrono::microseconds>(
                                        std::chrono::steady_clock::now().time_since_epoch())
                                        .count();
            ctx.lcm.publish("JOINT_STATE", &ctx.joint_state);
        }

        std::this_thread::sleep_until(start + std::chrono::microseconds(1000)); // 1kHz
    }

    std::cout << "motor_driver_node: disabling motors..." << std::endl;
    for (auto& m : ctx.motors) {
        m->disable();
    }

    return 0;
}
