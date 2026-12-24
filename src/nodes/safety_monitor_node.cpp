#include <lcm/lcm-cpp.hpp>
#include <quad/battery_status_t.hpp>
#include <quad/imu_t.hpp>
#include <quad/joint_state_t.hpp>
#include <quad/motor_cmd_t.hpp>
#include <quad/power_status_t.hpp>
#include <quad/rl_action_t.hpp>
#include <quad/robot_state_t.hpp>
#include <quad/safety_status_t.hpp>

#include "core/robot_config.hpp"
#include "core/robot_model.hpp"
#include "drivers/estop_button.hpp"

#include <Eigen/Core>
#include <algorithm>
#include <chrono>
#include <cmath>
#include <iostream>
#include <string>
#include <thread>

// TODO: add joint limits, comm timeout, motor fault handling

// Power board voltage sanity bounds (V). TODO: tune to the actual battery
// pack and VMBUS ratings once known from bench measurements.
constexpr float POWER_VOLT_MIN = 18.0f;
constexpr float POWER_VOLT_MAX = 60.0f;
constexpr uint64_t POWER_STATUS_TIMEOUT_US = 500000;  // 500 ms

// BMS thresholds. TODO: tune to the actual pack once bench data is available.
constexpr uint64_t BATTERY_STATUS_TIMEOUT_US = 3000000;  // 3 s
constexpr int8_t BATTERY_RSOC_WARN = 20;
constexpr int8_t BATTERY_RSOC_CRITICAL = 10;
constexpr float BATTERY_CELL_DIFF_MAX_MV = 200.0f;

// Power board fault bits (see drivers/power_board_types.hpp)
constexpr int32_t POWER_FAULT_CRITICAL_MASK =
    (1 << 0) |  // 电源芯片过流
    (1 << 1) |  // 电源芯片过温
    (1 << 2);   // 电源板过温 (100 degC)

struct SafetyContext {
    lcm::LCM lcm;
    cerebellum::core::RobotConfig config;
    cerebellum::core::RobotModel model;
    cerebellum::drivers::EstopButton estop_button;
    quad::imu_t latest_imu{};
    quad::joint_state_t latest_joints{};
    quad::motor_cmd_t latest_motor_cmd{};
    quad::rl_action_t latest_action{};
    quad::power_status_t latest_power{};
    quad::battery_status_t latest_battery{};
    quad::safety_status_t status{};

    Eigen::VectorXd q_curr;
    Eigen::VectorXd dq_curr;
    Eigen::VectorXd tau_curr;

    uint64_t last_motor_cmd_time = 0;
    uint64_t last_joint_state_time = 0;
    bool joint_state_received = false;
    uint64_t last_power_status_time = 0;
    bool power_status_received = false;
    uint64_t last_battery_time = 0;
    bool battery_received = false;
    bool estop_enabled = false;
};

void imuHandler(const lcm::ReceiveBuffer* rbuf, const std::string& channel,
                const quad::imu_t* msg, SafetyContext* ctx) {
    ctx->latest_imu = *msg;
}

void jointHandler(const lcm::ReceiveBuffer* rbuf, const std::string& channel,
                  const quad::joint_state_t* msg, SafetyContext* ctx) {
    ctx->latest_joints = *msg;
    ctx->last_joint_state_time = msg->utime;
    ctx->joint_state_received = true;
}

void motorCmdHandler(const lcm::ReceiveBuffer* rbuf, const std::string& channel,
                     const quad::motor_cmd_t* msg, SafetyContext* ctx) {
    ctx->latest_motor_cmd = *msg;
    ctx->last_motor_cmd_time = msg->utime;
}

void actionHandler(const lcm::ReceiveBuffer* rbuf, const std::string& channel,
                   const quad::rl_action_t* msg, SafetyContext* ctx) {
    ctx->latest_action = *msg;
}

void powerStatusHandler(const lcm::ReceiveBuffer* rbuf, const std::string& channel,
                        const quad::power_status_t* msg, SafetyContext* ctx) {
    ctx->latest_power = *msg;
    ctx->last_power_status_time = msg->utime;
    ctx->power_status_received = true;
}

void batteryStatusHandler(const lcm::ReceiveBuffer* rbuf, const std::string& channel,
                          const quad::battery_status_t* msg, SafetyContext* ctx) {
    ctx->latest_battery = *msg;
    ctx->last_battery_time = msg->utime;
    ctx->battery_received = true;
}

void raiseLevel(SafetyContext& ctx, int level, const char* message) {
    if (level > ctx.status.level) {
        ctx.status.level = static_cast<int8_t>(level);
        ctx.status.message = message;
    }
    if (level >= 2) {
        ctx.status.e_stop = true;
    }
}

void checkSafety(SafetyContext& ctx) {
    auto now_us = std::chrono::duration_cast<std::chrono::microseconds>(
                      std::chrono::steady_clock::now().time_since_epoch())
                      .count();

    ctx.status.e_stop = false;
    ctx.status.comm_timeout = false;
    ctx.status.level = 0;
    ctx.status.message = "OK";

    // Communication timeout check
    if (now_us - ctx.last_motor_cmd_time > ctx.config.comm_timeout_us ||
        now_us - ctx.last_joint_state_time > ctx.config.comm_timeout_us) {
        ctx.status.comm_timeout = true;
        raiseLevel(ctx, 2, "Communication timeout");
    }

    // Attitude check (placeholder quaternion to roll/pitch)
    // TODO: compute roll/pitch from quaternion
    // if (std::abs(roll) > 0.785 || std::abs(pitch) > 0.785) {
    //     ctx.status.level = 2;
    //     ctx.status.message = "Attitude out of range";
    //     ctx.status.e_stop = true;
    // }

    // Motor fault and URDF joint limit checks (limit violation triggers E-Stop;
    // continuous wheel joints automatically bypass position limits in RobotModel).
    const int n = ctx.model.numActuatedJoints();
    const int jn = ctx.joint_state_received
                       ? std::min<int>(n, std::max(0, ctx.latest_joints.num_joints))
                       : 0;
    for (int i = 0; i < jn && i < static_cast<int>(ctx.latest_joints.error.size()); ++i) {
        if (ctx.latest_joints.error[i] != 0) {
            raiseLevel(ctx, 2, "Motor fault detected");
            break;
        }
    }
    if (ctx.joint_state_received && ctx.model.isLoaded() && jn > 0) {
        ctx.q_curr.setZero();
        ctx.dq_curr.setZero();
        ctx.tau_curr.setZero();
        for (int i = 0; i < jn; ++i) {
            if (i < static_cast<int>(ctx.latest_joints.position.size())) {
                ctx.q_curr[i] = static_cast<double>(ctx.latest_joints.position[i]);
            }
            if (i < static_cast<int>(ctx.latest_joints.velocity.size())) {
                ctx.dq_curr[i] = static_cast<double>(ctx.latest_joints.velocity[i]);
            }
            if (i < static_cast<int>(ctx.latest_joints.torque.size())) {
                ctx.tau_curr[i] = static_cast<double>(ctx.latest_joints.torque[i]);
            }
        }
        int bad_idx = ctx.model.checkPositionLimits(ctx.q_curr);
        if (bad_idx >= 0) {
            std::string msg = "Joint position limit exceeded: " +
                              ctx.model.jointNames()[bad_idx];
            raiseLevel(ctx, 2, msg.c_str());
        } else if ((bad_idx = ctx.model.checkVelocityLimits(ctx.dq_curr)) >= 0) {
            std::string msg = "Joint velocity limit exceeded: " +
                              ctx.model.jointNames()[bad_idx];
            raiseLevel(ctx, 2, msg.c_str());
        } else if ((bad_idx = ctx.model.checkTorqueLimits(ctx.tau_curr)) >= 0) {
            std::string msg = "Joint torque limit exceeded: " +
                              ctx.model.jointNames()[bad_idx];
            raiseLevel(ctx, 2, msg.c_str());
        }
    }

    // Power board checks
    if (ctx.power_status_received) {
        int32_t faults = ctx.latest_power.fault_bits & 0x7FFF;  // bit0~14

        if ((faults & POWER_FAULT_CRITICAL_MASK) != 0) {
            raiseLevel(ctx, 2, "Power board critical fault");
        } else if (faults != 0) {
            raiseLevel(ctx, 1, "Power board warning fault");
        }

        float battery_v = ctx.latest_power.battery_voltage;
        float motor_v = ctx.latest_power.motor_voltage;
        if ((battery_v > 0.0f && (battery_v < POWER_VOLT_MIN || battery_v > POWER_VOLT_MAX)) ||
            (motor_v > 0.0f && (motor_v < POWER_VOLT_MIN || motor_v > POWER_VOLT_MAX))) {
            raiseLevel(ctx, 1, "Power voltage out of range");
        }

        if (now_us - ctx.last_power_status_time > POWER_STATUS_TIMEOUT_US) {
            raiseLevel(ctx, 1, "Power status timeout");
        }
    }

    // BMS checks
    if (ctx.battery_received) {
        if (ctx.latest_battery.protection_bits != 0) {
            raiseLevel(ctx, 2, "BMS protection active");
        }
        if (ctx.latest_battery.error_code != 0) {
            raiseLevel(ctx, 1, "BMS read error");
        }
        if (ctx.latest_battery.rsoc_percent < BATTERY_RSOC_CRITICAL) {
            raiseLevel(ctx, 1, "Battery critically low, recharge soon");
        } else if (ctx.latest_battery.rsoc_percent < BATTERY_RSOC_WARN) {
            raiseLevel(ctx, 1, "Battery low");
        }

        float cell_min = ctx.latest_battery.cell_voltages[0];
        float cell_max = cell_min;
        for (int i = 1; i < 16; ++i) {
            float v = ctx.latest_battery.cell_voltages[i];
            if (v <= 0.0f) break;  // trailing zeros on <16S packs
            if (v < cell_min) cell_min = v;
            if (v > cell_max) cell_max = v;
        }
        if ((cell_max - cell_min) * 1000.0f > BATTERY_CELL_DIFF_MAX_MV) {
            raiseLevel(ctx, 1, "Battery cells unbalanced");
        }

        if (now_us - ctx.last_battery_time > BATTERY_STATUS_TIMEOUT_US) {
            raiseLevel(ctx, 1, "Battery status timeout");
        }
    }

    ctx.status.estop_pressed = ctx.estop_enabled && ctx.estop_button.pressed();
    if (ctx.estop_enabled && ctx.estop_button.hasError()) {
        ctx.status.level = 2;
        ctx.status.e_stop = true;
        ctx.status.message = "E-stop button read error";
    }
    if (ctx.status.estop_pressed) {
        ctx.status.level = 2;
        ctx.status.e_stop = true;
        ctx.status.message = "E-stop button pressed";
    }
}

int main(int argc, char** argv) {
    std::string config_file = "config/robot.yaml";
    if (argc > 1) {
        config_file = argv[1];
    }

    SafetyContext ctx;
    if (!ctx.lcm.good()) {
        std::cerr << "safety_monitor_node: LCM init failed" << std::endl;
        return -1;
    }

    if (!cerebellum::core::loadRobotConfig(config_file, ctx.config)) {
        std::cerr << "safety_monitor_node: failed to load " << config_file << std::endl;
        return -1;
    }

    if (!ctx.model.loadFromUrdf(ctx.config.model)) {
        std::cerr << "safety_monitor_node: failed to load URDF '"
                  << ctx.config.model.urdf_path << "'" << std::endl;
        return -1;
    }
    const int n = ctx.model.numActuatedJoints();
    ctx.q_curr = Eigen::VectorXd::Zero(n);
    ctx.dq_curr = Eigen::VectorXd::Zero(n);
    ctx.tau_curr = Eigen::VectorXd::Zero(n);

    ctx.estop_enabled = ctx.config.estop.enabled;
    if (ctx.estop_enabled && !ctx.estop_button.init(ctx.config.estop)) {
        std::cerr << "safety_monitor_node: failed to initialize E-stop button" << std::endl;
        return -1;
    }

    ctx.lcm.subscribeFunction("IMU", &imuHandler, &ctx);
    ctx.lcm.subscribeFunction("JOINT_STATE", &jointHandler, &ctx);
    ctx.lcm.subscribeFunction("MOTOR_CMD", &motorCmdHandler, &ctx);
    ctx.lcm.subscribeFunction("RL_ACTION", &actionHandler, &ctx);
    ctx.lcm.subscribeFunction("POWER_STATUS", &powerStatusHandler, &ctx);
    ctx.lcm.subscribeFunction("BATTERY_STATUS", &batteryStatusHandler, &ctx);

    std::cout << "safety_monitor_node started (type="
              << cerebellum::core::robotTypeToString(ctx.model.robotType())
              << ", joints=" << n << ", wheels=" << ctx.model.numWheelJoints()
              << ")" << std::endl;

    while (true) {
        auto start = std::chrono::steady_clock::now();

        ctx.lcm.handleTimeout(0);
        if (ctx.estop_enabled) {
            const int poll_result = ctx.estop_button.poll();
            if (poll_result > 0 && ctx.estop_button.changed()) {
                std::cerr << "E-stop button "
                          << (ctx.estop_button.pressed() ? "pressed" : "released") << std::endl;
            }
        }
        checkSafety(ctx);
        ctx.status.utime = std::chrono::duration_cast<std::chrono::microseconds>(
                               std::chrono::steady_clock::now().time_since_epoch())
                               .count();
        ctx.lcm.publish("SAFETY_STATUS", &ctx.status);

        if (ctx.status.e_stop) {
            std::cerr << "E-STOP: " << ctx.status.message << std::endl;
            // TODO: trigger hardware/software emergency stop
        }

        std::this_thread::sleep_until(start + std::chrono::microseconds(1000)); // 1kHz
    }

    return 0;
}
