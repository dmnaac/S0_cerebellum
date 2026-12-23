#include <lcm/lcm-cpp.hpp>
#include <quad/imu_t.hpp>
#include <quad/joint_state_t.hpp>
#include <quad/motor_cmd_t.hpp>
#include <quad/rl_action_t.hpp>

#include "core/robot_config.hpp"
#include "core/robot_model.hpp"

#include <Eigen/Core>
#include <Eigen/Geometry>
#include <algorithm>
#include <chrono>
#include <csignal>
#include <iostream>
#include <string>
#include <thread>
#include <vector>

namespace {

volatile std::sig_atomic_t g_stop = 0;

void onSignal(int) {
    g_stop = 1;
}

} // namespace

struct ControlContext {
    lcm::LCM lcm;
    cerebellum::core::RobotConfig robot_config;
    cerebellum::core::RobotConfig motor_config;
    cerebellum::core::RobotModel model;

    quad::rl_action_t latest_action{};
    quad::joint_state_t latest_joints{};
    quad::imu_t latest_imu{};
    quad::motor_cmd_t motor_cmd{};

    bool action_ready = false;
    bool joints_ready = false;
    bool imu_ready = false;

    // Pre-allocated real-time buffers (zero heap allocation in 1 kHz loop)
    Eigen::VectorXd q_curr;
    Eigen::VectorXd q_des;
    Eigen::VectorXd dq_des;
    Eigen::VectorXd tau_ff;
    Eigen::VectorXd kp_default;
    Eigen::VectorXd kd_default;
};

void actionHandler(const lcm::ReceiveBuffer* /*rbuf*/, const std::string& /*channel*/,
                   const quad::rl_action_t* msg, ControlContext* ctx) {
    ctx->latest_action = *msg;
    ctx->action_ready = true;
}

void jointHandler(const lcm::ReceiveBuffer* /*rbuf*/, const std::string& /*channel*/,
                  const quad::joint_state_t* msg, ControlContext* ctx) {
    ctx->latest_joints = *msg;
    ctx->joints_ready = true;
}

void imuHandler(const lcm::ReceiveBuffer* /*rbuf*/, const std::string& /*channel*/,
                const quad::imu_t* msg, ControlContext* ctx) {
    ctx->latest_imu = *msg;
    ctx->imu_ready = true;
}

void computeMotorCommand(ControlContext& ctx) {
    const int n = std::min(12, ctx.model.numActuatedJoints());

    for (int i = 0; i < n; ++i) {
        // position_offset carries absolute target joint position
        ctx.q_des[i] = static_cast<double>(ctx.latest_action.position_offset[i]);
        ctx.dq_des[i] = 0.0;
        ctx.q_curr[i] = ctx.joints_ready
                            ? static_cast<double>(ctx.latest_joints.position[i])
                            : ctx.q_des[i];
    }

    if (ctx.robot_config.enable_gravity_comp) {
        Eigen::Quaterniond base_quat = Eigen::Quaterniond::Identity();
        if (ctx.imu_ready) {
            // imu_t quaternion layout is [w, x, y, z]
            base_quat = Eigen::Quaterniond(ctx.latest_imu.quaternion[0],
                                           ctx.latest_imu.quaternion[1],
                                           ctx.latest_imu.quaternion[2],
                                           ctx.latest_imu.quaternion[3]);
        }
        ctx.model.computeGravityTorque(base_quat, ctx.q_curr, ctx.tau_ff);
    } else {
        ctx.tau_ff.setZero();
    }

    // Enforce authoritative URDF joint position, velocity, and torque limits.
    ctx.model.clampPosition(ctx.q_des);
    ctx.model.clampVelocity(ctx.dq_des);
    ctx.model.clampTorque(ctx.tau_ff);

    for (int i = 0; i < n; ++i) {
        ctx.motor_cmd.position[i] = static_cast<float>(ctx.q_des[i]);
        ctx.motor_cmd.velocity[i] = static_cast<float>(ctx.dq_des[i]);
        ctx.motor_cmd.kp[i] = static_cast<float>(ctx.kp_default[i]);
        ctx.motor_cmd.kd[i] = static_cast<float>(ctx.kd_default[i]);
        ctx.motor_cmd.torque[i] = static_cast<float>(ctx.tau_ff[i]);
    }
}

int main(int argc, char** argv) {
    std::signal(SIGINT, onSignal);
    std::signal(SIGTERM, onSignal);

    std::string robot_cfg_file = "config/robot.yaml";
    std::string motors_cfg_file = "config/motors.yaml";
    if (argc > 1) {
        robot_cfg_file = argv[1];
    }
    if (argc > 2) {
        motors_cfg_file = argv[2];
    }

    ControlContext ctx;
    if (!ctx.lcm.good()) {
        std::cerr << "motion_control_node: LCM init failed" << std::endl;
        return -1;
    }

    if (!cerebellum::core::loadRobotConfig(robot_cfg_file, ctx.robot_config)) {
        std::cerr << "motion_control_node: failed to load " << robot_cfg_file << std::endl;
        return -1;
    }
    if (!ctx.model.loadFromUrdf(ctx.robot_config.model)) {
        std::cerr << "motion_control_node: failed to load URDF '"
                  << ctx.robot_config.model.urdf_path << "'" << std::endl;
        return -1;
    }

    const int n = ctx.model.numActuatedJoints();
    ctx.q_curr = Eigen::VectorXd::Zero(n);
    ctx.q_des = Eigen::VectorXd::Zero(n);
    ctx.dq_des = Eigen::VectorXd::Zero(n);
    ctx.tau_ff = Eigen::VectorXd::Zero(n);
    ctx.kp_default = Eigen::VectorXd::Constant(n, 50.0);
    ctx.kd_default = Eigen::VectorXd::Constant(n, 2.0);

    // Optional: load per-motor default PD gains from motors.yaml
    if (cerebellum::core::loadRobotConfig(motors_cfg_file, ctx.motor_config)) {
        const int nm = std::min<int>(n, static_cast<int>(ctx.motor_config.motors.size()));
        for (int i = 0; i < nm; ++i) {
            ctx.kp_default[i] = ctx.motor_config.motors[i].kp_default;
            ctx.kd_default[i] = ctx.motor_config.motors[i].kd_default;
        }
    }

    ctx.lcm.subscribeFunction("RL_ACTION", &actionHandler, &ctx);
    ctx.lcm.subscribeFunction("JOINT_STATE", &jointHandler, &ctx);
    ctx.lcm.subscribeFunction("IMU", &imuHandler, &ctx);

    std::cout << "motion_control_node started (urdf=" << ctx.robot_config.model.urdf_path
              << ", gravity_comp=" << (ctx.robot_config.enable_gravity_comp ? "on" : "off")
              << ")" << std::endl;

    while (!g_stop) {
        auto start = std::chrono::steady_clock::now();

        ctx.lcm.handleTimeout(0);

        if (ctx.action_ready) {
            computeMotorCommand(ctx);
            ctx.motor_cmd.utime = std::chrono::duration_cast<std::chrono::microseconds>(
                                      std::chrono::steady_clock::now().time_since_epoch())
                                      .count();
            ctx.lcm.publish("MOTOR_CMD", &ctx.motor_cmd);
        }

        std::this_thread::sleep_until(start + std::chrono::microseconds(1000)); // 1kHz
    }

    return 0;
}
