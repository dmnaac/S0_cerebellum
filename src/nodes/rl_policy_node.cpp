#include <lcm/lcm-cpp.hpp>
#include <quad/rl_action_t.hpp>
#include <quad/robot_state_t.hpp>
#include <quad/safety_status_t.hpp>
#include <quad/state_status_t.hpp>
#include <quad/user_cmd_t.hpp>

#include "core/robot_config.hpp"
#include "core/robot_model.hpp"
#include "core/rt_utils.hpp"
#include "core/state_context.hpp"
#include "core/state_machine.hpp"
#include "rl/onnx_policy.hpp"
#include "rl/policy_model.hpp"
#include "utils/config_parser.hpp"

#include <Eigen/Core>
#include <Eigen/Geometry>
#include <algorithm>
#include <chrono>
#include <csignal>
#include <filesystem>
#include <iostream>
#include <memory>
#include <string>

namespace {

volatile std::sig_atomic_t g_stop = 0;

void onSignal(int) {
    g_stop = 1;
}

std::string resolvePolicyPath(const std::string& states_cfg_path, const std::string& p) {
    if (p.empty()) return p;
    namespace fs = std::filesystem;
    fs::path fp(p);
    if (fp.is_absolute() || fs::exists(fp)) return fp.string();
    fs::path cfg_dir = fs::path(states_cfg_path).parent_path();
    if (!cfg_dir.empty()) {
        if (fs::exists(cfg_dir / fp)) return (cfg_dir / fp).string();
        fs::path root = cfg_dir.parent_path();
        if (!root.empty() && fs::exists(root / fp)) return (root / fp).string();
    }
    return p;
}

} // namespace

struct PolicyContext {
    lcm::LCM lcm;
    quad::robot_state_t robot_state{};
    quad::user_cmd_t latest_cmd{};
    quad::safety_status_t latest_safety{};
    quad::rl_action_t action{};
    quad::state_status_t state_status{};

    std::unique_ptr<cerebellum::core::StateMachine> state_machine;
    cerebellum::core::StateData state_data;
    cerebellum::core::RobotConfig robot_config;
    cerebellum::core::RobotModel model;
    Eigen::VectorXd action_pos_clamped;
    Eigen::VectorXd action_vel_clamped;
    Eigen::VectorXd action_tau_clamped;
    Eigen::VectorXf last_raw_action;

    bool state_ready = false;
    bool cmd_ready = false;
    bool safety_estop = false;
    int64_t last_update_time = 0;
};

void robotStateHandler(const lcm::ReceiveBuffer* /*rbuf*/, const std::string& /*channel*/,
                       const quad::robot_state_t* msg, PolicyContext* ctx) {
    ctx->robot_state = *msg;
    ctx->state_ready = true;
}

void userCmdHandler(const lcm::ReceiveBuffer* /*rbuf*/, const std::string& /*channel*/,
                    const quad::user_cmd_t* msg, PolicyContext* ctx) {
    ctx->latest_cmd = *msg;
    ctx->cmd_ready = true;

    if (!ctx->state_machine) return;

    if (msg->e_stop || ctx->safety_estop) {
        ctx->state_machine->requestState("passive", ctx->state_data);
    } else if (!msg->state_name.empty()) {
        ctx->state_machine->requestState(msg->state_name, ctx->state_data);
    }
}

void safetyHandler(const lcm::ReceiveBuffer* /*rbuf*/, const std::string& /*channel*/,
                   const quad::safety_status_t* msg, PolicyContext* ctx) {
    ctx->latest_safety = *msg;
    ctx->safety_estop = msg->e_stop;
    if (msg->e_stop && ctx->state_machine) {
        ctx->state_machine->requestState("passive", ctx->state_data);
    }
}

void updateStateData(PolicyContext& ctx) {
    auto& data = ctx.state_data;
    const int n = ctx.model.numActuatedJoints();
    const int jn = std::min<int>(n, std::max(0, ctx.robot_state.joints.num_joints));

    if (data.joint_position.size() != n) data.joint_position = Eigen::VectorXf::Zero(n);
    if (data.joint_velocity.size() != n) data.joint_velocity = Eigen::VectorXf::Zero(n);
    for (int i = 0; i < n; ++i) {
        data.joint_position(i) =
            (i < jn && i < static_cast<int>(ctx.robot_state.joints.position.size()))
                ? ctx.robot_state.joints.position[i]
                : 0.0f;
        data.joint_velocity(i) =
            (i < jn && i < static_cast<int>(ctx.robot_state.joints.velocity.size()))
                ? ctx.robot_state.joints.velocity[i]
                : 0.0f;
    }

    // Projected gravity in base frame from trunk-aligned IMU quaternion [w, x, y, z]
    Eigen::Quaterniond base_quat(ctx.robot_state.imu.quaternion[0],
                                 ctx.robot_state.imu.quaternion[1],
                                 ctx.robot_state.imu.quaternion[2],
                                 ctx.robot_state.imu.quaternion[3]);
    data.gravity_vector =
        cerebellum::core::RobotModel::projectedGravity(base_quat).cast<float>();

    data.angular_velocity = Eigen::Map<const Eigen::Vector3f>(ctx.robot_state.imu.gyro);
    data.command = Eigen::Vector3f(ctx.latest_cmd.vx, ctx.latest_cmd.vy, ctx.latest_cmd.yaw_rate);
    data.previous_action = ctx.last_raw_action;

    auto now = std::chrono::steady_clock::now();
    int64_t now_us = std::chrono::duration_cast<std::chrono::microseconds>(
                         now.time_since_epoch())
                         .count();
    data.utime = now_us;
    data.dt = ctx.last_update_time > 0
                  ? static_cast<float>(now_us - ctx.last_update_time) / 1e6f
                  : static_cast<float>(1.0 / std::max(1.0, ctx.robot_config.policy_frequency));
    ctx.last_update_time = now_us;
}

void publishAction(PolicyContext& ctx, const cerebellum::core::StateOutput& output) {
    const int n = ctx.model.numActuatedJoints();
    ctx.action.utime = std::chrono::duration_cast<std::chrono::microseconds>(
                           std::chrono::steady_clock::now().time_since_epoch())
                           .count();

    for (int i = 0; i < n; ++i) {
        ctx.action_pos_clamped[i] =
            (i < output.desired_position.size()) ? static_cast<double>(output.desired_position(i)) : 0.0;
        ctx.action_vel_clamped[i] =
            (i < output.desired_velocity.size()) ? static_cast<double>(output.desired_velocity(i)) : 0.0;
        ctx.action_tau_clamped[i] =
            (i < output.desired_torque.size()) ? static_cast<double>(output.desired_torque(i)) : 0.0;
    }

    if (ctx.model.isLoaded()) {
        ctx.model.clampPosition(ctx.action_pos_clamped);
        ctx.model.clampVelocity(ctx.action_vel_clamped);
        ctx.model.clampTorque(ctx.action_tau_clamped);
    }

    for (int i = 0; i < n; ++i) {
        ctx.action.position_offset[i] = static_cast<float>(ctx.action_pos_clamped[i]);
        ctx.action.velocity[i] = static_cast<float>(ctx.action_vel_clamped[i]);
        ctx.action.torque[i] = static_cast<float>(ctx.action_tau_clamped[i]);
        ctx.action.kp[i] = (i < output.kp.size()) ? output.kp(i) : 0.0f;
        ctx.action.kd[i] = (i < output.kd.size()) ? output.kd(i) : 0.0f;
        ctx.action.control_mode[i] =
            (i < static_cast<int>(output.control_mode.size()))
                ? static_cast<int8_t>(output.control_mode[i])
                : static_cast<int8_t>(ctx.model.isWheelJoint(i)
                                          ? cerebellum::core::JointControlMode::VELOCITY
                                          : cerebellum::core::JointControlMode::POSITION_PD);
        if (i < output.raw_action.size()) {
            ctx.last_raw_action(i) = output.raw_action(i);
        }
    }

    ctx.lcm.publish("RL_ACTION", &ctx.action);
}

void publishStateStatus(PolicyContext& ctx) {
    if (!ctx.state_machine) return;

    ctx.state_status.utime = std::chrono::duration_cast<std::chrono::microseconds>(
                                 std::chrono::steady_clock::now().time_since_epoch())
                                 .count();
    ctx.state_status.current_state = ctx.state_machine->getCurrentState();
    ctx.state_status.target_state = ctx.state_machine->getCurrentState();
    ctx.state_status.in_transition = ctx.state_machine->isTransitioning();
    ctx.state_status.transition_progress = ctx.state_machine->getTransitionProgress();
    ctx.lcm.publish("STATE_STATUS", &ctx.state_status);
}

void loadConfiguredPolicies(const YAML::Node& root,
                            const std::string& states_cfg_path,
                            cerebellum::core::StateMachine& sm) {
    if (!root["policies"]) return;
    for (const auto& entry : root["policies"]) {
        const std::string name = entry["name"].as<std::string>("default");
        const std::string backend = entry["backend"].as<std::string>("onnx");
        if (backend != "onnx") {
            std::cerr << "rl_policy_node: unsupported policy backend '" << backend
                      << "' for '" << name << "'" << std::endl;
            continue;
        }
        auto policy = std::make_unique<cerebellum::rl::OnnxPolicy>();
        bool ok = false;
        if (entry["encoder_path"] && entry["actor_path"]) {
            ok = policy->loadDual(
                resolvePolicyPath(states_cfg_path, entry["encoder_path"].as<std::string>()),
                resolvePolicyPath(states_cfg_path, entry["actor_path"].as<std::string>()));
        } else if (entry["path"]) {
            ok = policy->load(resolvePolicyPath(states_cfg_path, entry["path"].as<std::string>()));
        }
        if (ok) {
            sm.registerPolicy(name, std::move(policy));
        } else {
            std::cerr << "rl_policy_node: failed to load policy '" << name
                      << "' (gait states using it will fall back to default_action)" << std::endl;
        }
    }
}

int main(int argc, char** argv) {
    std::signal(SIGINT, onSignal);
    std::signal(SIGTERM, onSignal);

    PolicyContext ctx;
    if (!ctx.lcm.good()) {
        std::cerr << "rl_policy_node: LCM init failed" << std::endl;
        return -1;
    }

    std::string states_config = "config/states.yaml";
    std::string robot_config = "config/robot.yaml";
    if (argc > 1) {
        states_config = argv[1];
    }
    if (argc > 2) {
        robot_config = argv[2];
    }

    cerebellum::utils::ConfigParser parser(states_config);
    if (!parser.load()) {
        std::cerr << "rl_policy_node: failed to load " << states_config << std::endl;
        return -1;
    }

    if (!cerebellum::core::loadRobotConfig(robot_config, ctx.robot_config)) {
        std::cerr << "rl_policy_node: failed to load " << robot_config << std::endl;
        return -1;
    }

    if (!ctx.model.loadFromUrdf(ctx.robot_config.model)) {
        std::cerr << "rl_policy_node: failed to load URDF '"
                  << ctx.robot_config.model.urdf_path << "'" << std::endl;
        return -1;
    }

    const int n = ctx.model.numActuatedJoints();
    ctx.action_pos_clamped = Eigen::VectorXd::Zero(n);
    ctx.action_vel_clamped = Eigen::VectorXd::Zero(n);
    ctx.action_tau_clamped = Eigen::VectorXd::Zero(n);
    ctx.last_raw_action = Eigen::VectorXf::Zero(n);

    // Populate static robot morphology metadata into StateData once
    ctx.state_data.robot_type = ctx.model.robotType();
    ctx.state_data.joint_position = Eigen::VectorXf::Zero(n);
    ctx.state_data.joint_velocity = Eigen::VectorXf::Zero(n);
    ctx.state_data.previous_action = Eigen::VectorXf::Zero(n);
    ctx.state_data.default_position = Eigen::VectorXf::Zero(n);
    if (ctx.robot_config.default_stand_position.size() > 0) {
        const int nd = std::min<int>(n, static_cast<int>(ctx.robot_config.default_stand_position.size()));
        ctx.state_data.default_position.head(nd) =
            ctx.robot_config.default_stand_position.head(nd).cast<float>();
    }
    ctx.state_data.joint_is_wheel.resize(n);
    ctx.state_data.wheel_radii.resize(n);
    ctx.state_data.joint_nominal_y.resize(n);
    for (int i = 0; i < n; ++i) {
        ctx.state_data.joint_is_wheel[i] = ctx.model.isWheelJoint(i);
        ctx.state_data.wheel_radii[i] = static_cast<float>(ctx.model.getWheelRadius(i));
        ctx.state_data.joint_nominal_y[i] = static_cast<float>(ctx.model.getJointNominalYInBase(i));
    }

    // Pre-size RL_ACTION message vectors
    ctx.action.num_joints = n;
    ctx.action.position_offset.assign(n, 0.0f);
    ctx.action.velocity.assign(n, 0.0f);
    ctx.action.kp.assign(n, 0.0f);
    ctx.action.kd.assign(n, 0.0f);
    ctx.action.torque.assign(n, 0.0f);
    ctx.action.control_mode.assign(n, 0);

    ctx.state_machine = std::make_unique<cerebellum::core::StateMachine>(parser.getRoot());
    loadConfiguredPolicies(parser.getRoot(), states_config, *ctx.state_machine);

    std::cout << "rl_policy_node: type="
              << cerebellum::core::robotTypeToString(ctx.model.robotType())
              << ", joints=" << n
              << ", wheels=" << ctx.model.numWheelJoints()
              << ", initial state=" << ctx.state_machine->getCurrentState()
              << ", onnx_runtime=" << (cerebellum::rl::OnnxPolicy::isAvailable() ? "enabled" : "off")
              << std::endl;

    ctx.lcm.subscribeFunction("ROBOT_STATE", &robotStateHandler, &ctx);
    ctx.lcm.subscribeFunction("USER_CMD", &userCmdHandler, &ctx);
    ctx.lcm.subscribeFunction("SAFETY_STATUS", &safetyHandler, &ctx);

    std::cout << "rl_policy_node started" << std::endl;

    cerebellum::core::RealtimeLoopTimer timer(ctx.robot_config.policy_frequency, "rl_policy_node");

    while (!g_stop) {
        timer.beginIteration();

        ctx.lcm.handleTimeout(0);

        if (ctx.state_ready && ctx.cmd_ready) {
            updateStateData(ctx);

            cerebellum::core::StateOutput output;
            if (ctx.state_machine->update(ctx.state_data, output)) {
                publishAction(ctx, output);
                publishStateStatus(ctx);
            }
        }

        timer.endIterationAndWait();
    }

    return 0;
}
