#include "core/gait_state.hpp"

#include <algorithm>
#include <vector>

namespace cerebellum {
namespace core {

GaitState::GaitState(const std::string& name, int gait_id,
                     const std::string& policy_name,
                     const Eigen::VectorXf& default_action,
                     float kp, float kd, float wheel_kd,
                     float leg_action_scale, float wheel_action_scale,
                     float transition_duration)
    : State(name, StateType::GAIT),
      gait_id_(gait_id),
      policy_name_(policy_name),
      default_action_(default_action),
      kp_(kp),
      kd_(kd),
      wheel_kd_(wheel_kd),
      leg_action_scale_(leg_action_scale),
      wheel_action_scale_(wheel_action_scale),
      transition_duration_(transition_duration) {}

void GaitState::setPolicyModel(rl::PolicyModel* model) {
    policy_model_ = model;
}

bool GaitState::computeOutput(const StateData& data, StateOutput& output) {
    const int n = (data.joint_position.size() > 0)
                      ? static_cast<int>(data.joint_position.size())
                      : std::max<int>(static_cast<int>(data.default_position.size()),
                                      static_cast<int>(default_action_.size()));

    output.desired_position = Eigen::VectorXf::Zero(n);
    output.desired_velocity = Eigen::VectorXf::Zero(n);
    output.desired_torque = Eigen::VectorXf::Zero(n);
    output.raw_action = Eigen::VectorXf::Zero(n);
    output.kp = Eigen::VectorXf::Constant(n, kp_);
    output.kd = Eigen::VectorXf::Constant(n, kd_);
    output.control_mode.assign(n, JointControlMode::POSITION_PD);

    Eigen::VectorXf raw = Eigen::VectorXf::Zero(n);
    const int nd = std::min<int>(n, static_cast<int>(default_action_.size()));
    raw.head(nd) = default_action_.head(nd);

    if (policy_model_ != nullptr) {
        Eigen::VectorXf obs = buildObservation(data);
        Eigen::VectorXf policy_out;
        if (policy_model_->inference(obs, policy_out)) {
            const int np = std::min<int>(n, static_cast<int>(policy_out.size()));
            raw.head(np) = policy_out.head(np);
        }
    }

    output.raw_action = raw;
    const int n_def = static_cast<int>(data.default_position.size());

    for (int i = 0; i < n; ++i) {
        const bool is_wheel = (i < static_cast<int>(data.joint_is_wheel.size())) &&
                              data.joint_is_wheel[i];
        if (is_wheel) {
            output.control_mode[i] = JointControlMode::VELOCITY;
            output.desired_position(i) = 0.0f;
            output.desired_velocity(i) = wheel_action_scale_ * raw(i);
            output.kp(i) = 0.0f;
            output.kd(i) = wheel_kd_;
        } else {
            const float def_q = (i < n_def) ? data.default_position(i) : 0.0f;
            output.control_mode[i] = JointControlMode::POSITION_PD;
            output.desired_position(i) = def_q + leg_action_scale_ * raw(i);
            output.desired_velocity(i) = 0.0f;
            output.kp(i) = kp_;
            output.kd(i) = kd_;
        }
    }

    output.action = output.desired_position;
    output.is_valid = true;
    return true;
}

Eigen::VectorXf GaitState::buildObservation(const StateData& data) const {
    const int n = static_cast<int>(data.joint_position.size());
    // Layout: gravity(3) + command(3) + ang_vel(3) + q(n) + dq(n) + prev_action(n) + gait_id(1)
    // 12-DOF quadruped -> 46 dims; 16-DOF wheeled-legged -> 58 dims (wheel angles zeroed).
    const int obs_dim = 3 + 3 + 3 + 3 * n + 1;
    Eigen::VectorXf obs = Eigen::VectorXf::Zero(obs_dim);
    int idx = 0;

    for (int i = 0; i < 3; ++i) obs(idx++) = data.gravity_vector(i);
    for (int i = 0; i < 3; ++i) obs(idx++) = data.command(i);
    for (int i = 0; i < 3; ++i) obs(idx++) = data.angular_velocity(i);

    for (int i = 0; i < n; ++i) {
        const bool is_wheel = (i < static_cast<int>(data.joint_is_wheel.size())) &&
                              data.joint_is_wheel[i];
        // Mask unbounded continuous wheel angles so policies don't see drifting wheel phase.
        obs(idx++) = is_wheel ? 0.0f : data.joint_position(i);
    }

    const int nv = static_cast<int>(data.joint_velocity.size());
    for (int i = 0; i < n; ++i) {
        obs(idx++) = (i < nv) ? data.joint_velocity(i) : 0.0f;
    }

    const int np = static_cast<int>(data.previous_action.size());
    for (int i = 0; i < n; ++i) {
        obs(idx++) = (i < np) ? data.previous_action(i) : 0.0f;
    }

    obs(idx++) = static_cast<float>(gait_id_);
    return obs;
}

std::unique_ptr<State> GaitState::createFromConfig(const YAML::Node& config) {
    std::string name = config["name"].as<std::string>();
    int gait_id = config["gait_id"].as<int>();
    std::string policy_name = config["policy"].as<std::string>("default");
    float kp = config["kp"].as<float>(50.0f);
    float kd = config["kd"].as<float>(2.0f);
    float wheel_kd = config["wheel_kd"].as<float>(1.5f);
    float leg_action_scale = config["leg_action_scale"].as<float>(1.0f);
    float wheel_action_scale = config["wheel_action_scale"].as<float>(1.0f);
    float transition = config["transition_duration"].as<float>(0.3f);

    Eigen::VectorXf default_action;
    if (config["default_action"]) {
        auto vec = config["default_action"].as<std::vector<float>>();
        default_action.resize(static_cast<int>(vec.size()));
        for (size_t i = 0; i < vec.size(); ++i) {
            default_action(static_cast<int>(i)) = vec[i];
        }
    } else {
        default_action = Eigen::VectorXf::Zero(12);
    }

    return std::make_unique<GaitState>(name, gait_id, policy_name, default_action,
                                       kp, kd, wheel_kd,
                                       leg_action_scale, wheel_action_scale,
                                       transition);
}

} // namespace core
} // namespace cerebellum
