#include "core/passive_state.hpp"

#include <algorithm>

namespace cerebellum {
namespace core {

PassiveState::PassiveState(const std::string& name, float damping_kd, float wheel_kd,
                           float transition_duration)
    : State(name, StateType::PASSIVE),
      damping_kd_(damping_kd),
      wheel_kd_(wheel_kd),
      transition_duration_(transition_duration) {}

bool PassiveState::computeOutput(const StateData& data, StateOutput& output) {
    const int n = std::max<int>(static_cast<int>(data.joint_position.size()),
                                static_cast<int>(data.default_position.size()));

    output.desired_position = (data.joint_position.size() == n)
                                  ? data.joint_position
                                  : Eigen::VectorXf::Zero(n);
    output.desired_velocity = Eigen::VectorXf::Zero(n);
    output.desired_torque = Eigen::VectorXf::Zero(n);
    output.raw_action = Eigen::VectorXf::Zero(n);
    output.kp = Eigen::VectorXf::Zero(n);
    output.kd = Eigen::VectorXf::Zero(n);
    output.control_mode.assign(n, JointControlMode::TORQUE);

    for (int i = 0; i < n; ++i) {
        const bool is_wheel = (i < static_cast<int>(data.joint_is_wheel.size())) &&
                              data.joint_is_wheel[i];
        const float kd = is_wheel ? wheel_kd_ : damping_kd_;
        if (kd > 0.0f) {
            output.control_mode[i] = JointControlMode::VELOCITY;
            output.kd(i) = kd;
        } else {
            output.control_mode[i] = JointControlMode::TORQUE;
            output.kd(i) = 0.0f;
        }
        if (is_wheel) {
            output.desired_position(i) = 0.0f;
        }
    }

    output.action = output.desired_position;
    output.is_valid = true;
    return true;
}

std::unique_ptr<State> PassiveState::createFromConfig(const YAML::Node& config) {
    std::string name = config["name"].as<std::string>("passive");
    float damping_kd = config["damping_kd"].as<float>(config["kd"].as<float>(2.0f));
    float wheel_kd = config["wheel_kd"].as<float>(1.0f);
    float transition = config["transition_duration"].as<float>(0.2f);
    return std::make_unique<PassiveState>(name, damping_kd, wheel_kd, transition);
}

} // namespace core
} // namespace cerebellum
