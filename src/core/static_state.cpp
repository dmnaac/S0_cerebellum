#include "core/static_state.hpp"

#include <algorithm>
#include <vector>

namespace cerebellum {
namespace core {

StaticState::StaticState(const std::string& name, const Eigen::VectorXf& target_position,
                         float kp, float kd, float wheel_kd, float transition_duration)
    : State(name, StateType::STATIC),
      target_position_(target_position),
      kp_(kp),
      kd_(kd),
      wheel_kd_(wheel_kd),
      transition_duration_(transition_duration) {}

bool StaticState::computeOutput(const StateData& data, StateOutput& output) {
    const int n = (data.joint_position.size() > 0)
                      ? static_cast<int>(data.joint_position.size())
                      : static_cast<int>(target_position_.size());

    output.desired_position = Eigen::VectorXf::Zero(n);
    output.desired_velocity = Eigen::VectorXf::Zero(n);
    output.desired_torque = Eigen::VectorXf::Zero(n);
    output.raw_action = Eigen::VectorXf::Zero(n);
    output.kp = Eigen::VectorXf::Constant(n, kp_);
    output.kd = Eigen::VectorXf::Constant(n, kd_);
    output.control_mode.assign(n, JointControlMode::POSITION_PD);

    const int nt = std::min<int>(n, static_cast<int>(target_position_.size()));
    for (int i = 0; i < n; ++i) {
        const bool is_wheel = (i < static_cast<int>(data.joint_is_wheel.size())) &&
                              data.joint_is_wheel[i];
        if (is_wheel) {
            output.control_mode[i] = JointControlMode::VELOCITY;
            output.desired_position(i) = 0.0f;
            output.desired_velocity(i) = 0.0f;
            output.kp(i) = 0.0f;
            output.kd(i) = wheel_kd_;
        } else if (i < nt) {
            output.desired_position(i) = target_position_(i);
        }
    }

    output.action = output.desired_position;
    output.is_valid = true;
    return true;
}

std::unique_ptr<State> StaticState::createFromConfig(const YAML::Node& config) {
    std::string name = config["name"].as<std::string>();
    auto pos_vec = config["target_position"].as<std::vector<float>>();
    Eigen::VectorXf target(pos_vec.size());
    for (size_t i = 0; i < pos_vec.size(); ++i) {
        target(i) = pos_vec[i];
    }
    float kp = config["kp"].as<float>(50.0f);
    float kd = config["kd"].as<float>(2.0f);
    float wheel_kd = config["wheel_kd"].as<float>(kd);
    float transition = config["transition_duration"].as<float>(0.5f);

    return std::make_unique<StaticState>(name, target, kp, kd, wheel_kd, transition);
}

} // namespace core
} // namespace cerebellum
