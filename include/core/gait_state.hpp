#pragma once

#include "core/state.hpp"
#include "rl/policy_model.hpp"

#include <memory>
#include <string>

namespace cerebellum {
namespace core {

// Dynamic gait state: crawl, walk, trot, pace, bound, gallop.
// Supports both point-foot quadruped (N revolute legs -> POSITION_PD) and
// wheeled-legged robots (leg joints -> POSITION_PD, wheel joints -> VELOCITY).
class GaitState : public State {
public:
    GaitState(const std::string& name, int gait_id,
              const std::string& policy_name,
              const Eigen::VectorXf& default_action,
              float kp, float kd, float wheel_kd,
              float leg_action_scale, float wheel_action_scale,
              float transition_duration);

    bool computeOutput(const StateData& data, StateOutput& output) override;

    float getTransitionDuration() const override { return transition_duration_; }

    const std::string& getPolicyName() const { return policy_name_; }

    // Set the policy model (bound by StateMachine according to policy_name_)
    void setPolicyModel(rl::PolicyModel* model);

    static std::unique_ptr<State> createFromConfig(const YAML::Node& config);

private:
    int gait_id_;
    std::string policy_name_;
    Eigen::VectorXf default_action_;
    float kp_;
    float kd_;
    float wheel_kd_;
    float leg_action_scale_;
    float wheel_action_scale_;
    float transition_duration_;
    rl::PolicyModel* policy_model_ = nullptr;

    Eigen::VectorXf buildObservation(const StateData& data) const;
};

} // namespace core
} // namespace cerebellum
