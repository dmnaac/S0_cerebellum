#pragma once

#include "core/state.hpp"

#include <Eigen/Core>

namespace cerebellum {
namespace core {

// Safe initial / emergency-reset state.
// Outputs pure viscous damping (kp = 0, kd = damping_kd, dq_des = 0) when damping_kd > 0,
// or zero torque when damping_kd <= 0, while tracking live joint_position in desired_position
// so transitions into StaticState start smoothly from the robot's measured posture.
class PassiveState : public State {
public:
    PassiveState(const std::string& name, float damping_kd, float wheel_kd,
                 float transition_duration);

    bool computeOutput(const StateData& data, StateOutput& output) override;

    float getTransitionDuration() const override { return transition_duration_; }

    static std::unique_ptr<State> createFromConfig(const YAML::Node& config);

private:
    float damping_kd_;
    float wheel_kd_;
    float transition_duration_;
};

} // namespace core
} // namespace cerebellum
