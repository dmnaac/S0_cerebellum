#pragma once

#include "core/state.hpp"

#include <Eigen/Core>

namespace cerebellum {
namespace core {

// Wheeled-legged differential drive state:
// Leg joints hold target_position in POSITION_PD mode while continuous wheel joints
// track differential-drive angular velocities omega_i = (vx - y_i * yaw_rate) / r_i
// in VELOCITY mode. On a point-foot quadruped (no wheels), safely holds target_position.
class WheelDriveState : public State {
public:
    WheelDriveState(const std::string& name, const Eigen::VectorXf& target_position,
                    float kp, float kd, float wheel_kd, float transition_duration);

    bool computeOutput(const StateData& data, StateOutput& output) override;

    float getTransitionDuration() const override { return transition_duration_; }

    static std::unique_ptr<State> createFromConfig(const YAML::Node& config);

private:
    Eigen::VectorXf target_position_;
    float kp_;
    float kd_;
    float wheel_kd_;
    float transition_duration_;
};

} // namespace core
} // namespace cerebellum
