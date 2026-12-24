#pragma once

#include "core/state.hpp"

#include <Eigen/Core>

namespace cerebellum {
namespace core {

// Static posture state: stand, crouch, lie, lock, etc.
// On entry, latches live measured joint positions and generates a smooth minimum-jerk
// trajectory (with analytical velocity feedforward) to target_position so hardware never
// snaps instantaneously. On wheeled-legged robots, wheel joints actively brake (dq = 0).
class StaticState : public State {
public:
    StaticState(const std::string& name, const Eigen::VectorXf& target_position,
                float kp, float kd, float wheel_kd, float transition_duration);

    void onEnter(const StateData& data, const std::string& prev_state) override;
    bool computeOutput(const StateData& data, StateOutput& output) override;

    float getTransitionDuration() const override { return transition_duration_; }

    static std::unique_ptr<State> createFromConfig(const YAML::Node& config);

private:
    Eigen::VectorXf target_position_;   // N-dim absolute joint target
    Eigen::VectorXf initial_position_;  // Latched measured posture on entry
    bool has_initial_ = false;
    float elapsed_time_ = 0.0f;
    float kp_;
    float kd_;
    float wheel_kd_;
    float transition_duration_;
};

} // namespace core
} // namespace cerebellum
