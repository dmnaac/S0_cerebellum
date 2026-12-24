#pragma once

#include "core/state.hpp"
#include "rl/policy_model.hpp"

#include <array>
#include <memory>
#include <string>
#include <vector>

namespace cerebellum {
namespace core {

struct GaitPolicyParams {
    float kp = 50.0f;
    float kd = 2.0f;
    float wheel_kd = 1.5f;
    float ang_vel_scale = 1.0f;
    float dof_pos_scale = 1.0f;
    float dof_vel_scale = 1.0f;
    std::array<float, 3> cmd_scale = {1.0f, 1.0f, 1.0f};
    float leg_action_scale = 1.0f;
    float wheel_action_scale = 1.0f;
    float action_clip = 0.0f;             // > 0 clips raw policy actions to [-clip, +clip]
    bool use_relative_joint_pos = true;   // feed (q - default_position) for leg joints
    bool wrap_wheel_position = false;     // false: mask wheel angle to 0; true: wrap to [-2pi, 2pi]
    bool include_gait_id = true;          // append gait_id scalar to obs (46/58 vs 45/57 dims)
    // Optional mapping: policy_to_hw_index[policy_idx] = canonical_hw_idx. Empty = identity.
    std::vector<int> policy_to_hw_index;
};

// Dynamic gait state: crawl, walk, trot, pace, bound, gallop.
// Supports both point-foot quadruped (N revolute legs -> POSITION_PD) and
// wheeled-legged robots (leg joints -> POSITION_PD, wheel joints -> VELOCITY).
class GaitState : public State {
public:
    GaitState(const std::string& name, int gait_id,
              const std::string& policy_name,
              const Eigen::VectorXf& default_action,
              const GaitPolicyParams& params,
              float transition_duration);

    void onEnter(const StateData& data, const std::string& prev_state) override;
    bool computeOutput(const StateData& data, StateOutput& output) override;

    float getTransitionDuration() const override { return transition_duration_; }
    const std::string& getPolicyName() const { return policy_name_; }

    void setPolicyModel(rl::PolicyModel* model);

    // Exposed for unit testing observation packing / scaling / remapping.
    Eigen::VectorXf buildObservation(const StateData& data) const;

    static std::unique_ptr<State> createFromConfig(const YAML::Node& config);

private:
    int gait_id_;
    std::string policy_name_;
    Eigen::VectorXf default_action_;
    GaitPolicyParams params_;
    float transition_duration_;
    rl::PolicyModel* policy_model_ = nullptr;
};

} // namespace core
} // namespace cerebellum
