#include "core/gait_state.hpp"

#include <algorithm>
#include <cmath>
#include <vector>

namespace cerebellum {
namespace core {

namespace {

constexpr float kTwoPi = 6.28318530717958647692f;

float wrapToTwoPi(float angle) {
    float r = std::fmod(angle, kTwoPi);
    if (r > kTwoPi) r -= kTwoPi;
    if (r < -kTwoPi) r += kTwoPi;
    return r;
}

} // namespace

GaitState::GaitState(const std::string& name, int gait_id,
                     const std::string& policy_name,
                     const Eigen::VectorXf& default_action,
                     const GaitPolicyParams& params,
                     float transition_duration)
    : State(name, StateType::GAIT),
      gait_id_(gait_id),
      policy_name_(policy_name),
      default_action_(default_action),
      params_(params),
      transition_duration_(transition_duration) {}

void GaitState::setPolicyModel(rl::PolicyModel* model) {
    policy_model_ = model;
}

void GaitState::onEnter(const StateData& /*data*/, const std::string& /*prev_state*/) {
    if (policy_model_ != nullptr) {
        policy_model_->reset();
    }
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
    output.kp = Eigen::VectorXf::Constant(n, params_.kp);
    output.kd = Eigen::VectorXf::Constant(n, params_.kd);
    output.control_mode.assign(n, JointControlMode::POSITION_PD);

    // raw_hw holds actions in canonical hardware joint order.
    Eigen::VectorXf raw_hw = Eigen::VectorXf::Zero(n);
    const int nd = std::min<int>(n, static_cast<int>(default_action_.size()));
    raw_hw.head(nd) = default_action_.head(nd);

    if (policy_model_ != nullptr) {
        Eigen::VectorXf obs = buildObservation(data);
        Eigen::VectorXf policy_out;
        if (policy_model_->inference(obs, policy_out)) {
            const bool use_remap =
                static_cast<int>(params_.policy_to_hw_index.size()) == policy_out.size();
            for (int p = 0; p < policy_out.size(); ++p) {
                float a = policy_out(p);
                if (params_.action_clip > 0.0f) {
                    a = std::clamp(a, -params_.action_clip, params_.action_clip);
                }
                const int hw_idx = use_remap ? params_.policy_to_hw_index[p] : p;
                if (hw_idx >= 0 && hw_idx < n) {
                    raw_hw(hw_idx) = a;
                }
            }
        }
    }

    output.raw_action = raw_hw;
    const int n_def = static_cast<int>(data.default_position.size());

    for (int i = 0; i < n; ++i) {
        const bool is_wheel = (i < static_cast<int>(data.joint_is_wheel.size())) &&
                              data.joint_is_wheel[i];
        if (is_wheel) {
            output.control_mode[i] = JointControlMode::VELOCITY;
            output.desired_position(i) = 0.0f;
            output.desired_velocity(i) = params_.wheel_action_scale * raw_hw(i);
            output.kp(i) = 0.0f;
            output.kd(i) = params_.wheel_kd;
        } else {
            const float def_q = (i < n_def) ? data.default_position(i) : 0.0f;
            output.control_mode[i] = JointControlMode::POSITION_PD;
            output.desired_position(i) = def_q + params_.leg_action_scale * raw_hw(i);
            output.desired_velocity(i) = 0.0f;
            output.kp(i) = params_.kp;
            output.kd(i) = params_.kd;
        }
    }

    output.action = output.desired_position;
    output.is_valid = true;
    return true;
}

Eigen::VectorXf GaitState::buildObservation(const StateData& data) const {
    const int n = static_cast<int>(data.joint_position.size());
    const bool use_remap = static_cast<int>(params_.policy_to_hw_index.size()) == n;
    auto hwOf = [&](int p) -> int {
        const int idx = use_remap ? params_.policy_to_hw_index[p] : p;
        return (idx >= 0 && idx < n) ? idx : p;
    };

    // Layout: gravity(3) + cmd(3) + ang_vel(3) + q(n) + dq(n) + prev_action(n) [+ gait_id(1)]
    const int obs_dim = 9 + 3 * n + (params_.include_gait_id ? 1 : 0);
    Eigen::VectorXf obs = Eigen::VectorXf::Zero(obs_dim);
    int idx = 0;

    for (int i = 0; i < 3; ++i) obs(idx++) = data.gravity_vector(i);
    for (int i = 0; i < 3; ++i) obs(idx++) = data.command(i) * params_.cmd_scale[i];
    for (int i = 0; i < 3; ++i) obs(idx++) = data.angular_velocity(i) * params_.ang_vel_scale;

    const int n_def = static_cast<int>(data.default_position.size());
    for (int p = 0; p < n; ++p) {
        const int hw = hwOf(p);
        const bool is_wheel = (hw < static_cast<int>(data.joint_is_wheel.size())) &&
                              data.joint_is_wheel[hw];
        if (is_wheel) {
            obs(idx++) = params_.wrap_wheel_position
                             ? wrapToTwoPi(data.joint_position(hw)) * params_.dof_pos_scale
                             : 0.0f;
        } else {
            const float def_q =
                (params_.use_relative_joint_pos && hw < n_def) ? data.default_position(hw) : 0.0f;
            obs(idx++) = (data.joint_position(hw) - def_q) * params_.dof_pos_scale;
        }
    }

    const int nv = static_cast<int>(data.joint_velocity.size());
    for (int p = 0; p < n; ++p) {
        const int hw = hwOf(p);
        obs(idx++) = (hw < nv ? data.joint_velocity(hw) : 0.0f) * params_.dof_vel_scale;
    }

    const int np = static_cast<int>(data.previous_action.size());
    for (int p = 0; p < n; ++p) {
        const int hw = hwOf(p);
        obs(idx++) = (hw < np) ? data.previous_action(hw) : 0.0f;
    }

    if (params_.include_gait_id) {
        obs(idx++) = static_cast<float>(gait_id_);
    }
    return obs;
}

std::unique_ptr<State> GaitState::createFromConfig(const YAML::Node& config) {
    std::string name = config["name"].as<std::string>();
    int gait_id = config["gait_id"].as<int>();
    std::string policy_name = config["policy"].as<std::string>("default");
    float transition = config["transition_duration"].as<float>(0.3f);

    GaitPolicyParams params;
    params.kp = config["kp"].as<float>(params.kp);
    params.kd = config["kd"].as<float>(params.kd);
    params.wheel_kd = config["wheel_kd"].as<float>(params.wheel_kd);
    params.ang_vel_scale = config["ang_vel_scale"].as<float>(params.ang_vel_scale);
    params.dof_pos_scale = config["dof_pos_scale"].as<float>(params.dof_pos_scale);
    params.dof_vel_scale = config["dof_vel_scale"].as<float>(params.dof_vel_scale);
    if (config["cmd_scale"] && config["cmd_scale"].size() == 3) {
        for (int i = 0; i < 3; ++i) {
            params.cmd_scale[i] = config["cmd_scale"][i].as<float>();
        }
    }
    params.leg_action_scale = config["leg_action_scale"].as<float>(params.leg_action_scale);
    params.wheel_action_scale = config["wheel_action_scale"].as<float>(params.wheel_action_scale);
    params.action_clip = config["action_clip"].as<float>(params.action_clip);
    params.use_relative_joint_pos =
        config["use_relative_joint_pos"].as<bool>(params.use_relative_joint_pos);
    params.wrap_wheel_position =
        config["wrap_wheel_position"].as<bool>(params.wrap_wheel_position);
    params.include_gait_id = config["include_gait_id"].as<bool>(params.include_gait_id);
    if (config["policy_to_hw_index"]) {
        params.policy_to_hw_index = config["policy_to_hw_index"].as<std::vector<int>>();
    }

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
                                       params, transition);
}

} // namespace core
} // namespace cerebellum
