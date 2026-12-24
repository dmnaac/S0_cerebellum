#include "core/gait_state.hpp"
#include "core/passive_state.hpp"
#include "core/robot_config.hpp"
#include "core/state_context.hpp"
#include "core/state_machine.hpp"
#include "rl/policy_model.hpp"
#include "utils/config_parser.hpp"

#include <cmath>
#include <iostream>
#include <memory>
#include <string>

namespace {

int g_failures = 0;

void expect(bool cond, const std::string& msg) {
    if (!cond) {
        std::cerr << "[FAIL] " << msg << std::endl;
        ++g_failures;
    }
}

void expectNear(double a, double b, double tol, const std::string& msg) {
    if (std::abs(a - b) > tol) {
        std::cerr << "[FAIL] " << msg << " (got " << a << ", expected " << b
                  << ", tol " << tol << ")" << std::endl;
        ++g_failures;
    }
}

// Mock recurrent policy to verify GaitState scaling, clipping, remapping, and reset().
class MockPolicy : public cerebellum::rl::PolicyModel {
public:
    explicit MockPolicy(int n_act) { action_dim_ = n_act; }
    bool load(const std::string&) override { return true; }
    void reset() override { ++reset_count; }
    bool inference(const Eigen::VectorXf& obs, Eigen::VectorXf& action) override {
        last_obs = obs;
        action = Eigen::VectorXf::Constant(action_dim_, 2.0f);  // exceeds clip=0.5
        return true;
    }

    int reset_count = 0;
    Eigen::VectorXf last_obs;
};

} // namespace

int main() {
    // 1. Verify safe startup in 'passive' + smooth capture-on-entry minimum-jerk stand-up
    cerebellum::utils::ConfigParser parser("config/states.yaml");
    expect(parser.load(), "load config/states.yaml");
    if (!parser.load()) return 1;

    cerebellum::core::StateMachine sm(parser.getRoot());
    expect(sm.getCurrentState() == "passive", "initial state is passive");

    cerebellum::core::StateData data;
    data.joint_position = Eigen::VectorXf::Constant(12, 0.2f);  // folded initial pose
    data.joint_velocity = Eigen::VectorXf::Zero(12);
    data.previous_action = Eigen::VectorXf::Zero(12);
    data.default_position = Eigen::VectorXf::Zero(12);
    data.joint_is_wheel.assign(12, false);
    data.dt = 0.02f;

    cerebellum::core::StateOutput out;
    expect(sm.update(data, out) && out.is_valid, "passive state update");
    expectNear(out.kp[0], 0.0, 1e-6, "passive kp == 0");
    expect(out.control_mode[0] == cerebellum::core::JointControlMode::VELOCITY,
           "passive damping uses VELOCITY mode");
    expectNear(out.desired_position[0], 0.2, 1e-5, "passive tracks live joint_position");

    // Request stand: first tick must start smoothly near 0.2, NOT jump to stand target (0.7 / -1.4)!
    expect(sm.requestState("stand", data), "request transition passive -> stand");
    expect(sm.update(data, out) && out.is_valid, "stand first tick");
    expect(std::abs(out.desired_position[1] - 0.2f) < 0.05f,
           "stand first tick starts smoothly near captured q_init=0.2 (no step jump)");
    expect(out.desired_velocity[1] >= 0.0f, "stand ramp has positive velocity feedforward");

    // Advance past transition_duration (0.5s) -> reaches stand target [0.0, 0.7, -1.4]
    for (int k = 0; k < 40; ++k) {
        expect(sm.update(data, out), "stand ramp step");
    }
    expectNear(out.desired_position[0], 0.0, 1e-4, "stand reached LF_HIP=0.0");
    expectNear(out.desired_position[1], 0.7, 1e-4, "stand reached LF_THIGH=0.7");
    expectNear(out.desired_position[2], -1.4, 1e-4, "stand reached LF_CALF=-1.4");
    expectNear(out.desired_velocity[1], 0.0, 1e-4, "stand settled velocity == 0");

    // 2. Verify GaitState obs scaling, relative joint pos, action clipping, remapping, and reset()
    cerebellum::core::GaitPolicyParams gp;
    gp.kp = 60.0f;
    gp.kd = 2.5f;
    gp.wheel_kd = 1.0f;
    gp.ang_vel_scale = 0.25f;
    gp.dof_pos_scale = 1.0f;
    gp.dof_vel_scale = 0.05f;
    gp.cmd_scale = {2.0f, 2.0f, 0.25f};
    gp.leg_action_scale = 0.25f;
    gp.wheel_action_scale = 10.0f;
    gp.action_clip = 0.5f;
    gp.use_relative_joint_pos = true;
    gp.wrap_wheel_position = false;
    gp.include_gait_id = false;  // 9 + 3*4 = 21 dims for 4-joint synthetic test
    gp.policy_to_hw_index = {1, 0, 2, 3};  // swap joints 0 and 1

    auto mock = std::make_unique<MockPolicy>(4);
    MockPolicy* mock_ptr = mock.get();

    cerebellum::core::GaitState gait("test_gait", 3, "mock", Eigen::VectorXf::Zero(4), gp, 0.2f);
    gait.setPolicyModel(mock_ptr);

    cerebellum::core::StateData gdata;
    gdata.joint_position = (Eigen::VectorXf(4) << 0.1f, 0.5f, -1.0f, 50.0f).finished();
    gdata.default_position = (Eigen::VectorXf(4) << 0.0f, 0.2f, -1.0f, 0.0f).finished();
    gdata.joint_velocity = (Eigen::VectorXf(4) << 2.0f, 4.0f, 6.0f, 20.0f).finished();
    gdata.previous_action = Eigen::VectorXf::Zero(4);
    gdata.gravity_vector = Eigen::Vector3f(0.0f, 0.0f, -1.0f);
    gdata.command = Eigen::Vector3f(0.5f, -0.25f, 2.0f);
    gdata.angular_velocity = Eigen::Vector3f(0.4f, 0.8f, 1.2f);
    gdata.joint_is_wheel = {false, false, false, true};

    gait.onEnter(gdata, "stand");
    expect(mock_ptr->reset_count == 1, "GaitState::onEnter resets policy hidden state");

    cerebellum::core::StateOutput gout;
    expect(gait.computeOutput(gdata, gout) && gout.is_valid, "GaitState computeOutput");
    expect(mock_ptr->last_obs.size() == 21, "obs dim without gait_id == 9 + 3*4 == 21");
    // Check cmd_scale: [0.5*2, -0.25*2, 2.0*0.25] = [1.0, -0.5, 0.5]
    expectNear(mock_ptr->last_obs[3], 1.0, 1e-5, "obs cmd vx scaled");
    expectNear(mock_ptr->last_obs[4], -0.5, 1e-5, "obs cmd vy scaled");
    expectNear(mock_ptr->last_obs[5], 0.5, 1e-5, "obs cmd yaw scaled");
    // Check ang_vel_scale (0.25): [0.1, 0.2, 0.3]
    expectNear(mock_ptr->last_obs[6], 0.1, 1e-5, "obs ang_vel scaled");
    // Check remapped relative joint pos: policy[0] <- hw[1] = 0.5 - 0.2 = 0.3; wheel[3] masked -> 0
    expectNear(mock_ptr->last_obs[9], 0.3, 1e-5, "obs policy[0] remapped to hw[1] relative pos");
    expectNear(mock_ptr->last_obs[10], 0.1, 1e-5, "obs policy[1] remapped to hw[0] relative pos");
    expectNear(mock_ptr->last_obs[12], 0.0, 1e-5, "obs wheel angle masked to 0");
    // Action clipped to 0.5 -> leg target = default + 0.25 * 0.5 = default + 0.125; wheel vel = 10 * 0.5 = 5.0
    expectNear(gout.desired_position[0], 0.125, 1e-5, "leg action clipped and scaled");
    expectNear(gout.desired_position[1], 0.325, 1e-5, "leg[1] action clipped and scaled");
    expectNear(gout.desired_velocity[3], 5.0, 1e-5, "wheel velocity clipped and scaled");
    expect(gout.control_mode[3] == cerebellum::core::JointControlMode::VELOCITY,
           "wheel uses VELOCITY mode");

    if (g_failures == 0) {
        std::cout << "test_safety_and_states: ALL PASSED" << std::endl;
        return 0;
    }
    std::cerr << "test_safety_and_states: " << g_failures << " FAILED" << std::endl;
    return 1;
}
