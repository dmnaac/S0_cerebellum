#pragma once

#include "core/robot_config.hpp"

#include <Eigen/Core>
#include <cstdint>
#include <vector>

namespace cerebellum {
namespace core {

struct StateData {
    RobotType robot_type = RobotType::QUADRUPED;
    Eigen::VectorXf joint_position;
    Eigen::VectorXf joint_velocity;
    Eigen::Vector3f gravity_vector = Eigen::Vector3f(0.0f, 0.0f, -1.0f);  // projected gravity in base frame
    Eigen::Vector3f angular_velocity = Eigen::Vector3f::Zero();
    Eigen::Vector3f command = Eigen::Vector3f::Zero();                     // [vx, vy, yaw_rate]
    Eigen::VectorXf previous_action;  // N-dim previous raw action (offsets/wheel speeds)
    Eigen::VectorXf default_position; // N-dim default stand position
    std::vector<bool> joint_is_wheel; // N-dim: true for continuous wheel joints
    std::vector<float> wheel_radii;   // N-dim: wheel radius (m) for wheel joints
    std::vector<float> joint_nominal_y; // N-dim: nominal Y coordinate in trunk frame (m)
    float dt = 0.02f;
    int64_t utime = 0;
};

struct StateOutput {
    Eigen::VectorXf action;            // N-dim absolute target joint position (legs)
    Eigen::VectorXf raw_action;        // N-dim raw policy output for previous_action feedback
    Eigen::VectorXf desired_position;  // N-dim target position (rad)
    Eigen::VectorXf desired_velocity;  // N-dim target velocity (rad/s, used for wheels)
    Eigen::VectorXf desired_torque;    // N-dim feedforward torque (Nm)
    Eigen::VectorXf kp;                // N-dim stiffness gain (0 for wheel velocity mode)
    Eigen::VectorXf kd;                // N-dim damping gain
    std::vector<JointControlMode> control_mode; // N-dim per-joint mode
    bool is_valid = false;
};

} // namespace core
} // namespace cerebellum
