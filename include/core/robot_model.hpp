#pragma once

#include "core/robot_config.hpp"

#include <Eigen/Core>
#include <Eigen/Geometry>
#include <memory>
#include <string>
#include <vector>

namespace cerebellum {
namespace core {

struct JointLimits {
    Eigen::VectorXd position_min;
    Eigen::VectorXd position_max;
    Eigen::VectorXd velocity_max;
    Eigen::VectorXd torque_max;
};

struct RotorParams {
    double gear_ratio = 1.0;
    double mass = 0.0;
    Eigen::Vector3d origin_xyz = Eigen::Vector3d::Zero();
    Eigen::Vector3d inertia_diag = Eigen::Vector3d::Zero();
    double reflected_inertia = 0.0;  // gear_ratio^2 * (axis^T * I * axis)
};

// Unified kinematics and dynamics interface backed by a single URDF file.
// Supports both point-foot quadrupeds (revolute leg joints) and wheeled-legged robots
// (revolute leg joints + continuous wheel joints).
// Uses Pimpl so callers depend only on Eigen3 (no Pinocchio/tinyxml2 headers exposed).
// All runtime query methods use pre-allocated internal workspaces (zero heap allocations
// in 1 kHz real-time loops after loadFromUrdf()).
class RobotModel {
public:
    RobotModel();
    ~RobotModel();

    RobotModel(const RobotModel&) = delete;
    RobotModel& operator=(const RobotModel&) = delete;
    RobotModel(RobotModel&&) noexcept;
    RobotModel& operator=(RobotModel&&) noexcept;

    // Load floating-base rigid-body model, robot type, joint limits, wheel metadata,
    // foot/IMU frames, and custom <rotor> extensions from the URDF specified in ModelConfig.
    bool loadFromUrdf(const ModelConfig& model_cfg);
    bool loadFromUrdf(const std::string& urdf_path,
                      const std::vector<std::string>& canonical_joint_names = {},
                      const std::vector<std::string>& foot_frame_names = {},
                      const std::string& imu_frame_name = "imu_link",
                      RobotType expected_robot_type = RobotType::AUTO,
                      double fallback_wheel_radius = 0.09);

    bool isLoaded() const;

    // Robot morphology & joint classification
    RobotType robotType() const;
    bool isWheeledLegged() const;
    int numActuatedJoints() const;
    int numLegJoints() const;
    int numWheelJoints() const;
    int numFeet() const;
    const std::vector<std::string>& jointNames() const;
    const std::vector<int>& legJointIndices() const;
    const std::vector<int>& wheelJointIndices() const;
    bool isContinuousJoint(int joint_index) const;
    bool isWheelJoint(int joint_index) const;
    double getWheelRadius(int joint_index) const;
    double getJointNominalYInBase(int joint_index) const;

    const JointLimits& jointLimits() const;
    const std::vector<RotorParams>& rotorParams() const;

    double getLinkMass() const;
    double getRotorMass() const;
    double getTotalMass() const;

    // Update floating-base kinematics and Jacobians in-place.
    // base_quat follows Eigen::Quaterniond (w, x, y, z constructor; internally converted
    // to Pinocchio's [x, y, z, w] layout).
    // base_lin_vel and base_ang_vel are expressed in the base (trunk) frame.
    void updateKinematics(const Eigen::Vector3d& base_pos,
                          const Eigen::Quaterniond& base_quat,
                          const Eigen::VectorXd& q_joints,
                          const Eigen::Vector3d& base_lin_vel,
                          const Eigen::Vector3d& base_ang_vel,
                          const Eigen::VectorXd& dq_joints);

    // Convenience overload when only base orientation and joint states are available.
    void updateKinematics(const Eigen::Quaterniond& base_quat,
                          const Eigen::VectorXd& q_joints,
                          const Eigen::VectorXd& dq_joints);

    // Foot kinematics in base (trunk) frame (valid after updateKinematics).
    Eigen::Vector3d getFootPositionInBase(int leg_index) const;
    Eigen::Vector3d getFootVelocityInBase(int leg_index,
                                          const Eigen::VectorXd& dq_joints) const;
    // Returns 3 x numActuatedJoints Jacobian d(p_foot_in_base)/d(q_joints) in canonical order.
    Eigen::MatrixXd getFootJacobianInBase(int leg_index) const;

    // Dynamics (canonical joint order; zero dynamic allocations when writing into pre-sized outputs).
    // Computes actuated joint gravity compensation torques tau_g = g_act(base_quat, q_joints).
    void computeGravityTorque(const Eigen::Quaterniond& base_quat,
                              const Eigen::VectorXd& q_joints,
                              Eigen::VectorXd& tau_out) const;
    Eigen::VectorXd computeGravityTorque(const Eigen::Quaterniond& base_quat,
                                         const Eigen::VectorXd& q_joints) const;

    // Full floating-base mass matrix M(q) of size (6 + nj) x (6 + nj),
    // with canonical joint ordering and reflected rotor armature added to the diagonal.
    // Floating-base rows/cols follow [v_linear(3), v_angular(3)] in local base frame.
    void computeMassMatrix(const Eigen::Quaterniond& base_quat,
                           const Eigen::VectorXd& q_joints,
                           Eigen::MatrixXd& M_out) const;

    // Full floating-base nonlinear effects h(q, v) = C(q, v)*v + g(q) of size (6 + nj).
    void computeNonlinearEffects(const Eigen::Vector3d& base_pos,
                                 const Eigen::Quaterniond& base_quat,
                                 const Eigen::VectorXd& q_joints,
                                 const Eigen::Vector3d& base_lin_vel,
                                 const Eigen::Vector3d& base_ang_vel,
                                 const Eigen::VectorXd& dq_joints,
                                 Eigen::VectorXd& nle_out) const;

    // Locked 3x3 composite rigid-body inertia about COM at a nominal joint configuration.
    Eigen::Matrix3d computeCompositeInertia(const Eigen::VectorXd& q_nominal) const;

    // IMU extrinsic transform (imu_link expressed in trunk frame).
    bool hasImuFrame() const;
    Eigen::Matrix3d getImuRotationInBase() const;
    Eigen::Vector3d getImuPositionInBase() const;

    // Transform raw IMU measurement (quaternion [w,x,y,z], gyro, accel in imu_link)
    // into trunk (base) frame.
    void transformImuToBase(const Eigen::Quaterniond& q_world_imu,
                            const Eigen::Vector3d& gyro_imu,
                            const Eigen::Vector3d& accel_imu,
                            Eigen::Quaterniond& q_world_base,
                            Eigen::Vector3d& gyro_base,
                            Eigen::Vector3d& accel_base) const;

    // Joint limit clamping and checking helpers (canonical joint order).
    // Continuous (unbounded wheel) joints automatically bypass position limits while
    // still enforcing velocity and torque limits.
    void clampPosition(Eigen::VectorXd& q) const;
    void clampVelocity(Eigen::VectorXd& dq) const;
    void clampTorque(Eigen::VectorXd& tau) const;

    // Returns index of first violating joint, or -1 if all joints are within limits.
    int checkPositionLimits(const Eigen::VectorXd& q, double margin = 0.0) const;
    int checkVelocityLimits(const Eigen::VectorXd& dq, double margin = 0.0) const;
    int checkTorqueLimits(const Eigen::VectorXd& tau, double margin = 0.0) const;

    // Utility: project unit world gravity (0, 0, -1) into base frame given q_world_base.
    static Eigen::Vector3d projectedGravity(const Eigen::Quaterniond& q_world_base);

private:
    struct Impl;
    std::unique_ptr<Impl> impl_;
};

} // namespace core
} // namespace cerebellum
