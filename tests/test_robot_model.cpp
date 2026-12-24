#include "core/robot_config.hpp"
#include "core/robot_model.hpp"
#include "core/state_context.hpp"
#include "core/state_machine.hpp"
#include "utils/config_parser.hpp"

#include <Eigen/Cholesky>
#include <chrono>
#include <cmath>
#include <iostream>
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

void testQuadruped(const std::string& robot_cfg_path) {
    std::cout << "--- Testing 12-DOF Quadruped (" << robot_cfg_path << ") ---" << std::endl;
    cerebellum::core::RobotConfig cfg;
    expect(cerebellum::core::loadRobotConfig(robot_cfg_path, cfg),
           "loadRobotConfig(" + robot_cfg_path + ")");

    cerebellum::core::RobotModel model;
    expect(model.loadFromUrdf(cfg.model), "RobotModel::loadFromUrdf(" + cfg.model.urdf_path + ")");
    if (!model.isLoaded()) return;

    // 1. Auto-detected type, mismatch rejection, metadata, masses, limits
    expect(model.robotType() == cerebellum::core::RobotType::QUADRUPED,
           "robotType == QUADRUPED");
    expect(!model.isWheeledLegged(), "!isWheeledLegged");
    expect(model.numActuatedJoints() == 12, "numActuatedJoints == 12");
    expect(model.numLegJoints() == 12, "numLegJoints == 12");
    expect(model.numWheelJoints() == 0, "numWheelJoints == 0");
    expect(model.numFeet() == 4, "numFeet == 4");
    expect(model.jointNames().front() == "LF_HIP", "first joint is LF_HIP");
    expect(model.jointNames().back() == "RH_CALF", "last joint is RH_CALF");

    // Verify mismatch between expected robot_type and URDF fails fast
    cerebellum::core::ModelConfig mismatch_cfg = cfg.model;
    mismatch_cfg.robot_type = cerebellum::core::RobotType::WHEELED_LEGGED;
    cerebellum::core::RobotModel mismatch_model;
    expect(!mismatch_model.loadFromUrdf(mismatch_cfg),
           "quadruped URDF rejects robot_type=wheeled_legged");

    expectNear(model.getLinkMass(), 21.6, 1e-6, "quad link mass == 21.6 kg");
    expectNear(model.getRotorMass(), 1.2, 1e-6, "quad rotor mass == 1.2 kg");
    expectNear(model.getTotalMass(), 22.8, 1e-6, "quad total mass == 22.8 kg");

    const auto& lim = model.jointLimits();
    expectNear(lim.position_min[0], -1.0, 1e-6, "LF_HIP lower == -1.0");
    expectNear(lim.position_max[0], 1.0, 1e-6, "LF_HIP upper == 1.0");
    expectNear(lim.position_min[2], -2.7, 1e-6, "LF_CALF lower == -2.7");
    expectNear(lim.position_max[2], 0.0, 1e-6, "LF_CALF upper == 0.0");
    expectNear(lim.velocity_max[0], 20.0, 1e-6, "LF_HIP velocity_max == 20.0");
    expectNear(lim.torque_max[0], 60.0, 1e-6, "LF_HIP torque_max == 60.0");

    // Reflected rotor inertia: gear_ratio=9.0, i_axis=1e-4 => 0.0081 kg*m^2
    for (int i = 0; i < 12; ++i) {
        expectNear(model.rotorParams()[i].reflected_inertia, 0.0081, 1e-9,
                   "quad reflected rotor inertia for joint " + std::to_string(i));
    }

    // 2. Forward kinematics at default stand posture [0.0, 0.7, -1.4]
    Eigen::VectorXd q_stand = cfg.default_stand_position;
    Eigen::VectorXd dq_zero = Eigen::VectorXd::Zero(12);
    model.updateKinematics(Eigen::Quaterniond::Identity(), q_stand, dq_zero);

    const double expected_z = -0.50 * std::cos(0.7);
    const double expected_x[4] = {0.22, 0.22, -0.22, -0.22};
    const double expected_y[4] = {0.16, -0.16, 0.16, -0.16};
    for (int leg = 0; leg < 4; ++leg) {
        Eigen::Vector3d p = model.getFootPositionInBase(leg);
        expectNear(p.x(), expected_x[leg], 1e-6, "quad foot x for leg " + std::to_string(leg));
        expectNear(p.y(), expected_y[leg], 1e-6, "quad foot y for leg " + std::to_string(leg));
        expectNear(p.z(), expected_z, 1e-6, "quad foot z for leg " + std::to_string(leg));
    }

    // 3. Numerical finite-difference verification of foot Jacobians
    const double eps = 1e-6;
    for (int leg = 0; leg < 4; ++leg) {
        model.updateKinematics(Eigen::Quaterniond::Identity(), q_stand, dq_zero);
        Eigen::MatrixXd J_ana = model.getFootJacobianInBase(leg);
        Eigen::MatrixXd J_num = Eigen::MatrixXd::Zero(3, 12);

        for (int j = 0; j < 12; ++j) {
            Eigen::VectorXd q_plus = q_stand;
            Eigen::VectorXd q_minus = q_stand;
            q_plus[j] += eps;
            q_minus[j] -= eps;

            model.updateKinematics(Eigen::Quaterniond::Identity(), q_plus, dq_zero);
            Eigen::Vector3d p_plus = model.getFootPositionInBase(leg);
            model.updateKinematics(Eigen::Quaterniond::Identity(), q_minus, dq_zero);
            Eigen::Vector3d p_minus = model.getFootPositionInBase(leg);

            J_num.col(j) = (p_plus - p_minus) / (2.0 * eps);
        }

        const double max_err = (J_ana - J_num).cwiseAbs().maxCoeff();
        expect(max_err < 1e-5,
               "quad foot Jacobian FD match for leg " + std::to_string(leg) +
                   " (max_err=" + std::to_string(max_err) + ")");
    }

    // 4. Mass matrix symmetry and positive-definiteness
    Eigen::MatrixXd M;
    model.computeMassMatrix(Eigen::Quaterniond::Identity(), q_stand, M);
    expect(M.rows() == 18 && M.cols() == 18, "quad mass matrix is 18x18");
    expect((M - M.transpose()).cwiseAbs().maxCoeff() < 1e-10, "quad mass matrix is symmetric");
    Eigen::LDLT<Eigen::MatrixXd> ldlt(M);
    expect(ldlt.info() == Eigen::Success && ldlt.isPositive(),
           "quad mass matrix is positive definite");

    // 5. Gravity compensation symmetry & straight-leg zero pitch torque check
    Eigen::VectorXd tau_g_zero;
    model.computeGravityTorque(Eigen::Quaterniond::Identity(), Eigen::VectorXd::Zero(12), tau_g_zero);
    expectNear(tau_g_zero[1], 0.0, 1e-6, "LF_THIGH gravity torque at q=0 is 0");
    expectNear(tau_g_zero[2], 0.0, 1e-6, "LF_CALF gravity torque at q=0 is 0");

    Eigen::VectorXd tau_g_stand;
    model.computeGravityTorque(Eigen::Quaterniond::Identity(), q_stand, tau_g_stand);
    expectNear(tau_g_stand[0], -tau_g_stand[3], 1e-6, "LF_HIP and RF_HIP gravity torques antisymmetric");
    expectNear(tau_g_stand[1], tau_g_stand[4], 1e-6, "LF_THIGH and RF_THIGH gravity torques symmetric");
    expectNear(tau_g_stand[2], tau_g_stand[5], 1e-6, "LF_CALF and RF_CALF gravity torques symmetric");

    // 6. Composite inertia, projected gravity & limit helpers
    Eigen::Matrix3d I_comp = model.computeCompositeInertia(q_stand);
    expect((I_comp - I_comp.transpose()).cwiseAbs().maxCoeff() < 1e-10, "quad composite inertia symmetric");
    expect(I_comp(0, 0) > 0.0 && I_comp(1, 1) > 0.0 && I_comp(2, 2) > 0.0,
           "quad composite inertia positive diagonal");

    Eigen::Vector3d g_id = cerebellum::core::RobotModel::projectedGravity(Eigen::Quaterniond::Identity());
    expectNear(g_id.z(), -1.0, 1e-9, "projectedGravity(Identity) == (0,0,-1)");

    Eigen::VectorXd q_bad = q_stand;
    q_bad[2] = 0.5;  // violates LF_CALF upper=0.0
    expect(model.checkPositionLimits(q_bad) == 2, "checkPositionLimits detects LF_CALF");
    model.clampPosition(q_bad);
    expect(model.checkPositionLimits(q_bad) == -1, "clampPosition restores valid limits");

    // 7. Real-time loop benchmark (1000 iterations)
    constexpr int kIters = 1000;
    auto t0 = std::chrono::steady_clock::now();
    for (int i = 0; i < kIters; ++i) {
        model.updateKinematics(Eigen::Quaterniond::Identity(), q_stand, dq_zero);
        model.computeGravityTorque(Eigen::Quaterniond::Identity(), q_stand, tau_g_stand);
    }
    auto t1 = std::chrono::steady_clock::now();
    const double avg_us =
        std::chrono::duration<double, std::micro>(t1 - t0).count() / kIters;
    std::cout << "test_robot_model (quadruped): avg updateKinematics + computeGravityTorque = "
              << avg_us << " us/iter" << std::endl;
}

void testWheeledLegged(const std::string& wheeled_cfg_path,
                       const std::string& wheeled_states_path) {
    std::cout << "--- Testing 16-DOF Wheeled-Legged (" << wheeled_cfg_path << ") ---" << std::endl;
    cerebellum::core::RobotConfig cfg;
    expect(cerebellum::core::loadRobotConfig(wheeled_cfg_path, cfg),
           "loadRobotConfig(" + wheeled_cfg_path + ")");

    cerebellum::core::RobotModel model;
    expect(model.loadFromUrdf(cfg.model), "RobotModel::loadFromUrdf(" + cfg.model.urdf_path + ")");
    if (!model.isLoaded()) return;

    // 1. Robot type detection, mismatch rejection, and wheel classification
    expect(model.robotType() == cerebellum::core::RobotType::WHEELED_LEGGED,
           "robotType == WHEELED_LEGGED");
    expect(model.isWheeledLegged(), "isWheeledLegged == true");
    expect(model.numActuatedJoints() == 16, "wheeled numActuatedJoints == 16");
    expect(model.numLegJoints() == 12, "wheeled numLegJoints == 12");
    expect(model.numWheelJoints() == 4, "wheeled numWheelJoints == 4");

    cerebellum::core::ModelConfig auto_cfg = cfg.model;
    auto_cfg.robot_type = cerebellum::core::RobotType::AUTO;
    cerebellum::core::RobotModel auto_model;
    expect(auto_model.loadFromUrdf(auto_cfg) &&
               auto_model.robotType() == cerebellum::core::RobotType::WHEELED_LEGGED,
           "robot_type=auto detects WHEELED_LEGGED from URDF");

    cerebellum::core::ModelConfig mismatch_cfg = cfg.model;
    mismatch_cfg.robot_type = cerebellum::core::RobotType::QUADRUPED;
    cerebellum::core::RobotModel mismatch_model;
    expect(!mismatch_model.loadFromUrdf(mismatch_cfg),
           "wheeled URDF rejects robot_type=quadruped");

    // Mass: 21.6 (trunk + legs) + 4 * 0.60 (wheels) = 24.0 kg links; 1.2 + 4 * 0.08 = 1.52 kg rotors
    expectNear(model.getLinkMass(), 24.0, 1e-6, "wheeled link mass == 24.0 kg");
    expectNear(model.getRotorMass(), 1.52, 1e-6, "wheeled rotor mass == 1.52 kg");
    expectNear(model.getTotalMass(), 25.52, 1e-6, "wheeled total mass == 25.52 kg");

    // Check wheel indices (3, 7, 11, 15), radii, nominal lateral Y, and reflected armature
    const int wheel_idx[4] = {3, 7, 11, 15};
    const double expected_y[4] = {0.16, -0.16, 0.16, -0.16};
    for (int k = 0; k < 4; ++k) {
        const int wi = wheel_idx[k];
        expect(model.isContinuousJoint(wi), "wheel joint is continuous: " + std::to_string(wi));
        expect(model.isWheelJoint(wi), "wheel joint is wheel: " + std::to_string(wi));
        expectNear(model.getWheelRadius(wi), 0.09, 1e-6, "wheel radius == 0.09 m");
        expectNear(model.getJointNominalYInBase(wi), expected_y[k], 1e-6, "wheel nominal y");
        // gear_ratio=6.0, iyy=8e-5 => 36 * 8e-5 = 0.00288 kg*m^2
        expectNear(model.rotorParams()[wi].reflected_inertia, 0.00288, 1e-9,
                   "wheel reflected rotor inertia");
    }

    // 2. Continuous wheel limits: unbounded position allowed, velocity & torque enforced
    Eigen::VectorXd q_spin = cfg.default_stand_position;
    q_spin[3] = 123.45;   // arbitrary large wheel angle
    q_spin[7] = -987.65;
    expect(model.checkPositionLimits(q_spin) == -1,
           "continuous wheel angle bypasses checkPositionLimits");
    model.clampPosition(q_spin);
    expectNear(q_spin[3], 123.45, 1e-9, "clampPosition preserves continuous wheel angle");

    Eigen::VectorXd dq_bad = Eigen::VectorXd::Zero(16);
    dq_bad[7] = 35.0;  // exceeds RF_WHEEL velocity=30.0
    expect(model.checkVelocityLimits(dq_bad) == 7, "checkVelocityLimits catches RF_WHEEL");

    Eigen::VectorXd tau_bad = Eigen::VectorXd::Zero(16);
    tau_bad[11] = -28.0;  // exceeds LH_WHEEL effort=25.0
    expect(model.checkTorqueLimits(tau_bad) == 11, "checkTorqueLimits catches LH_WHEEL");

    // 3. 16-DOF FK & finite-difference Jacobian verification (including continuous wheel DOFs)
    Eigen::VectorXd dq_zero = Eigen::VectorXd::Zero(16);
    const double eps = 1e-6;
    for (int leg = 0; leg < 4; ++leg) {
        model.updateKinematics(Eigen::Quaterniond::Identity(), q_spin, dq_zero);
        Eigen::MatrixXd J_ana = model.getFootJacobianInBase(leg);
        expect(J_ana.rows() == 3 && J_ana.cols() == 16, "wheeled foot Jacobian is 3x16");
        Eigen::MatrixXd J_num = Eigen::MatrixXd::Zero(3, 16);

        for (int j = 0; j < 16; ++j) {
            Eigen::VectorXd q_plus = q_spin;
            Eigen::VectorXd q_minus = q_spin;
            q_plus[j] += eps;
            q_minus[j] -= eps;

            model.updateKinematics(Eigen::Quaterniond::Identity(), q_plus, dq_zero);
            Eigen::Vector3d p_plus = model.getFootPositionInBase(leg);
            model.updateKinematics(Eigen::Quaterniond::Identity(), q_minus, dq_zero);
            Eigen::Vector3d p_minus = model.getFootPositionInBase(leg);
            J_num.col(j) = (p_plus - p_minus) / (2.0 * eps);
        }

        const double max_err = (J_ana - J_num).cwiseAbs().maxCoeff();
        expect(max_err < 1e-5,
               "wheeled foot Jacobian FD match for leg " + std::to_string(leg) +
                   " (max_err=" + std::to_string(max_err) + ")");
    }

    // 4. 22x22 SPD mass matrix and gravity compensation
    Eigen::MatrixXd M;
    model.computeMassMatrix(Eigen::Quaterniond::Identity(), q_spin, M);
    expect(M.rows() == 22 && M.cols() == 22, "wheeled mass matrix is 22x22");
    expect((M - M.transpose()).cwiseAbs().maxCoeff() < 1e-10, "wheeled mass matrix is symmetric");
    Eigen::LDLT<Eigen::MatrixXd> ldlt(M);
    expect(ldlt.info() == Eigen::Success && ldlt.isPositive(),
           "wheeled mass matrix is positive definite");

    Eigen::VectorXd tau_g;
    model.computeGravityTorque(Eigen::Quaterniond::Identity(), q_spin, tau_g);
    expect(tau_g.size() == 16, "wheeled gravity torque has 16 elements");
    // Symmetric wheel COM at axle => zero gravity torque on wheel joints
    for (int wi : wheel_idx) {
        expectNear(tau_g[wi], 0.0, 1e-6, "wheel gravity torque == 0 at axle COM");
    }

    // 5. StateMachine + WheelDriveState differential-drive test
    cerebellum::utils::ConfigParser parser(wheeled_states_path);
    expect(parser.load(), "load wheeled states config: " + wheeled_states_path);
    if (parser.load()) {
        cerebellum::core::StateMachine sm(parser.getRoot());
        cerebellum::core::StateData sdata;
        sdata.robot_type = model.robotType();
        sdata.joint_position = cfg.default_stand_position.cast<float>();
        sdata.joint_velocity = Eigen::VectorXf::Zero(16);
        sdata.previous_action = Eigen::VectorXf::Zero(16);
        sdata.default_position = cfg.default_stand_position.cast<float>();
        sdata.joint_is_wheel.resize(16);
        sdata.wheel_radii.resize(16);
        sdata.joint_nominal_y.resize(16);
        for (int i = 0; i < 16; ++i) {
            sdata.joint_is_wheel[i] = model.isWheelJoint(i);
            sdata.wheel_radii[i] = static_cast<float>(model.getWheelRadius(i));
            sdata.joint_nominal_y[i] = static_cast<float>(model.getJointNominalYInBase(i));
        }

        // Safe startup in 'passive': pure damping with kp=0
        cerebellum::core::StateOutput out;
        expect(sm.getCurrentState() == "passive", "wheeled initial state is passive");
        expect(sm.update(sdata, out) && out.is_valid, "wheeled passive state update");
        expectNear(out.kp[0], 0.0, 1e-6, "passive LF_HIP kp == 0");

        // Transition to static 'stand': legs in POSITION_PD, wheels brake in VELOCITY mode
        expect(sm.requestState("stand", sdata), "request transition passive -> stand");
        sdata.dt = 0.6f;  // complete stand transition (0.5s)
        expect(sm.update(sdata, out) && out.is_valid, "wheeled stand state update");
        expect(out.control_mode[0] == cerebellum::core::JointControlMode::POSITION_PD,
               "stand LF_HIP uses POSITION_PD");
        expect(out.control_mode[3] == cerebellum::core::JointControlMode::VELOCITY,
               "stand LF_WHEEL uses VELOCITY braking");
        expectNear(out.kp[3], 0.0, 1e-6, "stand LF_WHEEL kp == 0");
        expectNear(out.desired_velocity[3], 0.0, 1e-6, "stand LF_WHEEL vel == 0");

        // Transition to 'roll' (WheelDriveState) and complete transition
        expect(sm.requestState("roll", sdata), "request transition to roll");
        sdata.command = Eigen::Vector3f(0.9f, 0.0f, 0.0f);  // 0.9 m/s / 0.09 m = 10 rad/s
        sdata.dt = 0.5f;  // exceed transition_duration=0.3s
        expect(sm.update(sdata, out) && out.is_valid, "roll forward update");
        for (int wi : wheel_idx) {
            expect(out.control_mode[wi] == cerebellum::core::JointControlMode::VELOCITY,
                   "roll wheel uses VELOCITY");
            expectNear(out.desired_velocity[wi], 10.0, 1e-4, "roll forward omega == 10 rad/s");
        }

        // Pure yaw turn: vx=0, yaw_rate=1.0 rad/s -> left (-0.16/0.09), right (+0.16/0.09)
        sdata.command = Eigen::Vector3f(0.0f, 0.0f, 1.0f);
        expect(sm.update(sdata, out) && out.is_valid, "roll yaw update");
        expectNear(out.desired_velocity[3], -0.16 / 0.09, 1e-4, "LF_WHEEL CCW yaw omega");
        expectNear(out.desired_velocity[7], +0.16 / 0.09, 1e-4, "RF_WHEEL CCW yaw omega");
        expectNear(out.desired_velocity[11], -0.16 / 0.09, 1e-4, "LH_WHEEL CCW yaw omega");
        expectNear(out.desired_velocity[15], +0.16 / 0.09, 1e-4, "RH_WHEEL CCW yaw omega");
    }
}

} // namespace

int main(int argc, char** argv) {
    std::string quad_cfg_path = "config/robot.yaml";
    std::string wheeled_cfg_path = "config/robot_wheeled.yaml";
    std::string wheeled_states_path = "config/states_wheeled.yaml";

    if (argc > 1) {
        quad_cfg_path = argv[1];
    }
    if (argc > 2) {
        wheeled_cfg_path = argv[2];
    }
    if (argc > 3) {
        wheeled_states_path = argv[3];
    }

    testQuadruped(quad_cfg_path);
    testWheeledLegged(wheeled_cfg_path, wheeled_states_path);

    if (g_failures == 0) {
        std::cout << "test_robot_model: ALL PASSED" << std::endl;
        return 0;
    }
    std::cerr << "test_robot_model: " << g_failures << " FAILED" << std::endl;
    return 1;
}
