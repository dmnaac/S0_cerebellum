#include "core/robot_config.hpp"
#include "core/robot_model.hpp"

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

} // namespace

int main(int argc, char** argv) {
    std::string robot_cfg_path = "config/robot.yaml";
    if (argc > 1) {
        robot_cfg_path = argv[1];
    }

    cerebellum::core::RobotConfig cfg;
    expect(cerebellum::core::loadRobotConfig(robot_cfg_path, cfg),
           "loadRobotConfig(" + robot_cfg_path + ")");

    cerebellum::core::RobotModel model;
    expect(model.loadFromUrdf(cfg.model), "RobotModel::loadFromUrdf(" + cfg.model.urdf_path + ")");
    if (g_failures > 0) {
        return 1;
    }

    // 1. Metadata, joint order, masses, and limits
    expect(model.numActuatedJoints() == 12, "numActuatedJoints == 12");
    expect(model.numFeet() == 4, "numFeet == 4");
    expect(model.jointNames().front() == "LF_HIP", "first joint is LF_HIP");
    expect(model.jointNames().back() == "RH_CALF", "last joint is RH_CALF");

    expectNear(model.getLinkMass(), 21.6, 1e-6, "link mass == 21.6 kg");
    expectNear(model.getRotorMass(), 1.2, 1e-6, "rotor mass == 1.2 kg");
    expectNear(model.getTotalMass(), 22.8, 1e-6, "total mass == 22.8 kg");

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
                   "reflected rotor inertia for joint " + std::to_string(i));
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
        expectNear(p.x(), expected_x[leg], 1e-6, "foot x for leg " + std::to_string(leg));
        expectNear(p.y(), expected_y[leg], 1e-6, "foot y for leg " + std::to_string(leg));
        expectNear(p.z(), expected_z, 1e-6, "foot z for leg " + std::to_string(leg));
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
               "foot Jacobian FD match for leg " + std::to_string(leg) +
                   " (max_err=" + std::to_string(max_err) + ")");
    }

    // 4. Mass matrix symmetry and positive-definiteness
    Eigen::MatrixXd M;
    model.computeMassMatrix(Eigen::Quaterniond::Identity(), q_stand, M);
    expect(M.rows() == 18 && M.cols() == 18, "mass matrix is 18x18");
    expect((M - M.transpose()).cwiseAbs().maxCoeff() < 1e-10, "mass matrix is symmetric");
    Eigen::LDLT<Eigen::MatrixXd> ldlt(M);
    expect(ldlt.info() == Eigen::Success && ldlt.isPositive(),
           "mass matrix is positive definite");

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

    // 6. Composite inertia sanity check
    Eigen::Matrix3d I_comp = model.computeCompositeInertia(q_stand);
    expect((I_comp - I_comp.transpose()).cwiseAbs().maxCoeff() < 1e-10, "composite inertia symmetric");
    expect(I_comp(0, 0) > 0.0 && I_comp(1, 1) > 0.0 && I_comp(2, 2) > 0.0,
           "composite inertia positive diagonal");

    // 7. Projected gravity & limit helpers
    Eigen::Vector3d g_id = cerebellum::core::RobotModel::projectedGravity(Eigen::Quaterniond::Identity());
    expectNear(g_id.z(), -1.0, 1e-9, "projectedGravity(Identity) == (0,0,-1)");

    Eigen::VectorXd q_bad = q_stand;
    q_bad[2] = 0.5;  // violates LF_CALF upper=0.0
    expect(model.checkPositionLimits(q_bad) == 2, "checkPositionLimits detects LF_CALF");
    model.clampPosition(q_bad);
    expect(model.checkPositionLimits(q_bad) == -1, "clampPosition restores valid limits");

    // 8. Real-time loop benchmark (1000 iterations)
    constexpr int kIters = 1000;
    auto t0 = std::chrono::steady_clock::now();
    for (int i = 0; i < kIters; ++i) {
        model.updateKinematics(Eigen::Quaterniond::Identity(), q_stand, dq_zero);
        model.computeGravityTorque(Eigen::Quaterniond::Identity(), q_stand, tau_g_stand);
    }
    auto t1 = std::chrono::steady_clock::now();
    const double avg_us =
        std::chrono::duration<double, std::micro>(t1 - t0).count() / kIters;
    std::cout << "test_robot_model: avg updateKinematics + computeGravityTorque = "
              << avg_us << " us/iter" << std::endl;

    if (g_failures == 0) {
        std::cout << "test_robot_model: ALL PASSED" << std::endl;
        return 0;
    }
    std::cerr << "test_robot_model: " << g_failures << " FAILED" << std::endl;
    return 1;
}
