#include "core/robot_model.hpp"

#include <pinocchio/algorithm/center-of-mass.hpp>
#include <pinocchio/algorithm/centroidal.hpp>
#include <pinocchio/algorithm/crba.hpp>
#include <pinocchio/algorithm/frames.hpp>
#include <pinocchio/algorithm/jacobian.hpp>
#include <pinocchio/algorithm/joint-configuration.hpp>
#include <pinocchio/algorithm/kinematics.hpp>
#include <pinocchio/algorithm/rnea.hpp>
#include <pinocchio/multibody/data.hpp>
#include <pinocchio/multibody/model.hpp>
#include <pinocchio/parsers/urdf.hpp>

#include <tinyxml2.h>

#include <algorithm>
#include <cmath>
#include <iostream>
#include <limits>
#include <sstream>
#include <unordered_map>

namespace cerebellum {
namespace core {

namespace {

Eigen::Quaterniond safeNormalize(const Eigen::Quaterniond& q) {
    const double n = q.norm();
    if (n < 1e-6 || !std::isfinite(n)) {
        return Eigen::Quaterniond::Identity();
    }
    return Eigen::Quaterniond(q.w() / n, q.x() / n, q.y() / n, q.z() / n);
}

Eigen::Vector3d parseVec3Attr(const char* attr, const Eigen::Vector3d& fallback) {
    if (!attr) return fallback;
    std::istringstream iss(attr);
    Eigen::Vector3d v = fallback;
    if (iss >> v.x() >> v.y() >> v.z()) {
        return v;
    }
    return fallback;
}

} // namespace

struct RobotModel::Impl {
    pinocchio::Model model;
    std::unique_ptr<pinocchio::Data> data;
    bool loaded = false;

    RobotType robot_type = RobotType::QUADRUPED;
    int num_joints = 0;
    std::vector<std::string> joint_names;
    std::vector<pinocchio::JointIndex> canonical_joint_ids;
    std::vector<int> canonical_idx_q;
    std::vector<int> canonical_nq;
    std::vector<int> canonical_idx_v;
    std::vector<bool> is_continuous;
    std::vector<bool> is_wheel;
    std::vector<double> wheel_radius;
    std::vector<double> joint_nominal_y;
    std::vector<int> leg_joint_indices;
    std::vector<int> wheel_joint_indices;

    std::vector<std::string> foot_frame_names;
    std::vector<pinocchio::FrameIndex> foot_frame_ids;

    bool has_imu_frame = false;
    Eigen::Matrix3d R_base_imu = Eigen::Matrix3d::Identity();
    Eigen::Vector3d p_base_imu = Eigen::Vector3d::Zero();
    Eigen::Quaterniond q_base_imu = Eigen::Quaterniond::Identity();

    JointLimits limits;
    std::vector<RotorParams> rotors;
    Eigen::VectorXd armature_pin;  // size nv, in Pinocchio velocity ordering
    double link_mass = 0.0;
    double rotor_mass = 0.0;

    // Pre-allocated real-time workspaces (zero heap allocation during 1 kHz updates)
    Eigen::VectorXd q_pin;
    Eigen::VectorXd v_pin;
    Eigen::VectorXd v_zero;
    Eigen::VectorXd a_zero;
    pinocchio::Data::Matrix6x J_frame_tmp;

    void fillConfig(const Eigen::Vector3d& base_pos,
                    const Eigen::Quaterniond& base_quat,
                    const Eigen::VectorXd& q_joints) {
        const Eigen::Quaterniond qn = safeNormalize(base_quat);
        q_pin.head<3>() = base_pos;
        // Pinocchio FreeFlyer quaternion layout is [x, y, z, w].
        q_pin[3] = qn.x();
        q_pin[4] = qn.y();
        q_pin[5] = qn.z();
        q_pin[6] = qn.w();
        const int n = std::min<int>(num_joints, static_cast<int>(q_joints.size()));
        for (int i = 0; i < n; ++i) {
            const int iq = canonical_idx_q[i];
            if (canonical_nq[i] == 2) {
                // Continuous (unbounded revolute) joint in Pinocchio uses [cos(q), sin(q)].
                q_pin[iq] = std::cos(q_joints[i]);
                q_pin[iq + 1] = std::sin(q_joints[i]);
            } else {
                q_pin[iq] = q_joints[i];
            }
        }
    }

    void fillVelocity(const Eigen::Vector3d& base_lin_vel,
                      const Eigen::Vector3d& base_ang_vel,
                      const Eigen::VectorXd& dq_joints) {
        // Pinocchio FreeFlyer velocity layout is [v_linear, v_angular] in local base frame.
        v_pin.head<3>() = base_lin_vel;
        v_pin.segment<3>(3) = base_ang_vel;
        const int n = std::min<int>(num_joints, static_cast<int>(dq_joints.size()));
        for (int i = 0; i < n; ++i) {
            v_pin[canonical_idx_v[i]] = dq_joints[i];
        }
    }

    // Parse URDF custom extensions (<rotor>, <wheel>, <robot type="...">) and
    // standard wheel <collision><geometry><cylinder radius="..."/> tags.
    bool parseUrdfMetadata(const std::string& urdf_path,
                           double fallback_wheel_radius,
                           RobotType& urdf_declared_type) {
        rotors.assign(num_joints, RotorParams{});
        wheel_radius.assign(num_joints, 0.0);
        armature_pin = Eigen::VectorXd::Zero(model.nv);
        rotor_mass = 0.0;
        urdf_declared_type = RobotType::AUTO;

        tinyxml2::XMLDocument doc;
        if (doc.LoadFile(urdf_path.c_str()) != tinyxml2::XML_SUCCESS) {
            std::cerr << "RobotModel: tinyxml2 failed to parse " << urdf_path << std::endl;
            return false;
        }

        const auto* robot_elem = doc.FirstChildElement("robot");
        if (!robot_elem) return false;

        if (const char* type_attr = robot_elem->Attribute("type")) {
            urdf_declared_type = parseRobotType(type_attr);
        } else if (const auto* cereb_elem = robot_elem->FirstChildElement("cerebellum")) {
            if (const char* rt_attr = cereb_elem->Attribute("robot_type")) {
                urdf_declared_type = parseRobotType(rt_attr);
            }
        }

        // Index link collision cylinder radii by link name for wheel radius extraction.
        std::unordered_map<std::string, double> link_cylinder_radius;
        for (const auto* link_elem = robot_elem->FirstChildElement("link");
             link_elem != nullptr;
             link_elem = link_elem->NextSiblingElement("link")) {
            const char* lname = link_elem->Attribute("name");
            if (!lname) continue;
            for (const auto* col = link_elem->FirstChildElement("collision");
                 col != nullptr;
                 col = col->NextSiblingElement("collision")) {
                const auto* geom = col->FirstChildElement("geometry");
                if (!geom) continue;
                const auto* cyl = geom->FirstChildElement("cylinder");
                if (!cyl) continue;
                double r = 0.0;
                if (cyl->QueryDoubleAttribute("radius", &r) == tinyxml2::XML_SUCCESS && r > 0.0) {
                    link_cylinder_radius[lname] = r;
                    break;
                }
            }
        }

        std::unordered_map<std::string, int> name_to_idx;
        for (int i = 0; i < num_joints; ++i) {
            name_to_idx[joint_names[i]] = i;
        }

        for (const auto* joint_elem = robot_elem->FirstChildElement("joint");
             joint_elem != nullptr;
             joint_elem = joint_elem->NextSiblingElement("joint")) {
            const char* jname = joint_elem->Attribute("name");
            if (!jname) continue;
            auto it = name_to_idx.find(jname);
            if (it == name_to_idx.end()) continue;
            const int ci = it->second;

            // Parse optional <rotor> tag
            if (const auto* rotor_elem = joint_elem->FirstChildElement("rotor")) {
                Eigen::Vector3d axis = Eigen::Vector3d::UnitX();
                if (const auto* axis_elem = joint_elem->FirstChildElement("axis")) {
                    axis = parseVec3Attr(axis_elem->Attribute("xyz"), axis);
                    if (axis.norm() > 1e-9) {
                        axis.normalize();
                    }
                }

                RotorParams rp;
                rotor_elem->QueryDoubleAttribute("gear_ratio", &rp.gear_ratio);
                rotor_elem->QueryDoubleAttribute("mass", &rp.mass);
                rp.origin_xyz = parseVec3Attr(rotor_elem->Attribute("origin_xyz"),
                                              Eigen::Vector3d::Zero());
                double ixx = 0.0, iyy = 0.0, izz = 0.0;
                rotor_elem->QueryDoubleAttribute("ixx", &ixx);
                rotor_elem->QueryDoubleAttribute("iyy", &iyy);
                rotor_elem->QueryDoubleAttribute("izz", &izz);
                rp.inertia_diag = Eigen::Vector3d(ixx, iyy, izz);

                const double i_axis = axis.cwiseAbs2().dot(rp.inertia_diag);
                rp.reflected_inertia = rp.gear_ratio * rp.gear_ratio * i_axis;

                rotors[ci] = rp;
                armature_pin[canonical_idx_v[ci]] = rp.reflected_inertia;
                rotor_mass += rp.mass;
            }

            // Wheel radius extraction for continuous/wheel joints:
            // priority: custom <wheel radius="..."/> -> child link <collision><cylinder> -> fallback
            if (is_wheel[ci]) {
                double r = 0.0;
                if (const auto* wheel_elem = joint_elem->FirstChildElement("wheel")) {
                    wheel_elem->QueryDoubleAttribute("radius", &r);
                }
                if (r <= 0.0) {
                    if (const auto* child_elem = joint_elem->FirstChildElement("child")) {
                        if (const char* cname = child_elem->Attribute("link")) {
                            auto rit = link_cylinder_radius.find(cname);
                            if (rit != link_cylinder_radius.end()) {
                                r = rit->second;
                            }
                        }
                    }
                }
                wheel_radius[ci] = (r > 0.0) ? r : fallback_wheel_radius;
            }
        }

        return true;
    }
};

RobotModel::RobotModel() : impl_(std::make_unique<Impl>()) {}
RobotModel::~RobotModel() = default;
RobotModel::RobotModel(RobotModel&&) noexcept = default;
RobotModel& RobotModel::operator=(RobotModel&&) noexcept = default;

bool RobotModel::loadFromUrdf(const ModelConfig& model_cfg) {
    return loadFromUrdf(model_cfg.urdf_path,
                        model_cfg.joint_names,
                        model_cfg.foot_frames,
                        model_cfg.imu_frame,
                        model_cfg.robot_type,
                        model_cfg.wheel_radius);
}

bool RobotModel::loadFromUrdf(const std::string& urdf_path,
                              const std::vector<std::string>& canonical_joint_names,
                              const std::vector<std::string>& foot_frame_names,
                              const std::string& imu_frame_name,
                              RobotType expected_robot_type,
                              double fallback_wheel_radius) {
    impl_->loaded = false;
    try {
        impl_->model = pinocchio::Model();
        pinocchio::urdf::buildModel(urdf_path, pinocchio::JointModelFreeFlyer(), impl_->model);
        impl_->data = std::make_unique<pinocchio::Data>(impl_->model);
    } catch (const std::exception& e) {
        std::cerr << "RobotModel: failed to load URDF '" << urdf_path
                  << "': " << e.what() << std::endl;
        return false;
    }

    // Build canonical joint name list: either caller-specified or all 1-DOF actuated joints
    // (revolute: nq=1, nv=1; continuous wheel: nq=2, nv=1).
    impl_->joint_names.clear();
    impl_->canonical_joint_ids.clear();
    impl_->canonical_idx_q.clear();
    impl_->canonical_nq.clear();
    impl_->canonical_idx_v.clear();
    impl_->is_continuous.clear();
    impl_->is_wheel.clear();
    impl_->leg_joint_indices.clear();
    impl_->wheel_joint_indices.clear();

    if (canonical_joint_names.empty()) {
        // Joint 0 is "universe", joint 1 is "root_joint" (FreeFlyer).
        for (pinocchio::JointIndex jid = 2; jid < impl_->model.joints.size(); ++jid) {
            const int j_nq = impl_->model.joints[jid].nq();
            const int j_nv = impl_->model.joints[jid].nv();
            if ((j_nq == 1 || j_nq == 2) && j_nv == 1) {
                impl_->joint_names.push_back(impl_->model.names[jid]);
            }
        }
    } else {
        impl_->joint_names = canonical_joint_names;
    }

    impl_->num_joints = static_cast<int>(impl_->joint_names.size());
    impl_->canonical_joint_ids.reserve(impl_->num_joints);
    impl_->canonical_idx_q.reserve(impl_->num_joints);
    impl_->canonical_nq.reserve(impl_->num_joints);
    impl_->canonical_idx_v.reserve(impl_->num_joints);
    impl_->is_continuous.reserve(impl_->num_joints);
    impl_->is_wheel.reserve(impl_->num_joints);

    impl_->limits.position_min.resize(impl_->num_joints);
    impl_->limits.position_max.resize(impl_->num_joints);
    impl_->limits.velocity_max.resize(impl_->num_joints);
    impl_->limits.torque_max.resize(impl_->num_joints);

    for (int i = 0; i < impl_->num_joints; ++i) {
        const std::string& jname = impl_->joint_names[i];
        if (!impl_->model.existJointName(jname)) {
            std::cerr << "RobotModel: joint '" << jname << "' not found in URDF '"
                      << urdf_path << "'" << std::endl;
            return false;
        }
        const pinocchio::JointIndex jid = impl_->model.getJointId(jname);
        const int j_nq = impl_->model.joints[jid].nq();
        const int j_nv = impl_->model.joints[jid].nv();
        if ((j_nq != 1 && j_nq != 2) || j_nv != 1) {
            std::cerr << "RobotModel: joint '" << jname
                      << "' has unsupported dimensions (nq=" << j_nq
                      << ", nv=" << j_nv << ")" << std::endl;
            return false;
        }
        const int iq = impl_->model.joints[jid].idx_q();
        const int iv = impl_->model.joints[jid].idx_v();
        const bool continuous = (j_nq == 2);

        impl_->canonical_joint_ids.push_back(jid);
        impl_->canonical_idx_q.push_back(iq);
        impl_->canonical_nq.push_back(j_nq);
        impl_->canonical_idx_v.push_back(iv);
        impl_->is_continuous.push_back(continuous);
        impl_->is_wheel.push_back(continuous);

        if (continuous) {
            impl_->wheel_joint_indices.push_back(i);
            impl_->limits.position_min[i] = -std::numeric_limits<double>::infinity();
            impl_->limits.position_max[i] = std::numeric_limits<double>::infinity();
        } else {
            impl_->leg_joint_indices.push_back(i);
            impl_->limits.position_min[i] = impl_->model.lowerPositionLimit[iq];
            impl_->limits.position_max[i] = impl_->model.upperPositionLimit[iq];
        }
        impl_->limits.velocity_max[i] = impl_->model.velocityLimit[iv];
        impl_->limits.torque_max[i] = impl_->model.effortLimit[iv];
    }

    // Resolve foot frames
    impl_->foot_frame_names = foot_frame_names;
    impl_->foot_frame_ids.clear();
    for (const auto& fname : impl_->foot_frame_names) {
        if (!impl_->model.existFrame(fname)) {
            std::cerr << "RobotModel: foot frame '" << fname << "' not found in URDF" << std::endl;
            return false;
        }
        impl_->foot_frame_ids.push_back(impl_->model.getFrameId(fname));
    }

    // Pre-allocate real-time buffers
    impl_->q_pin = pinocchio::neutral(impl_->model);
    impl_->v_pin = Eigen::VectorXd::Zero(impl_->model.nv);
    impl_->v_zero = Eigen::VectorXd::Zero(impl_->model.nv);
    impl_->a_zero = Eigen::VectorXd::Zero(impl_->model.nv);
    impl_->J_frame_tmp = pinocchio::Data::Matrix6x::Zero(6, impl_->model.nv);

    // Compute total link mass
    impl_->link_mass = pinocchio::computeTotalMass(impl_->model);

    // Parse URDF custom metadata (<rotor>, wheel cylinder radii, <robot type="...">)
    RobotType urdf_declared_type = RobotType::AUTO;
    if (!impl_->parseUrdfMetadata(urdf_path, fallback_wheel_radius, urdf_declared_type)) {
        return false;
    }

    // Resolve and validate robot type (URDF auto-detection + explicit parameter validation)
    const bool has_wheels = !impl_->wheel_joint_indices.empty();
    const RobotType topology_type =
        has_wheels ? RobotType::WHEELED_LEGGED : RobotType::QUADRUPED;

    if (urdf_declared_type != RobotType::AUTO && urdf_declared_type != topology_type) {
        std::cerr << "RobotModel: URDF declares type='" << robotTypeToString(urdf_declared_type)
                  << "' but joint topology indicates '" << robotTypeToString(topology_type)
                  << "' (wheel joints=" << impl_->wheel_joint_indices.size() << ")" << std::endl;
        return false;
    }

    if (expected_robot_type != RobotType::AUTO && expected_robot_type != topology_type) {
        std::cerr << "RobotModel: config robot_type='" << robotTypeToString(expected_robot_type)
                  << "' does not match URDF topology '" << robotTypeToString(topology_type)
                  << "' (wheel joints=" << impl_->wheel_joint_indices.size() << ")" << std::endl;
        return false;
    }

    impl_->robot_type = topology_type;

    // Evaluate neutral FK to cache joint nominal lateral positions (for wheel differential drive)
    // and IMU extrinsic frame (imu_link relative to trunk / root_joint).
    pinocchio::forwardKinematics(impl_->model, *impl_->data, impl_->q_pin);
    pinocchio::updateFramePlacements(impl_->model, *impl_->data);

    impl_->joint_nominal_y.assign(impl_->num_joints, 0.0);
    for (int i = 0; i < impl_->num_joints; ++i) {
        const pinocchio::SE3 base_M_joint =
            impl_->data->oMi[1].actInv(impl_->data->oMi[impl_->canonical_joint_ids[i]]);
        impl_->joint_nominal_y[i] = base_M_joint.translation().y();
    }

    impl_->has_imu_frame = false;
    impl_->R_base_imu = Eigen::Matrix3d::Identity();
    impl_->p_base_imu = Eigen::Vector3d::Zero();
    impl_->q_base_imu = Eigen::Quaterniond::Identity();
    if (!imu_frame_name.empty() && impl_->model.existFrame(imu_frame_name)) {
        const pinocchio::FrameIndex imu_fid = impl_->model.getFrameId(imu_frame_name);
        const pinocchio::SE3 base_M_imu =
            impl_->data->oMi[1].actInv(impl_->data->oMf[imu_fid]);
        impl_->R_base_imu = base_M_imu.rotation();
        impl_->p_base_imu = base_M_imu.translation();
        impl_->q_base_imu = Eigen::Quaterniond(impl_->R_base_imu).normalized();
        impl_->has_imu_frame = true;
    }

    impl_->loaded = true;
    return true;
}

bool RobotModel::isLoaded() const {
    return impl_->loaded;
}

RobotType RobotModel::robotType() const {
    return impl_->robot_type;
}

bool RobotModel::isWheeledLegged() const {
    return impl_->robot_type == RobotType::WHEELED_LEGGED;
}

int RobotModel::numActuatedJoints() const {
    return impl_->num_joints;
}

int RobotModel::numLegJoints() const {
    return static_cast<int>(impl_->leg_joint_indices.size());
}

int RobotModel::numWheelJoints() const {
    return static_cast<int>(impl_->wheel_joint_indices.size());
}

int RobotModel::numFeet() const {
    return static_cast<int>(impl_->foot_frame_ids.size());
}

const std::vector<std::string>& RobotModel::jointNames() const {
    return impl_->joint_names;
}

const std::vector<int>& RobotModel::legJointIndices() const {
    return impl_->leg_joint_indices;
}

const std::vector<int>& RobotModel::wheelJointIndices() const {
    return impl_->wheel_joint_indices;
}

bool RobotModel::isContinuousJoint(int joint_index) const {
    if (joint_index < 0 || joint_index >= impl_->num_joints) return false;
    return impl_->is_continuous[joint_index];
}

bool RobotModel::isWheelJoint(int joint_index) const {
    if (joint_index < 0 || joint_index >= impl_->num_joints) return false;
    return impl_->is_wheel[joint_index];
}

double RobotModel::getWheelRadius(int joint_index) const {
    if (joint_index < 0 || joint_index >= impl_->num_joints) return 0.0;
    return impl_->wheel_radius[joint_index];
}

double RobotModel::getJointNominalYInBase(int joint_index) const {
    if (joint_index < 0 || joint_index >= impl_->num_joints) return 0.0;
    return impl_->joint_nominal_y[joint_index];
}

const JointLimits& RobotModel::jointLimits() const {
    return impl_->limits;
}

const std::vector<RotorParams>& RobotModel::rotorParams() const {
    return impl_->rotors;
}

double RobotModel::getLinkMass() const {
    return impl_->link_mass;
}

double RobotModel::getRotorMass() const {
    return impl_->rotor_mass;
}

double RobotModel::getTotalMass() const {
    return impl_->link_mass + impl_->rotor_mass;
}

void RobotModel::updateKinematics(const Eigen::Vector3d& base_pos,
                                  const Eigen::Quaterniond& base_quat,
                                  const Eigen::VectorXd& q_joints,
                                  const Eigen::Vector3d& base_lin_vel,
                                  const Eigen::Vector3d& base_ang_vel,
                                  const Eigen::VectorXd& dq_joints) {
    if (!impl_->loaded) return;
    impl_->fillConfig(base_pos, base_quat, q_joints);
    impl_->fillVelocity(base_lin_vel, base_ang_vel, dq_joints);
    pinocchio::forwardKinematics(impl_->model, *impl_->data, impl_->q_pin, impl_->v_pin);
    pinocchio::computeJointJacobians(impl_->model, *impl_->data, impl_->q_pin);
    pinocchio::updateFramePlacements(impl_->model, *impl_->data);
}

void RobotModel::updateKinematics(const Eigen::Quaterniond& base_quat,
                                  const Eigen::VectorXd& q_joints,
                                  const Eigen::VectorXd& dq_joints) {
    updateKinematics(Eigen::Vector3d::Zero(),
                     base_quat,
                     q_joints,
                     Eigen::Vector3d::Zero(),
                     Eigen::Vector3d::Zero(),
                     dq_joints);
}

Eigen::Vector3d RobotModel::getFootPositionInBase(int leg_index) const {
    if (!impl_->loaded || leg_index < 0 ||
        leg_index >= static_cast<int>(impl_->foot_frame_ids.size())) {
        return Eigen::Vector3d::Zero();
    }
    const pinocchio::SE3 base_M_foot =
        impl_->data->oMi[1].actInv(impl_->data->oMf[impl_->foot_frame_ids[leg_index]]);
    return base_M_foot.translation();
}

Eigen::MatrixXd RobotModel::getFootJacobianInBase(int leg_index) const {
    Eigen::MatrixXd J_out = Eigen::MatrixXd::Zero(3, impl_->num_joints);
    if (!impl_->loaded || leg_index < 0 ||
        leg_index >= static_cast<int>(impl_->foot_frame_ids.size())) {
        return J_out;
    }
    impl_->J_frame_tmp.setZero();
    pinocchio::getFrameJacobian(impl_->model,
                                *impl_->data,
                                impl_->foot_frame_ids[leg_index],
                                pinocchio::LOCAL_WORLD_ALIGNED,
                                impl_->J_frame_tmp);
    const Eigen::Matrix3d R_base_world = impl_->data->oMi[1].rotation().transpose();
    for (int i = 0; i < impl_->num_joints; ++i) {
        J_out.col(i) = R_base_world * impl_->J_frame_tmp.block<3, 1>(0, impl_->canonical_idx_v[i]);
    }
    return J_out;
}

Eigen::Vector3d RobotModel::getFootVelocityInBase(int leg_index,
                                                  const Eigen::VectorXd& dq_joints) const {
    if (!impl_->loaded || dq_joints.size() < impl_->num_joints) {
        return Eigen::Vector3d::Zero();
    }
    return getFootJacobianInBase(leg_index) * dq_joints.head(impl_->num_joints);
}

void RobotModel::computeGravityTorque(const Eigen::Quaterniond& base_quat,
                                      const Eigen::VectorXd& q_joints,
                                      Eigen::VectorXd& tau_out) const {
    if (!impl_->loaded) return;
    if (tau_out.size() != impl_->num_joints) {
        tau_out.resize(impl_->num_joints);
    }
    impl_->fillConfig(Eigen::Vector3d::Zero(), base_quat, q_joints);
    pinocchio::rnea(impl_->model, *impl_->data, impl_->q_pin, impl_->v_zero, impl_->a_zero);
    for (int i = 0; i < impl_->num_joints; ++i) {
        tau_out[i] = impl_->data->tau[impl_->canonical_idx_v[i]];
    }
}

Eigen::VectorXd RobotModel::computeGravityTorque(const Eigen::Quaterniond& base_quat,
                                                 const Eigen::VectorXd& q_joints) const {
    Eigen::VectorXd tau(impl_->num_joints);
    computeGravityTorque(base_quat, q_joints, tau);
    return tau;
}

void RobotModel::computeMassMatrix(const Eigen::Quaterniond& base_quat,
                                   const Eigen::VectorXd& q_joints,
                                   Eigen::MatrixXd& M_out) const {
    if (!impl_->loaded) return;
    const int nv = 6 + impl_->num_joints;
    if (M_out.rows() != nv || M_out.cols() != nv) {
        M_out.resize(nv, nv);
    }
    impl_->fillConfig(Eigen::Vector3d::Zero(), base_quat, q_joints);
    pinocchio::crba(impl_->model, *impl_->data, impl_->q_pin);
    impl_->data->M.triangularView<Eigen::StrictlyLower>() =
        impl_->data->M.transpose().triangularView<Eigen::StrictlyLower>();
    impl_->data->M.diagonal() += impl_->armature_pin;

    // Reorder actuated rows/cols from Pinocchio DFS order into canonical order.
    auto mapIdx = [&](int k) -> int {
        return (k < 6) ? k : impl_->canonical_idx_v[k - 6];
    };
    for (int r = 0; r < nv; ++r) {
        const int pr = mapIdx(r);
        for (int c = 0; c < nv; ++c) {
            M_out(r, c) = impl_->data->M(pr, mapIdx(c));
        }
    }
}

void RobotModel::computeNonlinearEffects(const Eigen::Vector3d& base_pos,
                                         const Eigen::Quaterniond& base_quat,
                                         const Eigen::VectorXd& q_joints,
                                         const Eigen::Vector3d& base_lin_vel,
                                         const Eigen::Vector3d& base_ang_vel,
                                         const Eigen::VectorXd& dq_joints,
                                         Eigen::VectorXd& nle_out) const {
    if (!impl_->loaded) return;
    const int nv = 6 + impl_->num_joints;
    if (nle_out.size() != nv) {
        nle_out.resize(nv);
    }
    impl_->fillConfig(base_pos, base_quat, q_joints);
    impl_->fillVelocity(base_lin_vel, base_ang_vel, dq_joints);
    pinocchio::nonLinearEffects(impl_->model, *impl_->data, impl_->q_pin, impl_->v_pin);
    nle_out.head<6>() = impl_->data->nle.head<6>();
    for (int i = 0; i < impl_->num_joints; ++i) {
        nle_out[6 + i] = impl_->data->nle[impl_->canonical_idx_v[i]];
    }
}

Eigen::Matrix3d RobotModel::computeCompositeInertia(const Eigen::VectorXd& q_nominal) const {
    if (!impl_->loaded) {
        return Eigen::Matrix3d::Identity();
    }
    impl_->fillConfig(Eigen::Vector3d::Zero(), Eigen::Quaterniond::Identity(), q_nominal);
    pinocchio::ccrba(impl_->model, *impl_->data, impl_->q_pin, impl_->v_zero);
    return impl_->data->Ig.inertia().matrix();
}

bool RobotModel::hasImuFrame() const {
    return impl_->has_imu_frame;
}

Eigen::Matrix3d RobotModel::getImuRotationInBase() const {
    return impl_->R_base_imu;
}

Eigen::Vector3d RobotModel::getImuPositionInBase() const {
    return impl_->p_base_imu;
}

void RobotModel::transformImuToBase(const Eigen::Quaterniond& q_world_imu,
                                    const Eigen::Vector3d& gyro_imu,
                                    const Eigen::Vector3d& accel_imu,
                                    Eigen::Quaterniond& q_world_base,
                                    Eigen::Vector3d& gyro_base,
                                    Eigen::Vector3d& accel_base) const {
    const Eigen::Quaterniond qn = safeNormalize(q_world_imu);
    q_world_base = (qn * impl_->q_base_imu.conjugate()).normalized();
    gyro_base = impl_->R_base_imu * gyro_imu;
    // Remove centripetal acceleration from IMU lever arm: a_base = R * a_imu - w x (w x r)
    accel_base = impl_->R_base_imu * accel_imu -
                 gyro_base.cross(gyro_base.cross(impl_->p_base_imu));
}

void RobotModel::clampPosition(Eigen::VectorXd& q) const {
    const int n = std::min<int>(impl_->num_joints, static_cast<int>(q.size()));
    for (int i = 0; i < n; ++i) {
        if (impl_->is_continuous[i]) continue;
        q[i] = std::clamp(q[i], impl_->limits.position_min[i], impl_->limits.position_max[i]);
    }
}

void RobotModel::clampVelocity(Eigen::VectorXd& dq) const {
    const int n = std::min<int>(impl_->num_joints, static_cast<int>(dq.size()));
    for (int i = 0; i < n; ++i) {
        const double vmax = impl_->limits.velocity_max[i];
        dq[i] = std::clamp(dq[i], -vmax, vmax);
    }
}

void RobotModel::clampTorque(Eigen::VectorXd& tau) const {
    const int n = std::min<int>(impl_->num_joints, static_cast<int>(tau.size()));
    for (int i = 0; i < n; ++i) {
        const double tmax = impl_->limits.torque_max[i];
        tau[i] = std::clamp(tau[i], -tmax, tmax);
    }
}

int RobotModel::checkPositionLimits(const Eigen::VectorXd& q, double margin) const {
    const int n = std::min<int>(impl_->num_joints, static_cast<int>(q.size()));
    for (int i = 0; i < n; ++i) {
        if (impl_->is_continuous[i]) continue;
        if (q[i] < impl_->limits.position_min[i] - margin ||
            q[i] > impl_->limits.position_max[i] + margin) {
            return i;
        }
    }
    return -1;
}

int RobotModel::checkVelocityLimits(const Eigen::VectorXd& dq, double margin) const {
    const int n = std::min<int>(impl_->num_joints, static_cast<int>(dq.size()));
    for (int i = 0; i < n; ++i) {
        if (std::abs(dq[i]) > impl_->limits.velocity_max[i] + margin) {
            return i;
        }
    }
    return -1;
}

int RobotModel::checkTorqueLimits(const Eigen::VectorXd& tau, double margin) const {
    const int n = std::min<int>(impl_->num_joints, static_cast<int>(tau.size()));
    for (int i = 0; i < n; ++i) {
        if (std::abs(tau[i]) > impl_->limits.torque_max[i] + margin) {
            return i;
        }
    }
    return -1;
}

Eigen::Vector3d RobotModel::projectedGravity(const Eigen::Quaterniond& q_world_base) {
    const Eigen::Quaterniond qn = safeNormalize(q_world_base);
    return qn.conjugate() * Eigen::Vector3d(0.0, 0.0, -1.0);
}

} // namespace core
} // namespace cerebellum
