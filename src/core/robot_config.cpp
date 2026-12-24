#include "core/robot_config.hpp"

#include <algorithm>
#include <cctype>
#include <filesystem>
#include <iostream>
#include <yaml-cpp/yaml.h>

namespace cerebellum {
namespace core {

namespace {

std::string toLowerCopy(std::string s) {
    std::transform(s.begin(), s.end(), s.begin(),
                   [](unsigned char c) { return static_cast<char>(std::tolower(c)); });
    return s;
}

JointControlMode parseControlMode(const std::string& mode_str) {
    const std::string m = toLowerCopy(mode_str);
    if (m == "velocity" || m == "vel" || m == "wheel") {
        return JointControlMode::VELOCITY;
    }
    if (m == "torque" || m == "tau") {
        return JointControlMode::TORQUE;
    }
    return JointControlMode::POSITION_PD;
}

std::string resolvePathRelativeToConfig(const std::string& config_filepath,
                                        const std::string& path_value) {
    if (path_value.empty()) {
        return path_value;
    }
    namespace fs = std::filesystem;
    fs::path p(path_value);
    if (p.is_absolute() || fs::exists(p)) {
        return p.string();
    }
    fs::path cfg_dir = fs::path(config_filepath).parent_path();
    if (!cfg_dir.empty()) {
        fs::path rel_to_cfg = cfg_dir / p;
        if (fs::exists(rel_to_cfg)) {
            return rel_to_cfg.string();
        }
        fs::path repo_root = cfg_dir.parent_path();
        if (!repo_root.empty()) {
            fs::path rel_to_root = repo_root / p;
            if (fs::exists(rel_to_root)) {
                return rel_to_root.string();
            }
        }
    }
    return path_value;
}

} // namespace

RobotType parseRobotType(const std::string& type_str) {
    const std::string s = toLowerCopy(type_str);
    if (s == "quadruped" || s == "quad" || s == "legged") {
        return RobotType::QUADRUPED;
    }
    if (s == "wheeled_legged" || s == "wheeled-legged" || s == "wheeled" || s == "wheel_legged") {
        return RobotType::WHEELED_LEGGED;
    }
    return RobotType::AUTO;
}

std::string robotTypeToString(RobotType type) {
    switch (type) {
        case RobotType::QUADRUPED: return "quadruped";
        case RobotType::WHEELED_LEGGED: return "wheeled_legged";
        case RobotType::AUTO:
        default: return "auto";
    }
}

bool loadRobotConfig(const std::string& filepath, RobotConfig& config) {
    try {
        YAML::Node root = YAML::LoadFile(filepath);

        if (root["robot_type"]) {
            config.model.robot_type = parseRobotType(root["robot_type"].as<std::string>());
        }
        if (root["urdf_path"]) {
            config.model.urdf_path = resolvePathRelativeToConfig(
                filepath, root["urdf_path"].as<std::string>());
        }
        config.enable_gravity_comp =
            root["enable_gravity_comp"].as<bool>(config.enable_gravity_comp);
        config.control_frequency = root["control_frequency"].as<double>(1000.0);
        config.policy_frequency = root["policy_frequency"].as<double>(50.0);
        config.max_roll = root["max_roll"].as<double>(0.785);
        config.max_pitch = root["max_pitch"].as<double>(0.785);
        config.comm_timeout_us = root["comm_timeout_us"].as<uint64_t>(50000);

        if (root["model"]) {
            const auto& model = root["model"];
            if (model["robot_type"]) {
                config.model.robot_type = parseRobotType(model["robot_type"].as<std::string>());
            }
            if (model["urdf_path"]) {
                config.model.urdf_path = resolvePathRelativeToConfig(
                    filepath, model["urdf_path"].as<std::string>());
            }
            config.model.imu_frame =
                model["imu_frame"].as<std::string>(config.model.imu_frame);
            if (model["foot_frames"]) {
                config.model.foot_frames =
                    model["foot_frames"].as<std::vector<std::string>>();
            }
            if (model["joint_names"]) {
                config.model.joint_names =
                    model["joint_names"].as<std::vector<std::string>>();
            }
            config.model.wheel_radius =
                model["wheel_radius"].as<double>(config.model.wheel_radius);
            config.model.track_width =
                model["track_width"].as<double>(config.model.track_width);
        }

        if (root["motors"]) {
            config.motors.clear();
            for (const auto& m : root["motors"]) {
                MotorConfig mc;
                mc.id = m["id"].as<int>();
                mc.can_iface = m["can_iface"].as<std::string>();
                mc.name = m["name"].as<std::string>();
                mc.protocol = m["protocol"].as<std::string>("robstride");
                mc.master_id = m["master_id"].as<int>(0xFD);
                mc.actuator_type = m["actuator_type"].as<int>(3);
                mc.direction = m["direction"].as<double>(1.0);
                mc.zero_offset = m["zero_offset"].as<double>(0.0);
                mc.kp_default = m["kp_default"].as<double>(50.0);
                mc.kd_default = m["kd_default"].as<double>(2.0);
                if (m["control_mode"]) {
                    mc.default_mode = parseControlMode(m["control_mode"].as<std::string>());
                }
                config.motors.push_back(mc);
            }
            std::sort(config.motors.begin(), config.motors.end(),
                      [](const MotorConfig& a, const MotorConfig& b) { return a.id < b.id; });
        }

        if (root["default_stand_position"]) {
            const auto& stand = root["default_stand_position"].as<std::vector<double>>();
            config.default_stand_position =
                Eigen::Map<const Eigen::VectorXd>(stand.data(), stand.size());
        }

        if (root["imu"]) {
            const auto& imu = root["imu"];
            config.imu.protocol = imu["protocol"].as<std::string>(config.imu.protocol);
            config.imu.port = imu["port"].as<std::string>(config.imu.port);
            config.imu.baud = imu["baud"].as<int>(config.imu.baud);
            config.imu.read_timeout_ms = imu["read_timeout_ms"].as<int>(config.imu.read_timeout_ms);
        }

        if (root["rc"]) {
            const auto& rc = root["rc"];
            config.rc.enabled = rc["enabled"].as<bool>(config.rc.enabled);
            config.rc.protocol = rc["protocol"].as<std::string>(config.rc.protocol);
            config.rc.port = rc["port"].as<std::string>(config.rc.port);
            config.rc.read_timeout_ms = rc["read_timeout_ms"].as<int>(config.rc.read_timeout_ms);
            config.rc.signal_timeout_ms =
                rc["signal_timeout_ms"].as<int>(config.rc.signal_timeout_ms);
            config.rc.ch_vx = rc["ch_vx"].as<int>(config.rc.ch_vx);
            config.rc.ch_vy = rc["ch_vy"].as<int>(config.rc.ch_vy);
            config.rc.ch_yaw = rc["ch_yaw"].as<int>(config.rc.ch_yaw);
            config.rc.ch_arm = rc["ch_arm"].as<int>(config.rc.ch_arm);
            config.rc.ch_mode = rc["ch_mode"].as<int>(config.rc.ch_mode);
            config.rc.ch_aux = rc["ch_aux"].as<int>(config.rc.ch_aux);
            config.rc.raw_min = rc["raw_min"].as<int>(config.rc.raw_min);
            config.rc.raw_center = rc["raw_center"].as<int>(config.rc.raw_center);
            config.rc.raw_max = rc["raw_max"].as<int>(config.rc.raw_max);
            config.rc.switch_low_thresh =
                rc["switch_low_thresh"].as<int>(config.rc.switch_low_thresh);
            config.rc.switch_high_thresh =
                rc["switch_high_thresh"].as<int>(config.rc.switch_high_thresh);
            config.rc.invert_vx = rc["invert_vx"].as<bool>(config.rc.invert_vx);
            config.rc.invert_vy = rc["invert_vy"].as<bool>(config.rc.invert_vy);
            config.rc.invert_yaw = rc["invert_yaw"].as<bool>(config.rc.invert_yaw);
            config.rc.deadband = rc["deadband"].as<double>(config.rc.deadband);
            config.rc.smoothing_alpha = rc["smoothing_alpha"].as<double>(config.rc.smoothing_alpha);
            config.rc.max_vx = rc["max_vx"].as<double>(config.rc.max_vx);
            config.rc.max_vy = rc["max_vy"].as<double>(config.rc.max_vy);
            config.rc.max_yaw_rate = rc["max_yaw_rate"].as<double>(config.rc.max_yaw_rate);
            config.rc.mode_low_state =
                rc["mode_low_state"].as<std::string>(config.rc.mode_low_state);
            config.rc.mode_mid_state =
                rc["mode_mid_state"].as<std::string>(config.rc.mode_mid_state);
            config.rc.mode_high_state =
                rc["mode_high_state"].as<std::string>(config.rc.mode_high_state);
            config.rc.aux_high_state =
                rc["aux_high_state"].as<std::string>(config.rc.aux_high_state);
        }

        if (root["safety"]) {
            const auto& safety = root["safety"];
            config.safety.damping_kd = safety["damping_kd"].as<double>(config.safety.damping_kd);
            config.safety.wheel_damping_kd =
                safety["wheel_damping_kd"].as<double>(config.safety.wheel_damping_kd);
            config.safety.bench_torque_limit =
                safety["bench_torque_limit"].as<double>(config.safety.bench_torque_limit);
            config.safety.action_timeout_us =
                safety["action_timeout_us"].as<uint64_t>(config.safety.action_timeout_us);
            config.safety.action_filter_hz =
                safety["action_filter_hz"].as<double>(config.safety.action_filter_hz);
        }

        if (root["realtime"]) {
            const auto& rt = root["realtime"];
            config.realtime.enable_rt = rt["enable_rt"].as<bool>(config.realtime.enable_rt);
            config.realtime.motor_priority =
                rt["motor_priority"].as<int>(config.realtime.motor_priority);
            config.realtime.motion_priority =
                rt["motion_priority"].as<int>(config.realtime.motion_priority);
            config.realtime.safety_priority =
                rt["safety_priority"].as<int>(config.realtime.safety_priority);
            config.realtime.motor_cpu = rt["motor_cpu"].as<int>(config.realtime.motor_cpu);
            config.realtime.motion_cpu = rt["motion_cpu"].as<int>(config.realtime.motion_cpu);
            config.realtime.safety_cpu = rt["safety_cpu"].as<int>(config.realtime.safety_cpu);
        }

        if (root["estop"]) {
            const auto& estop = root["estop"];
            config.estop.enabled = estop["enabled"].as<bool>(config.estop.enabled);
            config.estop.chip = estop["chip"].as<std::string>(config.estop.chip);
            config.estop.line = estop["line"].as<unsigned int>(config.estop.line);
            config.estop.bias = estop["bias"].as<std::string>(config.estop.bias);
            config.estop.active_low = estop["active_low"].as<bool>(config.estop.active_low);
            config.estop.poll_interval_ms =
                estop["poll_interval_ms"].as<int>(config.estop.poll_interval_ms);
            config.estop.debounce_ms = estop["debounce_ms"].as<int>(config.estop.debounce_ms);
        }

        if (root["state_light"]) {
            const auto& light = root["state_light"];
            config.state_light.enabled = light["enabled"].as<bool>(config.state_light.enabled);
            config.state_light.device =
                light["device"].as<std::string>(config.state_light.device);
            config.state_light.speed_hz =
                light["speed_hz"].as<uint32_t>(config.state_light.speed_hz);
            config.state_light.brightness =
                light["brightness"].as<int>(config.state_light.brightness);
            config.state_light.update_period_ms =
                light["update_period_ms"].as<int>(config.state_light.update_period_ms);
            config.state_light.state_timeout_ms =
                light["state_timeout_ms"].as<int>(config.state_light.state_timeout_ms);
            config.state_light.safety_timeout_ms =
                light["safety_timeout_ms"].as<int>(config.state_light.safety_timeout_ms);
        }

        return true;
    } catch (const std::exception& e) {
        std::cerr << "Failed to load robot config: " << e.what() << std::endl;
        return false;
    }
}

} // namespace core
} // namespace cerebellum
