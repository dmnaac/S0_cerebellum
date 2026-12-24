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
