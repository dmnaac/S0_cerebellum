#pragma once

#include <Eigen/Core>
#include <cstdint>
#include <string>
#include <vector>

namespace cerebellum {
namespace core {

struct MotorConfig {
    int id;
    std::string can_iface;
    std::string name;
    std::string protocol;   // motor driver protocol, e.g. "robstride"
    int master_id = 0xFD;   // host CAN ID on the bus
    int actuator_type = 3;  // RobStride actuator model (3 = RS03)
    double kp_default = 50.0;
    double kd_default = 2.0;
};

struct ModelConfig {
    std::string urdf_path = "config/urdf/quad_cerebellum.urdf";
    std::string imu_frame = "imu_link";
    std::vector<std::string> foot_frames = {"LF_foot", "RF_foot", "LH_foot", "RH_foot"};
    std::vector<std::string> joint_names = {
        "LF_HIP", "LF_THIGH", "LF_CALF",
        "RF_HIP", "RF_THIGH", "RF_CALF",
        "LH_HIP", "LH_THIGH", "LH_CALF",
        "RH_HIP", "RH_THIGH", "RH_CALF",
    };
};

struct ImuConfig {
    std::string protocol = "hipnuc";  // IMU driver protocol
    std::string port = "/dev/ttyUSB0";
    int baud = 921600;
    int read_timeout_ms = 100;
};

struct EstopConfig {
    bool enabled = true;
    std::string chip = "/dev/gpiochip6";
    unsigned int line = 5;
    std::string bias = "disable";
    bool active_low = true;
    int poll_interval_ms = 20;
    int debounce_ms = 30;
};

struct StateLightConfig {
    bool enabled = true;
    std::string device = "/dev/spidev0.0";
    uint32_t speed_hz = 2400000;
    int brightness = 8;
    int update_period_ms = 50;
    int state_timeout_ms = 500;
    int safety_timeout_ms = 500;
};

struct RobotConfig {
    std::vector<MotorConfig> motors;
    Eigen::VectorXd default_stand_position;
    ModelConfig model;
    ImuConfig imu;
    EstopConfig estop;
    StateLightConfig state_light;
    bool enable_gravity_comp = false;
    double control_frequency = 1000.0;
    double policy_frequency = 50.0;
    double max_roll = 0.785;
    double max_pitch = 0.785;
    uint64_t comm_timeout_us = 50000;
};

bool loadRobotConfig(const std::string& filepath, RobotConfig& config);

} // namespace core
} // namespace cerebellum
