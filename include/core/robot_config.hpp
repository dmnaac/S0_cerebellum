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
    double position_min;
    double position_max;
    double velocity_max;
    double torque_max;
    double kp_default;
    double kd_default;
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
    ImuConfig imu;
    EstopConfig estop;
    StateLightConfig state_light;
    double control_frequency;
    double policy_frequency;
    double max_roll;
    double max_pitch;
    uint64_t comm_timeout_us;
};

bool loadRobotConfig(const std::string& filepath, RobotConfig& config);

} // namespace core
} // namespace cerebellum
