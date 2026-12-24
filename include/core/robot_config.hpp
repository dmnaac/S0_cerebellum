#pragma once

#include <Eigen/Core>
#include <cstdint>
#include <string>
#include <vector>

namespace cerebellum {
namespace core {

enum class RobotType {
    AUTO = 0,            // Auto-detect from URDF (<robot type="..."> or continuous wheel joints)
    QUADRUPED = 1,       // Standard point-foot quadruped (e.g., 12-DOF revolute legs)
    WHEELED_LEGGED = 2,  // Wheeled-legged quadruped (e.g., 12 leg joints + 4 continuous wheels)
};

enum class JointControlMode : int8_t {
    POSITION_PD = 0,
    VELOCITY = 1,
    TORQUE = 2,
};

RobotType parseRobotType(const std::string& type_str);
std::string robotTypeToString(RobotType type);

struct MotorConfig {
    int id = 0;
    std::string can_iface;
    std::string name;
    std::string protocol = "robstride";  // motor driver protocol, e.g. "robstride"
    int master_id = 0xFD;                // host CAN ID on the bus
    int actuator_type = 3;               // RobStride actuator model (3 = RS03)
    double direction = 1.0;              // +1.0 or -1.0 polarity alignment to URDF axis
    double zero_offset = 0.0;            // rad offset between encoder zero and URDF zero
    double kp_default = 50.0;
    double kd_default = 2.0;
    JointControlMode default_mode = JointControlMode::POSITION_PD;
};

struct ModelConfig {
    RobotType robot_type = RobotType::AUTO;
    std::string urdf_path = "config/urdf/quad_cerebellum.urdf";
    std::string imu_frame = "imu_link";
    std::vector<std::string> foot_frames = {"LF_foot", "RF_foot", "LH_foot", "RH_foot"};
    // Empty means infer canonical joint order directly from the URDF.
    std::vector<std::string> joint_names;
    double wheel_radius = 0.09;  // Fallback wheel radius (m) if not specified in URDF
    double track_width = 0.32;   // Lateral distance between left and right wheels (m)
};

struct ImuConfig {
    std::string protocol = "hipnuc";  // IMU driver protocol
    std::string port = "/dev/ttyUSB0";
    int baud = 921600;
    int read_timeout_ms = 100;
};

struct RcConfig {
    bool enabled = true;
    std::string protocol = "sbus";
    std::string port = "/dev/ttyS3";
    int read_timeout_ms = 20;
    int signal_timeout_ms = 300;  // Link-loss failsafe timeout

    // 0-based SBUS channel indices (16 channels: 0..15)
    int ch_vx = 2;
    int ch_vy = 3;
    int ch_yaw = 0;
    int ch_arm = 4;    // 2- or 3-pos switch: high = armed, low = E-Stop/passive
    int ch_mode = 5;   // 3-pos switch: low / mid / high state selection
    int ch_aux = 6;    // Optional secondary switch (e.g., high = crouch / alternate gait)

    // SBUS raw range (standard FrSky/Futaba/AT9S: 172..1811, center 992)
    int raw_min = 172;
    int raw_center = 992;
    int raw_max = 1811;
    int switch_low_thresh = 600;
    int switch_high_thresh = 1400;

    bool invert_vx = false;
    bool invert_vy = false;
    bool invert_yaw = false;

    double deadband = 0.05;
    double smoothing_alpha = 0.2;  // First-order stick filter [0..1]
    double max_vx = 0.8;
    double max_vy = 0.4;
    double max_yaw_rate = 1.0;

    std::string mode_low_state = "passive";
    std::string mode_mid_state = "stand";
    std::string mode_high_state = "trot";
    std::string aux_high_state = "crouch";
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

struct SafetyConfig {
    double damping_kd = 3.0;           // Pure viscous damping Kd during EDAMP / watchdog
    double wheel_damping_kd = 1.5;     // Wheel braking Kd during EDAMP / watchdog
    double bench_torque_limit = 0.0;   // >0 caps all joint torques (bench "wimp" mode, Nm)
    uint64_t action_timeout_us = 200000;  // 200 ms RL_ACTION watchdog in motion_control_node
    double action_filter_hz = 0.0;     // >0 enables 1 kHz low-pass filter on interpolated targets
};

struct RealtimeConfig {
    bool enable_rt = true;
    int motor_priority = 85;
    int motion_priority = 80;
    int safety_priority = 75;
    int motor_cpu = -1;   // >=0 pins node to specific CPU core (e.g. RK3588 A76 cores 4..7)
    int motion_cpu = -1;
    int safety_cpu = -1;
};

struct RobotConfig {
    std::vector<MotorConfig> motors;
    Eigen::VectorXd default_stand_position;
    ModelConfig model;
    ImuConfig imu;
    RcConfig rc;
    EstopConfig estop;
    StateLightConfig state_light;
    SafetyConfig safety;
    RealtimeConfig realtime;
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
