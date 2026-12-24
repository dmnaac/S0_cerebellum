#include "drivers/robstride_motor_adapter.hpp"

namespace cerebellum {
namespace drivers {

bool RobStrideMotorAdapter::init(const core::MotorConfig& config) {
    direction_ = (config.direction < 0.0) ? -1.0 : 1.0;
    zero_offset_ = config.zero_offset;

    // RobStrideMotor opens its own SocketCAN socket in the constructor
    // (it calls exit(1) on failure — config must be validated beforehand).
    motor_ = std::make_unique<RobStrideMotor>(
        config.can_iface,
        static_cast<uint8_t>(config.master_id),
        static_cast<uint8_t>(config.id),
        config.actuator_type);
    return motor_ != nullptr;
}

bool RobStrideMotorAdapter::enable() {
    if (!motor_) return false;
    storeFeedback(motor_->enable_motor());
    return true;
}

bool RobStrideMotorAdapter::disable() {
    if (!motor_) return false;
    motor_->Disenable_Motor(0);
    return true;
}

bool RobStrideMotorAdapter::setCommand(double pos, double vel, double kp, double kd,
                                       double torque) {
    if (!motor_) return false;
    const double hw_pos = direction_ * pos + zero_offset_;
    const double hw_vel = direction_ * vel;
    const double hw_torque = direction_ * torque;

    // RobStrideMotor argument order is (torque, position, velocity, kp, kd);
    // the feedback frame arrives synchronously as the return value.
    storeFeedback(motor_->send_motion_command(
        static_cast<float>(hw_torque),
        static_cast<float>(hw_pos),
        static_cast<float>(hw_vel),
        static_cast<float>(kp),
        static_cast<float>(kd)));
    return true;
}

bool RobStrideMotorAdapter::readState(JointState& state) {
    state = last_state_;
    return true;
}

void RobStrideMotorAdapter::storeFeedback(
    const std::tuple<float, float, float, float>& fb) {
    last_state_.position = direction_ * (static_cast<double>(std::get<0>(fb)) - zero_offset_);
    last_state_.velocity = direction_ * static_cast<double>(std::get<1>(fb));
    last_state_.torque = direction_ * static_cast<double>(std::get<2>(fb));
    last_state_.temperature = std::get<3>(fb);
    last_state_.error = motor_ ? static_cast<int16_t>(motor_->fault_code_ & 0xFFFF) : 0;
}

} // namespace drivers
} // namespace cerebellum
