#include <lcm/lcm-cpp.hpp>
#include <quad/joint_state_t.hpp>
#include <quad/motor_cmd_t.hpp>
#include <quad/safety_status_t.hpp>

#include "core/robot_config.hpp"
#include "core/rt_utils.hpp"
#include "drivers/joint_motor.hpp"

#include <algorithm>
#include <chrono>
#include <condition_variable>
#include <csignal>
#include <iostream>
#include <map>
#include <memory>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

namespace {

volatile std::sig_atomic_t g_stop = 0;

void onSignal(int) {
    g_stop = 1;
}

uint64_t monotonicUs() {
    return static_cast<uint64_t>(
        std::chrono::duration_cast<std::chrono::microseconds>(
            std::chrono::steady_clock::now().time_since_epoch())
            .count());
}

struct MotorCommandItem {
    double pos = 0.0;
    double vel = 0.0;
    double kp = 0.0;
    double kd = 0.0;
    double tau = 0.0;
};

struct BusGroup {
    std::string can_iface;
    std::vector<size_t> motor_indices;
};

} // namespace

struct MotorDriverContext {
    lcm::LCM lcm;
    cerebellum::core::RobotConfig motors_config;
    cerebellum::core::RobotConfig robot_config;
    std::vector<std::unique_ptr<cerebellum::drivers::JointMotor>> motors;

    quad::motor_cmd_t latest_cmd{};
    quad::safety_status_t latest_safety{};
    quad::joint_state_t joint_state{};

    bool cmd_ready = false;
    bool safety_received = false;
    uint64_t last_cmd_rx_us = 0;
    uint64_t last_safety_rx_us = 0;
    bool motors_enabled = false;

    std::vector<MotorCommandItem> pending_cmds;
    std::vector<cerebellum::drivers::JointState> feedback_states;
};

void motorCmdHandler(const lcm::ReceiveBuffer* /*rbuf*/, const std::string& /*channel*/,
                     const quad::motor_cmd_t* msg, MotorDriverContext* ctx) {
    ctx->latest_cmd = *msg;
    ctx->last_cmd_rx_us = monotonicUs();
    ctx->cmd_ready = true;
}

void safetyHandler(const lcm::ReceiveBuffer* /*rbuf*/, const std::string& /*channel*/,
                   const quad::safety_status_t* msg, MotorDriverContext* ctx) {
    ctx->latest_safety = *msg;
    ctx->last_safety_rx_us = monotonicUs();
    ctx->safety_received = true;
}

// Persistent per-CAN-bus worker pool so 4 CAN interfaces (can0..can3) execute
// synchronous motor send/receive transactions in parallel at 1 kHz.
class ParallelBusExecutor {
public:
    ParallelBusExecutor(MotorDriverContext& ctx, std::vector<BusGroup> groups)
        : ctx_(ctx), groups_(std::move(groups)) {
        if (groups_.size() > 1) {
            workers_.reserve(groups_.size());
            for (size_t b = 0; b < groups_.size(); ++b) {
                workers_.emplace_back(&ParallelBusExecutor::workerLoop, this, b);
            }
        }
    }

    ~ParallelBusExecutor() {
        stop();
    }

    void executeAll() {
        if (groups_.size() <= 1) {
            for (size_t b = 0; b < groups_.size(); ++b) {
                runBus(b);
            }
            return;
        }
        {
            std::lock_guard<std::mutex> lk(mtx_);
            completed_ = 0;
            ++generation_;
        }
        cv_start_.notify_all();

        std::unique_lock<std::mutex> lk(mtx_);
        cv_done_.wait(lk, [&]() { return completed_ == groups_.size(); });
    }

    void stop() {
        if (workers_.empty()) return;
        {
            std::lock_guard<std::mutex> lk(mtx_);
            shutdown_ = true;
        }
        cv_start_.notify_all();
        for (auto& t : workers_) {
            if (t.joinable()) t.join();
        }
        workers_.clear();
    }

private:
    void runBus(size_t bus_idx) {
        for (size_t i : groups_[bus_idx].motor_indices) {
            const auto& c = ctx_.pending_cmds[i];
            ctx_.motors[i]->setCommand(c.pos, c.vel, c.kp, c.kd, c.tau);
            ctx_.motors[i]->readState(ctx_.feedback_states[i]);
        }
    }

    void workerLoop(size_t bus_idx) {
        uint64_t my_gen = 0;
        while (true) {
            {
                std::unique_lock<std::mutex> lk(mtx_);
                cv_start_.wait(lk, [&]() { return shutdown_ || generation_ != my_gen; });
                if (shutdown_) return;
                my_gen = generation_;
            }
            runBus(bus_idx);
            {
                std::lock_guard<std::mutex> lk(mtx_);
                ++completed_;
                if (completed_ == groups_.size()) {
                    cv_done_.notify_one();
                }
            }
        }
    }

    MotorDriverContext& ctx_;
    std::vector<BusGroup> groups_;
    std::vector<std::thread> workers_;
    std::mutex mtx_;
    std::condition_variable cv_start_;
    std::condition_variable cv_done_;
    uint64_t generation_ = 0;
    size_t completed_ = 0;
    bool shutdown_ = false;
};

int main(int argc, char** argv) {
    std::string motors_cfg_file = "config/motors.yaml";
    std::string robot_cfg_file = "config/robot.yaml";
    if (argc > 1) {
        motors_cfg_file = argv[1];
    }
    if (argc > 2) {
        robot_cfg_file = argv[2];
    }

    std::signal(SIGINT, onSignal);
    std::signal(SIGTERM, onSignal);

    MotorDriverContext ctx;
    if (!ctx.lcm.good()) {
        std::cerr << "motor_driver_node: LCM init failed" << std::endl;
        return -1;
    }

    if (!cerebellum::core::loadRobotConfig(motors_cfg_file, ctx.motors_config)) {
        std::cerr << "motor_driver_node: failed to load " << motors_cfg_file << std::endl;
        return -1;
    }
    // Optional robot.yaml for watchdog timeout, damping Kd, and RT scheduling settings.
    cerebellum::core::loadRobotConfig(robot_cfg_file, ctx.robot_config);

    if (ctx.motors_config.motors.empty()) {
        std::cerr << "motor_driver_node: no motors in config" << std::endl;
        return -1;
    }

    const size_t num_motors = ctx.motors_config.motors.size();
    ctx.pending_cmds.resize(num_motors);
    ctx.feedback_states.resize(num_motors);

    ctx.joint_state.num_joints = static_cast<int32_t>(num_motors);
    ctx.joint_state.position.assign(num_motors, 0.0f);
    ctx.joint_state.velocity.assign(num_motors, 0.0f);
    ctx.joint_state.torque.assign(num_motors, 0.0f);
    ctx.joint_state.temperature.assign(num_motors, 0.0f);
    ctx.joint_state.error.assign(num_motors, 0);

    std::map<std::string, std::vector<size_t>> bus_map;
    ctx.motors.reserve(num_motors);
    for (size_t i = 0; i < num_motors; ++i) {
        const auto& mc = ctx.motors_config.motors[i];
        auto motor = cerebellum::drivers::createMotor(mc);
        if (!motor) {
            std::cerr << "motor_driver_node: unsupported protocol '" << mc.protocol
                      << "' for motor " << mc.name << std::endl;
            return -1;
        }
        if (!motor->init(mc)) {
            std::cerr << "motor_driver_node: failed to init motor " << mc.name << std::endl;
            return -1;
        }
        ctx.motors.push_back(std::move(motor));
        bus_map[mc.can_iface].push_back(i);
    }

    std::vector<BusGroup> bus_groups;
    bus_groups.reserve(bus_map.size());
    for (auto& [iface, indices] : bus_map) {
        bus_groups.push_back(BusGroup{iface, std::move(indices)});
    }

    if (ctx.robot_config.realtime.enable_rt) {
        cerebellum::core::configureRealtimeThread(
            "motor_driver_node", ctx.robot_config.realtime.motor_priority,
            ctx.robot_config.realtime.motor_cpu);
    }

    ParallelBusExecutor executor(ctx, std::move(bus_groups));

    // Safe startup: keep motors disabled until first valid non-E-Stop MOTOR_CMD arrives.
    ctx.motors_enabled = false;
    bool watchdog_warned = false;

    ctx.lcm.subscribeFunction("MOTOR_CMD", &motorCmdHandler, &ctx);
    ctx.lcm.subscribeFunction("SAFETY_STATUS", &safetyHandler, &ctx);

    std::cout << "motor_driver_node started (" << num_motors << " joints across "
              << bus_map.size() << " CAN bus(es), waiting for safe MOTOR_CMD)" << std::endl;

    cerebellum::core::RealtimeLoopTimer timer(ctx.robot_config.control_frequency,
                                              "motor_driver_node");

    while (!g_stop) {
        timer.beginIteration();

        ctx.lcm.handleTimeout(0);
        const uint64_t now_us = monotonicUs();

        const bool estop_active = ctx.safety_received && ctx.latest_safety.e_stop;
        const bool edamp_active = ctx.safety_received && ctx.latest_safety.e_damp;
        const bool cmd_timed_out =
            !ctx.cmd_ready || (now_us - ctx.last_cmd_rx_us > ctx.robot_config.comm_timeout_us);

        if (estop_active) {
            if (ctx.motors_enabled) {
                std::cerr << "motor_driver_node: E-STOP active (" << ctx.latest_safety.message
                          << ") -> zero torque & disabling motors" << std::endl;
                for (size_t i = 0; i < num_motors; ++i) {
                    ctx.pending_cmds[i] = MotorCommandItem{};
                }
                executor.executeAll();
                for (auto& m : ctx.motors) {
                    m->disable();
                }
                ctx.motors_enabled = false;
            }
        } else if (edamp_active || (ctx.motors_enabled && cmd_timed_out)) {
            if (cmd_timed_out && !watchdog_warned) {
                std::cerr << "motor_driver_node: MOTOR_CMD watchdog timeout -> EDAMP mode"
                          << std::endl;
                watchdog_warned = true;
            }
            for (size_t i = 0; i < num_motors; ++i) {
                const bool is_wheel =
                    (ctx.motors_config.motors[i].default_mode ==
                     cerebellum::core::JointControlMode::VELOCITY);
                ctx.pending_cmds[i] = MotorCommandItem{
                    0.0, 0.0, 0.0,
                    is_wheel ? ctx.robot_config.safety.wheel_damping_kd
                             : ctx.robot_config.safety.damping_kd,
                    0.0};
            }
            executor.executeAll();
        } else if (ctx.cmd_ready && !cmd_timed_out) {
            watchdog_warned = false;
            if (!ctx.motors_enabled) {
                std::cout << "motor_driver_node: enabling " << num_motors << " motors..."
                          << std::endl;
                for (auto& m : ctx.motors) {
                    m->enable();
                }
                ctx.motors_enabled = true;
            }

            const size_t cmd_n = std::min<size_t>(
                num_motors, static_cast<size_t>(std::max(0, ctx.latest_cmd.num_joints)));
            for (size_t i = 0; i < num_motors; ++i) {
                MotorCommandItem c{};
                int8_t mode = static_cast<int8_t>(ctx.motors_config.motors[i].default_mode);
                if (i < cmd_n) {
                    if (i < ctx.latest_cmd.position.size()) c.pos = ctx.latest_cmd.position[i];
                    if (i < ctx.latest_cmd.velocity.size()) c.vel = ctx.latest_cmd.velocity[i];
                    if (i < ctx.latest_cmd.kp.size()) c.kp = ctx.latest_cmd.kp[i];
                    if (i < ctx.latest_cmd.kd.size()) c.kd = ctx.latest_cmd.kd[i];
                    if (i < ctx.latest_cmd.torque.size()) c.tau = ctx.latest_cmd.torque[i];
                    if (i < ctx.latest_cmd.control_mode.size()) mode = ctx.latest_cmd.control_mode[i];
                }

                const auto jmode = static_cast<cerebellum::core::JointControlMode>(mode);
                if (jmode == cerebellum::core::JointControlMode::VELOCITY) {
                    c.pos = 0.0;
                    c.kp = 0.0;
                } else if (jmode == cerebellum::core::JointControlMode::TORQUE) {
                    c.pos = 0.0;
                    c.vel = 0.0;
                    c.kp = 0.0;
                    c.kd = 0.0;
                }
                ctx.pending_cmds[i] = c;
            }
            executor.executeAll();
        }

        // Always publish latest motor feedback once motors have been polled
        if (ctx.motors_enabled || ctx.cmd_ready) {
            for (size_t i = 0; i < num_motors; ++i) {
                const auto& js = ctx.feedback_states[i];
                ctx.joint_state.position[i] = static_cast<float>(js.position);
                ctx.joint_state.velocity[i] = static_cast<float>(js.velocity);
                ctx.joint_state.torque[i] = static_cast<float>(js.torque);
                ctx.joint_state.temperature[i] = static_cast<float>(js.temperature);
                ctx.joint_state.error[i] = js.error;
            }
            ctx.joint_state.utime = static_cast<int64_t>(monotonicUs());
            ctx.lcm.publish("JOINT_STATE", &ctx.joint_state);
        }

        timer.endIterationAndWait();
    }

    executor.stop();
    std::cout << "motor_driver_node: disabling motors..." << std::endl;
    for (auto& m : ctx.motors) {
        m->disable();
    }

    return 0;
}
