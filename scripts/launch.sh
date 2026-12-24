#!/bin/bash
# Launch all cerebellum nodes.
# Usage: ./scripts/launch.sh [quadruped|wheeled]

set -e

ROBOT_MODE="${1:-quadruped}"
SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
PROJECT_ROOT="$(cd "$SCRIPT_DIR/.." && pwd)"
BUILD_DIR="$PROJECT_ROOT/build"

case "$ROBOT_MODE" in
    quadruped|quad)
        ROBOT_CFG="$PROJECT_ROOT/config/robot.yaml"
        MOTORS_CFG="$PROJECT_ROOT/config/motors.yaml"
        STATES_CFG="$PROJECT_ROOT/config/states.yaml"
        ;;
    wheeled|wheeled_legged|wheeled-legged)
        ROBOT_CFG="$PROJECT_ROOT/config/robot_wheeled.yaml"
        MOTORS_CFG="$PROJECT_ROOT/config/motors_wheeled.yaml"
        STATES_CFG="$PROJECT_ROOT/config/states_wheeled.yaml"
        ;;
    *)
        echo "Usage: $0 [quadruped|wheeled]" >&2
        exit 1
        ;;
esac

echo "Launching cerebellum in '$ROBOT_MODE' mode (robot_cfg=$ROBOT_CFG)"

# Setup CAN
"$SCRIPT_DIR/setup_can.sh"

# Launch nodes
cd "$BUILD_DIR"

# Power board first: rail power must be up before joints are enabled
./power_board_node "$PROJECT_ROOT/config/power.yaml" &
PID_POWER=$!

./battery_node "$PROJECT_ROOT/config/battery.yaml" &
PID_BATTERY=$!

./command_node "$ROBOT_CFG" &
PID_CMD=$!

./sensor_node "$ROBOT_CFG" &
PID_SENSOR=$!

./rl_policy_node "$STATES_CFG" "$ROBOT_CFG" &
PID_RL=$!

./motion_control_node "$ROBOT_CFG" "$MOTORS_CFG" &
PID_MC=$!

./motor_driver_node "$MOTORS_CFG" "$ROBOT_CFG" &
PID_MD=$!

./safety_monitor_node "$ROBOT_CFG" &
PID_SAFETY=$!

./state_light_node "$ROBOT_CFG" &
PID_STATE_LIGHT=$!

./logger_node &
PID_LOGGER=$!

echo "All nodes started. Press Ctrl+C to stop."

function cleanup {
    echo "Stopping nodes..."
    kill $PID_POWER $PID_BATTERY $PID_CMD $PID_SENSOR $PID_RL $PID_MC $PID_MD $PID_SAFETY $PID_STATE_LIGHT $PID_LOGGER 2>/dev/null || true
    wait
}
trap cleanup SIGINT SIGTERM

wait
