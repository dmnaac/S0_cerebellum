cmake_minimum_required(VERSION 3.16)
project(cerebellum LANGUAGES C CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)

# Options
option(BUILD_TESTS "Build tests" ON)
option(ENABLE_ONNX_RUNTIME "Enable ONNX Runtime backend for OnnxPolicy" ON)

# Find dependencies
find_package(Threads REQUIRED)
find_package(lcm 1.5.3 REQUIRED CONFIG PATHS /usr/local/lib/lcm/cmake NO_DEFAULT_PATH)
include(${LCM_USE_FILE})
find_package(Eigen3 3.3 REQUIRED NO_MODULE)
find_package(yaml-cpp REQUIRED)
find_package(pinocchio REQUIRED)
find_package(PkgConfig REQUIRED)
pkg_check_modules(GPIOD REQUIRED IMPORTED_TARGET libgpiod)
find_package(tinyxml2 QUIET)
if(TARGET tinyxml2::tinyxml2)
    set(TINYXML2_TARGET tinyxml2::tinyxml2)
else()
    pkg_check_modules(TINYXML2 REQUIRED IMPORTED_TARGET tinyxml2)
    set(TINYXML2_TARGET PkgConfig::TINYXML2)
endif()

# Generate LCM types
file(GLOB LCM_TYPES ${CMAKE_SOURCE_DIR}/lcm_types/quad/*.lcm)
lcm_wrap_types(
    CPP_HEADERS LCM_HEADERS
    ${LCM_TYPES}
)

lcm_add_library(cerebellum_lcm CPP ${LCM_HEADERS})
target_include_directories(cerebellum_lcm INTERFACE
    $<BUILD_INTERFACE:${CMAKE_CURRENT_BINARY_DIR}>
)

# Third-party: RobStride motor driver (vendored verbatim, do not modify)
add_library(robstride_driver STATIC
    third_party/robstride/src/motor_cfg.cpp
)
target_include_directories(robstride_driver PUBLIC
    ${CMAKE_SOURCE_DIR}/third_party/robstride/include
)
target_compile_features(robstride_driver PUBLIC cxx_std_17)

# Third-party: HiPNUC IMU decoder core + Linux serial layer (vendored verbatim)
add_library(hipnuc STATIC
    third_party/hipnuc/hipnuc/hipnuc_data.c
    third_party/hipnuc/hipnuc/hipnuc_decoder.c
    third_party/hipnuc/hipnuc/hipnuc_nmea.c
    third_party/hipnuc/hipnuc/hipnuc_can.c
    third_party/hipnuc/hipnuc/hipnuc_i2c.c
)
target_include_directories(hipnuc PUBLIC ${CMAKE_SOURCE_DIR}/third_party/hipnuc/hipnuc)
set_target_properties(hipnuc PROPERTIES C_STANDARD 99 C_STANDARD_REQUIRED YES C_EXTENSIONS OFF)

add_library(hipnuc_serial STATIC
    third_party/hipnuc/serial/hipnuc_serial.c
    third_party/hipnuc/serial/hipnuc_serial_io.c
)
target_include_directories(hipnuc_serial PUBLIC ${CMAKE_SOURCE_DIR}/third_party/hipnuc/serial)
target_link_libraries(hipnuc_serial PUBLIC hipnuc)
set_target_properties(hipnuc_serial PROPERTIES C_STANDARD 99 C_STANDARD_REQUIRED YES)

# Third-party: BMS Modbus RTU driver (vendored verbatim, POSIX serial backend)
if(UNIX)
    add_library(battery_bms STATIC
        third_party/battery/src/driver.cpp
        third_party/battery/src/serial_posix.cpp
    )
    target_include_directories(battery_bms PUBLIC ${CMAKE_SOURCE_DIR}/third_party/battery/include)
    target_compile_features(battery_bms PUBLIC cxx_std_17)
endif()

# Third-party: SBUS remote controller driver (codec + Linux 100000 8E2 serial)
add_library(rc_sbus STATIC
    third_party/RC/src/sbus_parser.cpp
)
target_include_directories(rc_sbus PUBLIC
    ${CMAKE_SOURCE_DIR}/third_party/RC/include
)
target_compile_features(rc_sbus PUBLIC cxx_std_17)
if(UNIX)
    target_sources(rc_sbus PRIVATE third_party/RC/src/sbus_serial.cpp)
    target_compile_definitions(rc_sbus PRIVATE _DEFAULT_SOURCE)
endif()

# Optional: ONNX Runtime C++ library for OnnxPolicy
set(ONNXRUNTIME_FOUND FALSE)
if(ENABLE_ONNX_RUNTIME)
    find_path(ONNXRUNTIME_INCLUDE_DIR onnxruntime_cxx_api.h
        HINTS /usr/local/include /usr/include /usr/local/include/onnxruntime/core/session)
    find_library(ONNXRUNTIME_LIB onnxruntime
        HINTS /usr/local/lib /usr/lib /usr/lib/aarch64-linux-gnu)
    if(ONNXRUNTIME_INCLUDE_DIR AND ONNXRUNTIME_LIB)
        set(ONNXRUNTIME_FOUND TRUE)
        message(STATUS "ONNX Runtime found: ${ONNXRUNTIME_LIB}")
    else()
        message(STATUS "ONNX Runtime not found: OnnxPolicy will compile in stub mode")
    endif()
endif()

# Include directories
include_directories(
    ${CMAKE_SOURCE_DIR}/include
    ${CMAKE_CURRENT_BINARY_DIR}  # for generated LCM headers
)

# Core library
set(CORE_SOURCES
    src/core/periodic_task.cpp
    src/core/rt_utils.cpp
    src/core/lowpass_filter.cpp
    src/core/robot_config.cpp
    src/core/robot_model.cpp
    src/core/state.cpp
    src/core/state_machine.cpp
    src/core/passive_state.cpp
    src/core/static_state.cpp
    src/core/gait_state.cpp
    src/core/wheel_drive_state.cpp
)

set(DRIVER_SOURCES
    src/drivers/can_bus.cpp
    src/drivers/joint_motor.cpp
    src/drivers/robstride_motor_adapter.cpp
    src/drivers/power_board.cpp
    src/drivers/imu_driver.cpp
    src/drivers/hipnuc_imu_driver.cpp
    src/drivers/sbus_rc_driver.cpp
)

set(RL_SOURCES
    src/rl/policy_model.cpp
    src/rl/onnx_policy.cpp
)

set(UTIL_SOURCES
    src/utils/logger.cpp
    src/utils/config_parser.cpp
)

add_library(estop_button STATIC
    src/drivers/estop_button.cpp
)
target_link_libraries(estop_button PUBLIC
    Eigen3::Eigen
    PkgConfig::GPIOD
)

add_library(state_light STATIC
    src/drivers/state_light.cpp
)
target_link_libraries(state_light PUBLIC Threads::Threads)

add_library(cerebellum_core STATIC
    ${CORE_SOURCES}
    ${DRIVER_SOURCES}
    ${RL_SOURCES}
    ${UTIL_SOURCES}
)

target_link_libraries(cerebellum_core PUBLIC
    Threads::Threads
    Eigen3::Eigen
    yaml-cpp
    pinocchio::pinocchio
    ${TINYXML2_TARGET}
    cerebellum_lcm
    lcm
    robstride_driver
    hipnuc_serial
    rc_sbus
    estop_button
)
if(ONNXRUNTIME_FOUND)
    target_compile_definitions(cerebellum_core PUBLIC CEREBELLUM_HAS_ONNXRUNTIME)
    target_include_directories(cerebellum_core PUBLIC ${ONNXRUNTIME_INCLUDE_DIR})
    target_link_libraries(cerebellum_core PUBLIC ${ONNXRUNTIME_LIB})
endif()

# Nodes
set(NODES
    power_board_node
    battery_node
    command_node
    sensor_node
    rl_policy_node
    motion_control_node
    motor_driver_node
    safety_monitor_node
    logger_node
)

if(NOT UNIX)
    list(REMOVE_ITEM NODES battery_node)
endif()

foreach(node ${NODES})
    add_executable(${node} src/nodes/${node}.cpp)
    target_link_libraries(${node} PRIVATE cerebellum_core)
endforeach()

add_executable(state_light_node
    src/nodes/state_light_node.cpp
    src/core/robot_config.cpp
)
target_link_libraries(state_light_node PRIVATE
    state_light
    Eigen3::Eigen
    yaml-cpp
    cerebellum_lcm
    lcm
)
list(APPEND NODES state_light_node)

if(UNIX)
    target_link_libraries(battery_node PRIVATE battery_bms)
endif()

# Tests
if(BUILD_TESTS)
    add_executable(test_lcm tests/test_lcm.cpp)
    target_link_libraries(test_lcm PRIVATE cerebellum_core)

    add_executable(test_can tests/test_can.cpp)
    target_link_libraries(test_can PRIVATE cerebellum_core)

    add_executable(test_estop_button tests/test_estop_button.cpp)
    target_link_libraries(test_estop_button PRIVATE estop_button)

    add_executable(test_state_light tests/test_state_light.cpp)
    target_link_libraries(test_state_light PRIVATE state_light)

    add_executable(test_robot_model tests/test_robot_model.cpp)
    target_link_libraries(test_robot_model PRIVATE cerebellum_core)

    add_executable(test_sbus tests/test_sbus.cpp)
    target_link_libraries(test_sbus PRIVATE rc_sbus)

    add_executable(test_sbus_rc tests/test_sbus_rc.cpp)
    target_link_libraries(test_sbus_rc PRIVATE cerebellum_core)

    add_executable(test_safety_and_states tests/test_safety_and_states.cpp)
    target_link_libraries(test_safety_and_states PRIVATE cerebellum_core)
endif()

# Install
install(TARGETS ${NODES}
    RUNTIME DESTINATION bin
)

install(DIRECTORY config scripts
    DESTINATION share/${PROJECT_NAME}
)
