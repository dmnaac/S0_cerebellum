# Cerebellum — Quadruped Robot Motion Control

基于 RK3588 + LCM + SocketCAN 的四足机器人小脑运动控制框架，不依赖 ROS。

## 系统架构

详见 `docs/architecture.md`。

## 目录结构

```
.
├── CMakeLists.txt          # CMake 构建脚本
├── README.md               # 本文件
├── config/                 # 机器人、电机、状态机、硬件配置与 URDF 模型
│   └── urdf/               # 单一事实来源 URDF（运动学、动力学、限位、传感器外参）
├── docs/                   # 架构文档
├── include/                # 头文件
├── lcm_types/              # LCM 消息定义
├── scripts/                # 启动与配置脚本
├── src/                    # 源码
│   ├── core/               # 核心工具（周期任务、滤波、配置、状态机、URDF 运动学/动力学模型）
│   ├── drivers/            # CAN、电机、IMU、GPIO 急停与 SPI 状态灯驱动
│   ├── nodes/              # 控制、安全与硬件节点
│   ├── rl/                 # RL 策略模型抽象
│   └── utils/              # 日志与配置解析
├── third_party/            # 外部引入代码（原样保留，不得修改）
│   ├── robstride/          # RobStride RS03 电机驱动（Apache-2.0）
│   ├── hipnuc/             # HiPNUC IMU 解码库 + Linux 串口层（Apache-2.0）
│   ├── battery/            # BMS Modbus RTU 驱动（含规约文档）
│   └── RC/                 # SBUS 遥控器驱动（编解码/流式解析 + Linux 串口层）
└── tests/                  # 测试程序
```

## 依赖

- Ubuntu 22.04 on RK3588（`aarch64`）
- `build-essential`、`cmake` (>= 3.16)、`pkg-config`、`git`、`curl`
- `acl`、`iproute2`、`can-utils`、`gpiod`
- `Eigen3` (>= 3.3，`libeigen3-dev`)
- `yaml-cpp` (`libyaml-cpp-dev`)
- `tinyxml2` (`libtinyxml2-dev`，解析 URDF 扩展 `<rotor>` 标签)
- `libgpiod` 1.x (`libgpiod-dev`，急停 GPIO)
- `LCM`（源码构建，依赖 `libglib2.0-dev`）
- `Pinocchio`（URDF 运动学与动力学；RK3588 `aarch64` 建议纯 C++ 源码构建，依赖 `liburdfdom-dev`、`libboost-*`）
- Linux SocketCAN / `spidev` / POSIX UART / `pthread`（内核/系统自带）
- 可选（后续 RL 推理）：ONNX Runtime (`linux-aarch64`) / RKNN Runtime (`librknnrt`)

### 安装依赖（RK3588 Ubuntu 22.04 `aarch64`）

#### 1. 安装 `apt` 系统与基础库

```bash
sudo apt update
sudo apt install -y \
  build-essential cmake pkg-config git curl \
  acl iproute2 can-utils \
  libeigen3-dev libyaml-cpp-dev libtinyxml2-dev \
  libgpiod-dev gpiod \
  libglib2.0-dev \
  liburdfdom-dev liburdfdom-headers-dev libconsole-bridge-dev \
  libboost-filesystem-dev libboost-serialization-dev libboost-system-dev
```

#### 2. 源码构建安装 LCM

```bash
cd /tmp
git clone --depth 1 https://github.com/lcm-proj/lcm.git
cmake -S lcm -B lcm/build \
  -DCMAKE_BUILD_TYPE=Release \
  -DLCM_ENABLE_PYTHON=OFF \
  -DLCM_ENABLE_JAVA=OFF \
  -DLCM_ENABLE_LUA=OFF \
  -DLCM_ENABLE_GO=OFF \
  -DLCM_ENABLE_TESTS=OFF
cmake --build lcm/build -j$(nproc)
sudo cmake --install lcm/build
sudo ldconfig
```

#### 3. 源码构建安装 Pinocchio（纯 C++，`aarch64`）

> `robotpkg` 官方 apt 二进制主要面向 `x86_64`；RK3588（`aarch64`）上关闭 Python 绑定与碰撞检测即可快速完成纯 C++ 构建。

```bash
cd /tmp
git clone --recursive --depth 1 --branch v3.4.0 https://github.com/stack-of-tasks/pinocchio.git
cmake -S pinocchio -B pinocchio/build \
  -DCMAKE_BUILD_TYPE=Release \
  -DCMAKE_INSTALL_PREFIX=/usr/local \
  -DBUILD_PYTHON_INTERFACE=OFF \
  -DBUILD_WITH_COLLISION_SUPPORT=OFF \
  -DBUILD_WITH_URDF_SUPPORT=ON \
  -DBUILD_TESTING=OFF \
  -DBUILD_BENCHMARK=OFF
cmake --build pinocchio/build -j$(nproc)
sudo cmake --install pinocchio/build
sudo ldconfig
```

#### 4. 可选：RL 推理运行时（实现 `OnnxPolicy` / `RknnPolicy` 时安装）

```bash
# ONNX Runtime (linux-aarch64)
cd /tmp
curl -LO https://github.com/microsoft/onnxruntime/releases/download/v1.19.2/onnxruntime-linux-aarch64-1.19.2.tgz
tar -xzf onnxruntime-linux-aarch64-1.19.2.tgz
sudo cp -r onnxruntime-linux-aarch64-1.19.2/include/* /usr/local/include/
sudo cp -P onnxruntime-linux-aarch64-1.19.2/lib/libonnxruntime.so* /usr/local/lib/
sudo ldconfig

# RKNN NPU Runtime: 从 Rockchip rknn-toolkit2 (rknpu2/runtime/Linux/librknn_api/aarch64/) 安装 librknnrt.so 与头文件
```

## 构建

```bash
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release
cmake --build build -j$(nproc)
```

只构建本次接入的急停、状态灯及其测试：

```bash
cmake --build build --target estop_button test_estop_button state_light_node test_state_light -j$(nproc)
```

## 运行

### 1. 配置 GPIO 与 SPI 访问权限

以下 ACL 命令给当前用户添加急停 GPIO 和状态灯 SPI 的读写权限：

```bash
sudo setfacl -m u:$USER:rw /dev/gpiochip6 /dev/spidev0.0
getfacl /dev/gpiochip6 /dev/spidev0.0
```

### 2. 配置 CAN 接口

```bash
sudo ./scripts/setup_can.sh
```

### 3. 启动所有节点

默认以四足模式（12-DOF）启动；传入 `wheeled` 可切换为轮足模式（16-DOF）：

```bash
./scripts/launch.sh            # 四足（config/robot.yaml + motors.yaml + states.yaml）
./scripts/launch.sh wheeled    # 轮足（config/robot_wheeled.yaml + motors_wheeled.yaml + states_wheeled.yaml）
```

或单独启动：

```bash
./build/power_board_node config/power.yaml
./build/battery_node config/battery.yaml
./build/command_node config/robot.yaml
./build/sensor_node config/robot.yaml
./build/rl_policy_node config/states.yaml config/robot.yaml
./build/motion_control_node config/robot.yaml config/motors.yaml
./build/motor_driver_node config/motors.yaml config/robot.yaml
./build/safety_monitor_node config/robot.yaml
./build/state_light_node config/robot.yaml
./build/logger_node
```

## 测试

```bash
./build/test_lcm
./build/test_robot_model config/robot.yaml config/robot_wheeled.yaml config/states_wheeled.yaml
./build/test_sbus
./build/test_sbus_rc
./build/test_safety_and_states
./build/test_estop_button
./build/test_state_light
./build/test_can can0
```

`test_robot_model` 离线验证 URDF 解析、足端正运动学、有限差分雅可比、质量矩阵正定性（含 `<rotor>` 折算惯量）、重力补偿、限位检查及 1kHz 实时耗时。`test_estop_button` 和 `test_state_light` 验证去抖、灯效状态及 WS2812 编码逻辑，不访问硬件。`test_can can0` 需要已配置的实际 CAN 接口。

状态灯节点可单独做 SPI 运行检查；收到 `SIGTERM` 后会退出并发送全灭帧：

```bash
timeout --preserve-status --signal=SIGTERM 3s ./build/state_light_node config/robot.yaml
```

## 机器人运动学与动力学模型（URDF，支持四足与轮足）

- **形态选择（四足 / 轮足）**：
  - 支持两种指定方式，并自动做一致性校验（配置与 URDF 拓扑冲突时启动即报错）：
    1. **URDF 指定 / 自动识别**：在 `<robot name="..." type="quadruped|wheeled_legged">` 指定形态，或由 `RobotModel` 根据是否存在 `type="continuous"` 轮关节自动识别；
    2. **配置参数指定**：在 `config/robot.yaml`（或 `config/robot_wheeled.yaml`）中设置 `robot_type: auto | quadruped | wheeled_legged`；
  - 预置两套配置与 URDF：
    - 四足（12-DOF）：`config/urdf/quad_cerebellum.urdf` + `config/robot.yaml` + `config/motors.yaml` + `config/states.yaml`；
    - 轮足（16-DOF，12 腿关节 + 4 连续轮关节）：`config/urdf/wheeled_quad_cerebellum.urdf` + `config/robot_wheeled.yaml` + `config/motors_wheeled.yaml` + `config/states_wheeled.yaml`；
- **单一事实来源**：URDF 统一定义机体、连杆运动学与惯量、足端接触坐标系（`*_foot`）、IMU 安装外参（`imu_link`）、轮径（轮子连杆 `<collision><cylinder radius="..."/>` 或 `<wheel radius="..."/>`）、关节物理限位（`<limit>`）、阻尼/摩擦（`<dynamics>`）及自定义 `<rotor>` 转子折算惯量；
- **配置职责拆分**：物理位置/速度/力矩限位仅保存在 URDF 中（已从 `config/motors.yaml` 移除以消除重复）；`config/motors*.yaml` 仅保留 CAN 总线拓扑、电机方向/零偏（`direction`/`zero_offset`）、默认控制模式（`position`/`velocity`/`torque`）与默认 PD 增益；
- **统一封装与可变自由度**：
  - `cerebellum::core::RobotModel`（`include/core/robot_model.hpp`、`src/core/robot_model.cpp`）基于 Pinocchio + `tinyxml2` 实现，原生支持 `revolute`（`nq=1`）和 `continuous` 轮关节（`nq=2, [cos(q), sin(q)]`），轮关节自动跳过位置限位而保留速度/力矩限位；
  - LCM 消息（`joint_state_t`、`motor_cmd_t`、`rl_action_t`、`robot_state_t`）采用可变长数组 `num_joints` 并携带每关节 `control_mode`/`kp`/`kd`/`velocity`/`torque`，同一套编译产物无需重编译即可运行四足与轮足；
- **节点与状态机接入**：
  - `StaticState`：腿部保持位置 PD，轮足模式下轮关节自动切为速度制动（`kp=0, dq=0`）；
  - `WheelDriveState`（`type: wheel_drive`，如 `roll`）：腿部保持姿态，四轮按差速运动学 $\omega_i = (v_x - y_i \dot{\psi}) / r_i$ 速度闭环驱动；
  - `GaitState`：动态适配 $N$ 自由度观测（轮关节角度置零防相位漂移），腿部输出位置偏移、轮部输出目标角速度；
  - `motion_control_node` / `motor_driver_node` / `safety_monitor_node` / `sensor_node` / `rl_policy_node`：全部按 `num_joints` 动态运行，强制执行 URDF 限位与轮关节速度模式语义；
- **上线前必做**：当前两份 URDF 中的几何尺寸、连杆惯量、轮径、`<rotor>` 参数与 `imu_link` 位姿为占位值（标有 `TODO`），在硬件上开启 `enable_gravity_comp: true` 前需替换为实测/CAD 参数。

## 遥控器（SBUS RC）

- `third_party/RC/` 为外部引入的 SBUS 协议解析与 Linux 100000 8E2 串口驱动（**原样保留，不得修改**）；
- `src/drivers/sbus_rc_driver.cpp` 将 `sbus::SerialReceiver` 封装为 `RcDriver` 接口，在 `config/robot.yaml` / `config/robot_wheeled.yaml` 的 `rc:` 段配置串口（默认 `/dev/ttyS3`）、通道映射、死区、一阶滤波、三段模式开关与链路超时（`signal_timeout_ms`，默认 300ms）；
- `command_node` 以 50Hz 读取最新 SBUS 帧并发布 `USER_CMD`；未解锁（`ch_arm` 低位）、收到 SBUS 硬件 `failsafe` 或遥控信号超时均会立即置位 `e_stop = true` 并回退到 `passive`。

## 闭环安全、软起立与 ONNX 推理

- **安全启动与两级保护（`PASSIVE` / `EDAMP` / `ESTOP`）**：
  - 状态机默认从 `passive`（纯阻尼）启动，`motor_driver_node` 启动时不主动使能电机，仅在收到首个有效且无急停的 `MOTOR_CMD` 后使能；
  - `StaticState` 进入时自动锁存当前实测关节角 `initial_position`，采用五次最小加加速度（minimum-jerk）轨迹 + 速度前馈平滑过渡到 `stand`/`crouch`/`lie`，避免上电阶跃跳变；
  - `safety_monitor_node` 启用四元数滚转/俯仰角保护（`max_roll`/`max_pitch`）、URDF 限位检查、RC 急停/失联检查与通信超时检查；
  - `motion_control_node`（50Hz → 1kHz 线性插值 + 可选低通滤波 + 台架力矩上限 `bench_torque_limit`）与 `motor_driver_node`（多路 CAN 总线并行轮询 + `MOTOR_CMD` 看门狗）均订阅 `SAFETY_STATUS`：`e_stop` 立即零力矩并失能电机，`e_damp` / 通信超时进入纯阻尼（`kp=0, kd=damping_kd, dq=0`）可控回落；
  - `rl_policy_node` 收到 `e_stop` 时强制切回 `passive`，确保解除急停后不会直接跳回步态；
- **ONNX 策略后端**：`src/rl/onnx_policy.cpp` 自动探测 ONNX 图输入/输出及 LSTM 隐状态维度，支持单模型（MLP/循环网络）与双阶段 Encoder+Actor 模型，加载时执行零输入自检；在 `config/states*.yaml` 的 `policies:` 段配置模型路径即可启用（未安装 ONNX Runtime 时自动以 stub 模式编译，不影响主工程构建）；
- **实时调度**：`src/core/rt_utils.cpp` 封装 `mlockall`、`SCHED_FIFO`、可选 CPU 绑核（`realtime:` 段）与 Linux `timerfd` 周期定时器，应用于 1kHz 控制、驱动与安全节点。

## 电机驱动说明

- `third_party/robstride/` 为外部引入的 RobStride RS03 电机驱动源码（Apache-2.0），**原样保留，不得修改**；
- `src/drivers/robstride_motor_adapter.cpp` 是适配器，把第三方 `RobStrideMotor` 包装成 `JointMotor` 接口（仅做参数顺序映射与反馈缓存）；
- `motor_driver_node` 只依赖 `JointMotor` 接口与 `createMotor()` 工厂，更换电机品牌时只需新增适配器并在工厂中加一个分支；
- 反馈为请求-应答模式：`setCommand()` 同步返回反馈，`readState()` 读取最近一次反馈。

## IMU

- `third_party/hipnuc/` 为外部引入的 HiPNUC IMU 解码库与 Linux 串口层（Apache-2.0，SPDX 声明随源文件保留），**原样保留，不得修改**；
- `src/drivers/hipnuc_imu_driver.cpp` 是适配器，把 `hipnuc_serial_read()` 包装成 `ImuDriver` 接口（仅做字段映射与有效位转换）；
- `sensor_node` 经 `createImuDriver()` 工厂创建驱动，串口参数（`port`/`baud`）在 `config/robot.yaml` 的 `imu:` 段配置；设备输出 1000Hz，按实际频率发布 `IMU`，`ROBOT_STATE` 聚合为 100Hz；
- `sensor_node` 加载 URDF 后自动应用 `imu_link → trunk` 安装外参变换（默认外参为单位变换，可在 `config/urdf/quad_cerebellum.urdf` 中按实际安装位姿修改；设备 COORD 设置影响四元数语义，上板需确认）。

## 急停按钮

- `safety_monitor_node` 通过 libgpiod 1.x 轮询物理按钮，默认使用 LubanCat 5 V2 的物理 PIN 16 映射：`/dev/gpiochip6`、line 5；实测按钮为低电平有效；
- 默认 20ms 轮询、30ms 去抖，稳定按下后发布 `SAFETY_STATUS`：`e_stop=true`、`estop_pressed=true`，松开后恢复 `estop_pressed=false`；GPIO 读取失败也会触发 E-Stop；
- 在 `config/robot.yaml` 的 `estop:` 段配置 `chip`、`line`、`active_low`、`bias`、`poll_interval_ms` 和 `debounce_ms`。无按钮的开发环境可设 `enabled: false`；
- 按钮线路使用外部电阻时保持 `bias: disable`。运行前需确认引脚电压和 GPIO 映射，运行账户需有对应 GPIO 设备访问权限。

## 状态灯

- `state_light_node` 将原 SPI WS2812 测试代码封装为常驻驱动：`/dev/spidev0.0`、SPI mode 0、2.4MHz，RGB 按 GRB 编码，每颗灯 24bit 扩展为 72bit，帧尾保留 128 字节低电平复位区；
- 默认两组 8 灯同步镜像，共驱动 16 颗灯珠，亮度为 `8/255`。启动或运动状态超时为蓝色慢闪，正常为绿色常亮，状态切换为蓝色常亮，警告为黄色闪烁，急停、严重故障或安全状态超时为红色快闪；
- 节点订阅 `STATE_STATUS` 和 `SAFETY_STATUS`，安全灯效优先于运动灯效。启动、退出及 SPI 错误时发送全灭帧；
- 在 `config/robot.yaml` 的 `state_light:` 段配置 SPI 设备、速率、亮度、刷新周期和消息超时。无状态灯的开发环境可设 `enabled: false`；运行账户需要 SPI 设备读写权限。

## BMS（电池保护板）

- `third_party/battery/` 为外部引入的 BMS Modbus RTU 驱动（原样保留，不得修改），规约文档随附；
- 链路：RK3588 UART(TTL) → TTL 转 485 模块 → BMS，9600 8N1，从机地址 1；
- `battery_node` 1Hz 轮询，发布 `BATTERY_STATUS`（总压/电流/容量/16 串单体电压/双温度/SOC/FET/保护位）；保护位变化时打印日志；每 60s 后台读一次保护参数（仅日志）；
- 串口权限：`sudo usermod -aG dialout $USER`；建议用 udev 规则固定设备名；
- `safety_monitor_node` 订阅 `BATTERY_STATUS`：BMS 保护中 → **E-Stop**；读错误/SOC 低/单体压差大/数据超时 → 警告。

## SBUS 遥控器

- 驱动代码位于 `third_party/RC/`，对应 CMake 静态库目标 `rc_sbus`（链接后包含头文件目录 `third_party/RC/include`）；
- 核心编解码与流式解析：`#include "sbus/sbus_parser.hpp"`（命名空间 `sbus`），提供 25 字节帧 `DecodeFrame` / `EncodeFrame`（16 个 11bit 模拟通道 + CH17/CH18 数字通道 + `frame_lost` / `failsafe` 标志）以及支持噪声过滤、粘包与自动重同步的流式 `sbus::Parser`；
- 真实遥控器接在 **`/dev/ttyS3`**（默认常量 `sbus::kDefaultDevice`，与电池 BMS 占用的 `/dev/ttyS1` 分开）；
- Linux 串口接收：`#include "sbus/sbus_serial.hpp"` 中的 `sbus::SerialReceiver`，打开串口自动配置为 SBUS 标准 **100000 波特率、8E2（偶校验、2 停止位）**，析构/`close()` 时恢复原串口参数；`read(frame, timeout_ms)` 返回 `1`（收到帧）/`0`（超时）/`-1`（串口错误，见 `lastError()`）：

  ```cpp
  sbus::SerialReceiver rc;
  if (rc.open()) {  // 默认打开 /dev/ttyS3，也可显式传入设备路径
      sbus::Frame frame;
      if (rc.read(frame, 100) == 1) { /* 使用 frame.channels / frame.failsafe 等 */ }
  }
  ```

- **硬件接线**：标准 SBUS 为反相电平，接收机信号须经过反相电路后再接入 RK3588 UART RX；仅支持结束字节为 `0x00` 的标准 SBUS 帧；运行账户需有串口访问权限（`dialout` 组）。

## 电源板

- 电源板接入 USB-CAN HUB 第 5 路（`can4`，独占），协议见《电源板使用说明书 V1.5》；
- `power_board_node` 启动时查询版本号并按 `config/power.yaml` 配置开启各电源轨（默认开 12V + VMBUS），随后以 20Hz 轮询电压/电流/温度/故障位，发布 `POWER_STATUS` 与 `POWER_CURRENTS`；
- 其他节点可通过 `POWER_CMD` 控制电源轨开关、重启、清故障；
- `safety_monitor_node` 订阅 `POWER_STATUS`：电源芯片过流/过温、电源板过温（>100°C）触发 E-Stop，其余故障位与电压异常触发警告。

## 后续开发提示

1. 用实测/CAD 参数替换 `config/urdf/quad_cerebellum.urdf` 中标有 `TODO` 的连杆尺寸、惯量、`<rotor>` 参数与 `imu_link` 外参，验证通过后再在 `config/robot.yaml` 开启 `enable_gravity_comp: true`
2. 在 `src/rl/` 中实现 `OnnxPolicy` / `RknnPolicy`
3. 在 `src/nodes/rl_policy_node.cpp` 中加载训练好的策略模型
4. 调整 `config/robot.yaml`、`config/motors.yaml`、`config/states.yaml` 中的机器人参数

## 状态机

`rl_policy_node` 内置状态机，支持以下状态（在 `config/states.yaml` 中配置）：

- 静态姿态：`stand`、`crouch`、`lie`、`lock`
- 动态步态：`crawl`、`walk`、`trot`、`pace`、`bound`、`gallop`

切换方式：`command_node` 发布的 `user_cmd_t.state_name` 指定目标状态，状态机会自动处理平滑过渡。

新增状态只需在 `config/states.yaml` 中添加条目，并实现对应的 `State` 派生类（参考 `StaticState` / `GaitState`）。

## 安全注意

- 初次上电请使用吊挂或支架固定机器人
- 先验证 `safety_monitor_node` 能正确触发 E-Stop
- 低速逐步开放地面行走
