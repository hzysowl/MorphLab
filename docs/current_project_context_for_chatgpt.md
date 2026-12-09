# MorphFlightLab 当前工程与功能框架说明

> 文档生成时间：2026-11-05  
> 工作区根目录：`/home/whojoyauto`（Windows 下为 `\\wsl.localhost\Ubuntu-ROS\home\whojoyauto`）  
> 主项目：`/home/whojoyauto/MorphFlightLab`  
> 当前分支与提交：`main` / `ada3f95`  
> 文档用途：将该文件作为完整上下文发送给 ChatGPT，用于绘制当前系统流程/架构图，并制定下一步开发路线。本文不依赖本机未发送的源码即可理解主要结构。

---

## 1. 一句话概括

MorphFlightLab 当前是一个面向变形飞行器的早期仿真研究原型。其主链路是：

```text
实验 YAML/控制器
    -> ROS 2 ActuatorCommand
    -> MuJoCo 物理后端
    -> ROS 2 VectorPendulumState
    -> PlotJuggler 可视化 / MCAP 数据记录 / 后续分析
```

目前实际实现的是：

- 纯 C++ 的机器人状态、执行器状态、形态状态和物理后端接口
- 向量推力单摆的 MuJoCo 后端
- 小车倒立摆的 MuJoCo 后端
- 一个二维单输入 LQR 控制器
- 三个 ROS 2 包：消息、桥接节点、实验工具
- 开环阶跃实验 exp001
- MCAP 记录和回放
- WSL ROS 2 到 Windows PlotJuggler 4 的实时可视化链路

PX4、ArduPilot、Betaflight、真实变形机构、NMPC、强化学习和系统辨识尚未接入 MorphFlightLab 主流程。

---

## 2. 当前开发环境

已实际检查的开发环境：

| 项目 | 当前情况 |
|---|---|
| Windows/WSL | WSL2，发行版 `Ubuntu-ROS` |
| Linux | Ubuntu 22.04.5 LTS |
| 内核 | `6.18.54.1-microsoft-standard-WSL2` |
| ROS 2 | Humble |
| C++ | GCC 11.4 |
| CMake | 3.22.1 |
| ROS 使用的主 MuJoCo | 3.12.0，由 `mujoco_vendor` 提供 |
| 系统 Python MuJoCo | 3.13.0 |
| PlotJuggler 桥 | `pj_bridge_ros2` 已构建 |
| 可视化主机 | Windows 侧 PlotJuggler 4，通过 `ws://localhost:9090` 连接 |
| 当前默认 RMW | 脚本中指定 `rmw_cyclonedds_cpp` |

注意：ROS/C++ 后端链接的是 `mujoco_vendor` 的 MuJoCo 3.12.0，而系统 Python 中的 `mujoco` 是 3.13.0。两套环境不能默认视为完全相同。

---

## 3. 顶层工作区组成

```text
/home/whojoyauto/
├── MorphFlightLab/              主开发项目
├── ros2_ws/                     MuJoCo、ros2_control 支撑工作区
├── ws_pj_bridge/                ROS 2 -> WebSocket -> PlotJuggler
├── PX4-Autopilot/               PX4 固件源码，尚未接入
├── px4_ros2_ws/                 PX4 ROS 2 基础示例，尚未接入
├── tools/                       Micro XRCE-DDS、PX4/Gazebo 资源
├── smarttune-cli/               独立飞行日志调参 CLI/MCP 工具
├── cartpole_demo/               独立 Python/MuJoCo 控制原型
└── start_pj_bridge.sh           PlotJuggler 桥启动辅助脚本
```

项目边界：

| 工作区 | 定位 | 是否属于 MorphFlightLab 主链路 |
|---|---|---|
| `MorphFlightLab` | 主项目，定义接口、后端、ROS 节点和实验 | 是 |
| `ros2_ws` | 通用 MuJoCo 和 ros2_control 依赖 | 间接依赖 |
| `ws_pj_bridge` | 实时数据可视化基础设施 | 是，通过 ROS 2 话题连接 |
| `PX4-Autopilot` | 完整 PX4 飞控栈源码 | 否，尚未接入 |
| `px4_ros2_ws` | PX4 基础监视和 Offboard 示例 | 否，尚未接入 |
| `tools` | 底层通信/仿真辅助工具 | 否，当前未参与主流程 |
| `smarttune-cli` | 独立日志分析与调参工具 | 否，当前未与 MCAP 接通 |
| `cartpole_demo` | 独立控制原型 | 否，不在主项目测试中 |

---

## 4. MorphFlightLab 主项目结构

```text
MorphFlightLab/
├── core/
│   ├── include/morphflight/
│   │   ├── types.hpp
│   │   ├── robot_state.hpp
│   │   ├── morphology_state.hpp
│   │   ├── actuator_command.hpp
│   │   ├── actuator_state.hpp
│   │   ├── desired_wrench.hpp
│   │   ├── measured_wrench.hpp
│   │   ├── physics_backend.hpp
│   │   └── controllers/lqr_controller.hpp
│   └── tests/
│
├── backends/mujoco/
│   ├── include/morphflight_mujoco/
│   ├── src/
│   ├── tests/
│   └── CMakeLists.txt
│
├── models/
├── experiments/
│   └── vector_pendulum/exp001.yaml
├── scripts/
│   ├── build_core.sh
│   ├── build_backend_mujoco.sh
│   ├── run_exp001.sh
│   └── record_cartpole.sh
├── docs/
├── logs/
│   ├── exp001/
│   ├── cartpole_exp001/
│   ├── cartpole_exp002/
│   └── cartpole_exp003/
│
└── ros2_ws/src/
    ├── morphflight_msgs/
    ├── morphflight_bridge/
    └── morphflight_experiments/
```

职责分层：

1. `core` 不依赖 ROS 2 和 MuJoCo，是可独立编译的领域层。
2. `backends/mujoco` 实现 `PhysicsBackend`，依赖 `core` 和 MuJoCo。
3. `morphflight_msgs` 定义 ROS 2 消息契约。
4. `morphflight_bridge` 把 MuJoCo 后端封装成 ROS 2 节点。
5. `morphflight_experiments` 负责 launch、参数、MJCF 模型和实验脚本。
6. `pj_bridge` 和 MCAP 属于观测/记录层，不参与物理求解。

---

## 5. Core 领域层

### 5.1 数据类型

`core/include/morphflight/types.hpp` 定义：

- `Scalar = double`
- `TimeStamp = std::int64_t`，单位纳秒
- `Vector3 = std::array<double, 3>`
- `Quaternion = std::array<double, 4>`，顺序为 `(w, x, y, z)`

### 5.2 状态与命令结构

| 类型 | 主要字段 | 当前用途 |
|---|---|---|
| `RobotState` | 位置、姿态四元数、线速度、角速度 | 通用机器人状态；向量摆后端目前主要只填时间戳 |
| `MorphologyState` | `pendulum_angle`、`pendulum_angular_velocity` | 形态/关节状态；当前只覆盖单摆或倒立摆的一个角度 |
| `ActuatorCommand` | `thrust_cmd`、`tilt_cmd` | 推力命令和推力倾角命令 |
| `ActuatorState` | `thrust`、`tilt` | 当前推力及实际舵机倾角 |
| `DesiredWrench` | 三轴力和三轴力矩 | 预留，当前主流程未使用 |
| `MeasuredWrench` | 三轴力和三轴力矩 | 预留，当前主流程未使用 |

### 5.3 物理后端接口

`PhysicsBackend` 是所有物理实现的统一接口：

```cpp
class PhysicsBackend {
public:
    virtual ~PhysicsBackend() = default;
    virtual void reset() = 0;
    virtual void setActuatorCommand(const ActuatorCommand& cmd) = 0;
    virtual void step(Scalar dt) = 0;
    virtual RobotState getRobotState() const = 0;
    virtual ActuatorState getActuatorState() const = 0;
    virtual MorphologyState getMorphologyState() const = 0;
};
```

设计意图：

- 将来可以增加 PX4、ArduPilot、真实硬件或其他仿真后端。
- ROS 2 节点只需要面向 `PhysicsBackend` 接口，而不是直接依赖某一套仿真 API。

### 5.4 LQR 控制器

`LqrController` 是单个二维状态、单输入的连续时间 LQR：

- 系统形式：`x_dot = A x + B u`
- 控制律：`u = -K x`
- 使用 Kleinman 迭代和 2x2 Lyapunov 方程求解
- ROS 侧已经存在对应的 `lqr_node`
- 但 exp001 默认不启动 LQR

---

## 6. MuJoCo 后端

### 6.1 向量推力单摆

类：`VectorPendulumMujocoBackend`

物理模型：

- 刚性杆在原点铰接
- 铰链轴为 Y 轴
- 单摆只在世界坐标 XZ 平面运动
- `theta = 0` 表示自然下垂
- 关节范围约为 `[-pi/2, pi/2]`
- 杆长 `0.5 m`
- 杆质量 `1.0 kg`
- MuJoCo timestep `0.001 s`
- 关节阻尼 `0.05`

执行器模型：

- `thrust_cmd = T`
- `tilt_cmd = alpha_cmd`
- 实际倾角 `alpha_actual` 通过一阶舵机模型跟踪命令：

```text
d(alpha_actual)/dt = (alpha_cmd - alpha_actual) / servo_tau
```

- 力分解：

```text
Fx = T * sin(alpha_actual)
Fz = T * cos(alpha_actual)
```

每个物理步的执行顺序：

1. 更新一阶舵机实际倾角。
2. 计算 Fx/Fz。
3. 将外力写入 MuJoCo 的 `xfrc_applied`。
4. 调用 `mj_step()` 推进物理状态。

### 6.2 小车倒立摆

类：`CartPoleMujocoBackend`

状态：

```text
[cart_position, cart_velocity, pole_angle, pole_angular_velocity]
```

映射：

- `RobotState.position[0]` <- 小车位置
- `RobotState.linear_velocity[0]` <- 小车速度
- `MorphologyState.pendulum_angle` <- 杆角度
- `MorphologyState.pendulum_angular_velocity` <- 杆角速度
- `ActuatorCommand.thrust_cmd` -> 小车水平力

注意：

- 向量摆的 `theta = 0` 是自然下垂。
- 小车倒立摆的 `theta = 0` 是竖直向上。
- 两者复用了相同状态结构，但物理语义不同。

---

## 7. ROS 2 消息、话题和节点

### 7.1 `morphflight_msgs`

包含 4 个消息：

```text
ActuatorCommand.msg
ActuatorState.msg
MorphologyState.msg
VectorPendulumState.msg
```

`ActuatorCommand`：

```text
std_msgs/Header header
float64 thrust_cmd
float64 tilt_cmd
```

`VectorPendulumState`：

```text
std_msgs/Header header
float64 theta
float64 theta_dot
float64 alpha_cmd
float64 alpha_actual
float64 thrust_cmd
float64 fx
float64 fz
```

### 7.2 `morphflight_bridge`

包含 3 个可执行节点：

| 节点 | 功能 | 输入 | 输出 |
|---|---|---|---|
| `vector_pendulum_node` | 运行向量推力单摆仿真 | `/morphflight/vector_pendulum/command` | `/morphflight/vector_pendulum/state` |
| `lqr_node` | 订阅状态，输出闭环推力倾角命令 | `/morphflight/vector_pendulum/state` | `/morphflight/vector_pendulum/command` |
| `cartpole_node` | 运行倒立摆仿真及内置 PD 级联控制 | 无外部控制输入 | `/cartpole/state` |

`vector_pendulum_node` 关键行为：

- 根据墙钟时间差追赶物理步数。
- 每步调用 `setActuatorCommand()` 和 `backend_->step(physics_dt)`。
- 单次时间差超过 50 ms 时截断，避免停顿后突然补算过多。
- 状态发布定时器为 20 ms，因此实际约 50 Hz。

`lqr_node` 关键行为：

- 默认 `theta_ref = 0.3 rad`
- 默认 `thrust_cmd = 20 N`
- 对小角度误差做限幅
- 对输出倾角做约 `+/-1.2 rad` 的限幅
- 输出 `ActuatorCommand`

`cartpole_node` 当前行为：

- 使用手工 PD 级联控制，而不是类中保留的四状态 LQR 增益。
- 可叠加传感器噪声。
- 复用 `VectorPendulumState` 作为消息类型。
- 在该消息中：
  - `fx` 被当作小车位置
  - `fz` 被当作小车速度
  - `alpha_cmd` 和 `alpha_actual` 固定为 0

### 7.3 `morphflight_experiments`

包含：

- `launch/vector_pendulum.launch.py`
- `launch/exp001.launch.py`
- `launch/cartpole.launch.py`
- `config/vector_pendulum.yaml`
- `config/cartpole.yaml`
- `models/vector_pendulum.xml`
- `models/cartpole.xml`
- `scripts/run_experiment.py`

向量摆运行参数：

```yaml
vector_pendulum_node:
  ros__parameters:
    servo_tau: 0.05
    physics_dt: 0.001
    initial_theta: 0.3
```

小车倒立摆运行参数：

```yaml
cartpole_node:
  ros__parameters:
    physics_dt: 0.005
    initial_theta: 0.2
    noise_std_theta: 0.05
    noise_std_theta_dot: 0.20
```

---

## 8. 当前运行流程

### 8.1 exp001 开环阶跃实验

启动入口：

```bash
~/MorphFlightLab/scripts/run_exp001.sh run
```

实际流程：

1. `run_exp001.sh` source ROS Humble、主 MuJoCo 工作区、MorphFlightLab 工作区和 `pj_bridge`。
2. 设置 `RMW_IMPLEMENTATION=rmw_cyclonedds_cpp`。
3. 启动 `exp001.launch.py`。
4. launch 先启动 `vector_pendulum_node`。
5. 等待 2 秒后启动 `run_experiment.py`。
6. 实验脚本读取 `exp001.yaml`。
7. 实验脚本按时间顺序执行 `ros2 topic pub --once`，每次发布一条 `ActuatorCommand`。
8. `vector_pendulum_node` 接收最新命令。
9. ROS 定时器驱动 MuJoCo 物理步进。
10. 节点以约 50 Hz 发布 `VectorPendulumState`。
11. 实验脚本启动 `ros2 bag record -s mcap --all`。
12. 到达 `duration_s` 后停止记录，输出 MCAP。

exp001 的命令序列：

| 时间 [s] | 推力 [N] | 倾角命令 [rad] |
|---:|---:|---:|
| 0.0 | 20.0 | 0.0 |
| 1.0 | 20.0 | 0.2 |
| 2.0 | 20.0 | -0.2 |
| 3.0 | 20.0 | 0.0 |
| 4.0 | 10.0 | 0.1 |
| 5.0 | 0.0 | 0.0 |

实验持续时间：6.0 s。

### 8.2 闭环 LQR 流程

当前没有统一的闭环实验 launch。需要手动启动：

```bash
# 终端 1
ros2 launch morphflight_experiments vector_pendulum.launch.py

# 终端 2
ros2 run morphflight_bridge lqr_node
```

数据流：

```text
vector_pendulum_node
    -> VectorPendulumState
    -> lqr_node
    -> ActuatorCommand
    -> vector_pendulum_node
```

### 8.3 小车倒立摆流程

```bash
ros2 launch morphflight_experiments cartpole.launch.py
```

记录：

```bash
~/MorphFlightLab/scripts/record_cartpole.sh 15 cartpole_run
```

### 8.4 PlotJuggler 实时观察

终端 A：

```bash
~/MorphFlightLab/scripts/run_exp001.sh bridge
```

Windows PlotJuggler：

1. 连接 `ws://localhost:9090`。
2. 选择 `/morphflight/vector_pendulum/state`。
3. 观察 `theta`、`alpha_cmd`、`alpha_actual`、`thrust_cmd`、`fx`、`fz`。

终端 B：

```bash
~/MorphFlightLab/scripts/run_exp001.sh run
```

终端 C 回放：

```bash
~/MorphFlightLab/scripts/run_exp001.sh replay
```

---

## 9. 构建、测试和当前验证结果

### 9.1 独立构建

```bash
cd ~/MorphFlightLab
bash scripts/build_core.sh
bash scripts/build_backend_mujoco.sh
```

### 9.2 ROS 2 构建

```bash
cd ~/MorphFlightLab/ros2_ws
source /opt/ros/humble/setup.bash
source ~/ros2_ws/install/setup.bash
colcon build --symlink-install
source install/setup.bash
```

### 9.3 测试

```bash
ctest --test-dir ~/MorphFlightLab/core/build --output-on-failure
ctest --test-dir ~/MorphFlightLab/backends/mujoco/build --output-on-failure
```

当前实际验证结果：

- Core：15/15 测试通过
- MuJoCo backend：34/34 测试通过
- 向量推力摆节点可无头启动
- ROS 节点成功链接 `libmujoco.so.3.12.0`
- `morphflight_bridge` 的 3 个节点已安装
- `run_experiment.py` 已安装
- 已有 exp001 MCAP：约 6.84 秒、733 条状态、6 条命令

已有 MCAP：

```text
logs/exp001/exp001_step_response_bag/
logs/cartpole_exp001/run/
logs/cartpole_exp002/run/
logs/cartpole_exp003/run/
```

---

## 10. 支撑工程说明

### 10.1 `ros2_ws`

包含以下 ROS 2 包：

| 包 | 作用 |
|---|---|
| `mujoco_vendor` | 下载并封装 MuJoCo 3.12.0 |
| `mujoco_ros2_control` | 把 MuJoCo 包装为 ros2_control SystemInterface |
| `mujoco_ros2_control_msgs` | ros2_control 相关消息和服务 |
| `mujoco_ros2_control_plugins` | MuJoCo 扩展插件 |
| `mujoco_ros2_control_demos` | MuJoCo/ros2_control 示例 |
| `mujoco_ros2_control_tests` | 集成和 launch 测试 |
| `mujoco_3d_lidar` | MuJoCo 3D 雷达扩展 |
| `mujoco_sine_demo` | 最小 Python ROS 2 示例 |

当前 MorphFlightLab 只直接使用 `mujoco_vendor` 提供的头文件和动态库，没有使用 `mujoco_ros2_control` 的控制器框架。

### 10.2 `ws_pj_bridge`

包名：`pj_bridge`，版本 0.10.0。

功能：

- 发现 ROS 2 话题。
- 解析 ROS 2 消息 schema。
- 建立通用 ROS 2 订阅。
- 通过单个 WebSocket 端口向 PlotJuggler 推送数据。
- 默认端口 9090。
- 默认聚合发布频率 50 Hz。
- 文本帧承载 JSON 请求，二进制帧承载 ZSTD 压缩的消息流。

当前只使用 ROS 2 后端 `pj_bridge_ros2`。项目还保留 RTI 和 FastDDS 后端代码，但不属于当前 MorphFlightLab 流程。

### 10.3 `PX4-Autopilot`

工作区中存在完整 PX4-Autopilot 源码，但当前 MorphFlightLab：

- 不链接 PX4 库。
- 不订阅 `/fmu/out/*`。
- 不发布 `/fmu/in/*`。
- 不通过 MAVLink 或 uXRCE-DDS 与 PX4 通信。

因此 PX4 源码存在不等于已经完成飞行栈集成。

### 10.4 `px4_ros2_ws`

包含：

| 包/节点 | 作用 |
|---|---|
| `px4_msgs` | PX4 uORB 消息对应的 ROS 2 类型 |
| `vehicle_monitor` | 监视 PX4 姿态、位置和状态 |
| `vehicle_offboard` | 基础 Offboard 控制示例 |
| `tracking_monitor` | 跟踪监视示例 |

这些是可复用的接入基础，但没有接入 MorphFlightLab 的 `RobotState`、`ActuatorCommand` 或 `PhysicsBackend`。

### 10.5 `tools`

主要包括：

- `Micro-XRCE-DDS-Agent`
- `Micro-XRCE-DDS-Client`
- PX4 Gazebo 模型资源

用途是为将来的 PX4/Pixhawk uXRCE-DDS ROS 2 通信和 Gazebo 模型实验提供基础。当前不在 MorphFlightLab 主流程中。

### 10.6 `smarttune-cli`

独立 Python 工程，版本 3.5.0。

支持：

- ArduPilot、Betaflight、PX4 飞行日志分析
- PID 阶跃响应分析
- FFT 振动分析
- 滤波器分析
- MagFit
- ARX 系统辨识
- 硬件配置报告
- CLI JSON/Markdown/HTML 输出
- 只读 MCP 工具，供 LLM agent 调用

当前状态：

- 作为 Python 模块可以导入。
- 当前非交互 PATH 中没有找到 `stune` 命令。
- 尚未接入 MorphFlightLab 的 MCAP 数据。
- 尚未把仿真结果转换为 SmartTune 能接受的 PX4 ULog、ArduPilot 或 Betaflight 日志。

### 10.7 `cartpole_demo`

包含独立 Python + MuJoCo + SciPy 控制原型：

- `cartpole_lqr.py`
- `cartpole_lqr_experiment.py`
- `cartpole_loop.py`

主要用途是快速验证倒立摆建模、LQR、周期扰动和可视窗口。它不属于 MorphFlightLab 的 CMake/colcon 构建和测试体系。

---

## 11. 当前系统关系图输入

如果让 ChatGPT 画图，可以把它视为以下节点和边。

### 11.1 运行态节点

| 节点 | 职责 |
|---|---|
| `Experiment YAML` | 定义实验名称、时长、命令序列和记录配置 |
| `run_experiment.py` | 读取 YAML，按时间发布命令，启动记录器 |
| `vector_pendulum_node` | ROS 2 仿真适配节点 |
| `VectorPendulumMujocoBackend` | 舵机模型、推力变换和 MuJoCo 步进 |
| `MuJoCo` | 刚体物理求解 |
| `lqr_node` | 可选的闭环控制器 |
| `pj_bridge_ros2` | ROS 2 到 WebSocket 的转发 |
| `PlotJuggler 4` | Windows 侧曲线观察 |
| `ros2 bag/MCAP` | 实时记录与回放 |
| `cartpole_node` | 独立倒立摆仿真和 PD 控制 |
| `smarttune-cli` | 当前未接入的离线日志分析候选模块 |

### 11.2 主要数据边

```text
Experiment YAML
    -> run_experiment.py
    -> /morphflight/vector_pendulum/command
    -> vector_pendulum_node
    -> VectorPendulumMujocoBackend
    -> MuJoCo
    -> /morphflight/vector_pendulum/state
    -> {PlotJuggler, MCAP, lqr_node}

lqr_node
    -> /morphflight/vector_pendulum/command

cartpole_node
    -> /cartpole/state
    -> {PlotJuggler, MCAP}
```

### 11.3 建议 ChatGPT 画出的两张图

1. **当前运行态数据流图**
   - 区分开环 exp001、闭环 LQR、可视化、记录四个方向。
   - 标出 ROS 话题名称。
   - 标出 WSL/ROS 与 Windows/PlotJuggler 的边界。
   - 标出 PX4 和 SmartTune 当前是“未接入候选模块”。

2. **目标架构图**
   - Core 领域层。
   - Backend/Simulation 层。
   - ROS 2 bridge 层。
   - Controller/Experiment 层。
   - PX4/真实飞控 Adapter 层。
   - Visualization 与 Data/Analysis 层。

---

## 12. 当前能力和明确边界

### 已具备

- 独立 C++ Core 和测试
- 统一物理后端接口
- MuJoCo 向量推力单摆
- MuJoCo 小车倒立摆
- ROS 2 消息定义
- ROS 2 仿真节点
- 开环阶跃实验
- 二维单输入 LQR
- 小车 PD 控制原型
- MCAP 记录和回放
- PlotJuggler 实时可视化
- 构建脚本和一键 exp001 辅助流程

### 尚未具备

- 真正的多旋翼/变形飞行器动力学
- 多关节形态状态
- 推力分配与多执行器管理
- 完整的 `RobotState` ROS 消息
- 力/力矩闭环的 ROS 数据链路
- 统一控制器接口
- 闭环实验 launch
- PX4 状态/命令适配器
- MAVLink/uXRCE-DDS 接入
- 真实硬件接口
- 自动参数辨识
- NMPC、RL、轨迹规划
- DRAGON、LEGION 等复杂模型
- MCAP 到 SmartTune 的转换工具
- 统一的前端/实验管理界面

---

## 13. 已知不一致和技术债

这些问题会影响下一步规划，应明确告诉 ChatGPT。

1. **实验 YAML 与 ROS 参数不是单一来源。**
   - `exp001.yaml` 中虽然写了 `servo_tau`、`physics_dt`、`publish_rate_hz`，但节点实际从 `config/vector_pendulum.yaml` 读取参数。
   - 实验脚本主要只读取命令序列、持续时间和记录路径。

2. **`publish_rate_hz: 100` 实际没有生效。**
   - 状态发布定时器固定为 20 ms，实际约 50 Hz。

3. **`record.topics` 没有生效。**
   - 运行器实际使用 `ros2 bag record --all`，会记录 `/rosout`、`/parameter_events` 等额外话题。

4. **重复运行 exp001 可能发生输出目录冲突。**
   - MCAP 输出路径固定为 `logs/exp001/exp001_step_response_bag`。
   - 脚本没有自动归档或覆盖策略。

5. **坐标约定文档为空。**
   - `docs/coordinate_system.md` 当前是 0 字节。
   - 世界坐标、机体系、角度正方向、控制力符号还没有正式文档化。

6. **README 测试数量过时。**
   - README 写 Core 9 项、MuJoCo 8 项。
   - 实际为 Core 15 项、MuJoCo 34 项。

7. **消息类型语义复用过度。**
   - 小车倒立摆复用 `VectorPendulumState`，并把 `fx/fz` 当位置/速度使用。
   - 这不是长期的领域模型设计。

8. **时间系统不完全统一。**
   - MuJoCo 内部使用仿真时间。
   - ROS 状态头使用 `now()` 墙钟时间。
   - 实验序列使用 Python `time.time()`。
   - 回放、实时同步和后续辨识时会带来语义差异。

9. **物理步进存在潜在的分数步累积问题。**
   - 当前用 `int(elapsed / physics_dt)` 计算步数。
   - 小于一个 `physics_dt` 的余量没有显式累积。

10. **Cart-Pole 代码处于原型状态。**
    - 保留 LQR 增益但实际上使用手工 PD 级联控制。
    - 独立 Python 原型与 ROS 节点也不是同一套控制代码。

11. **MuJoCo 版本存在双轨。**
    - ROS/C++：3.12.0。
    - 系统 Python：3.13.0。
    - 模型/API行为不能默认完全一致。

---

## 14. 建议的下一步方向

以下不是已经确定的决策，而是供 ChatGPT 做路线分析时的候选方向。

### 方向 A：先完成“可靠的单摆闭环实验平台”

目标：

```text
统一配置 -> 明确时间基准 -> 统一话题和记录 -> LQR 闭环 launch -> 可重复实验
```

适合优先做的工作：

- 建立单一实验配置来源。
- 明确仿真时间、墙钟时间和消息时间戳。
- 修复发布频率和分数步累积。
- 记录 YAML 指定的部分话题。
- 解决重复实验输出冲突。
- 增加闭环实验 launch 和自动验收测试。

这是风险最低、最符合当前代码成熟度的一步。

### 方向 B：建立正式的领域模型和控制器接口

目标：

- 增加 `RobotState` ROS 消息或通用状态消息。
- 增加 `DesiredWrench` / `MeasuredWrench` ROS 消息。
- 定义 `Controller` 抽象接口。
- 支持开环、LQR、PD 和其他控制器共存。
- 区分不同模型的坐标、角度和执行器语义。

### 方向 C：接入 PX4 Adapter

目标：

```text
PX4 uORB
    -> px4_msgs / uXRCE-DDS
    -> PX4 Adapter
    -> morphflight::RobotState
    -> Controller
    -> morphflight::ActuatorCommand / DesiredWrench
    -> PX4 Adapter
    -> /fmu/in/*
```

需要先明确：

- PX4 提供哪些状态。
- MorphFlightLab 控制器输出是姿态、推力、机体角速度还是力矩。
- 变形状态如何映射到 PX4 的控制分配。
- SITL 和真实硬件的安全边界。

### 方向 D：建立真正的变形飞行器模型

候选能力：

- 多关节串联/并联变形结构。
- 多推力器矢量分配。
- 质心、惯量随形态变化。
- 气动力和接触力。
- 关节限位、速度和执行器延迟。
- 形态状态到控制分配的映射。

### 方向 E：建立数据分析和调参闭环

目标：

```text
MCAP
    -> 数据提取/格式转换
    -> SmartTune 或自研分析器
    -> PID/FFT/系统辨识
    -> 参数建议
    -> 新实验
```

SmartTune 当前支持 ArduPilot、Betaflight、PX4 日志，但不直接读取 MorphFlightLab MCAP，因此需要适配层。

---

## 15. 建议的阶段路线

可以考虑按以下顺序推进：

### 阶段 1：稳定当前仿真实验基础

- 统一实验参数来源。
- 统一时间和坐标系。
- 修复发布频率、话题记录和输出目录。
- 完成开环/闭环实验的可重复性。
- 补齐坐标约定文档。
- 增加端到端 launch 测试。

验收标准：

- 同一条命令生成位置明确、内容可检查的实验记录。
- 开环和闭环均可一键启动。
- 50/100 Hz 发布频率由配置真实控制。
- 记录话题与 YAML 一致。

### 阶段 2：完善控制器与领域模型

- 定义通用控制器接口。
- 区分摆、小车、飞行器的状态语义。
- 增加 Wrench 数据链路。
- 将 LQR、PD 和开环统一到实验框架。

验收标准：

- 更换控制器不需要改物理后端。
- 更换物理后端不需要改 ROS 控制节点。

### 阶段 3：接入 PX4 SITL

- 增加 PX4 adapter。
- 完成 `/fmu/out/*` 到内部状态的映射。
- 完成内部命令到 `/fmu/in/*` 的映射。
- 用固定实验对比 MuJoCo 内部后端和 PX4 SITL。

验收标准：

- 同一实验可在内部物理后端与 PX4 SITL 上重复执行。
- 记录中使用统一时间基准和统一话题。

### 阶段 4：复杂变形模型和数据分析

- 建立多执行器、多关节模型。
- 加入气动和变形动力学。
- 接入 MCAP 分析。
- 做参数辨识和控制优化。

---

## 16. 可直接发送给 ChatGPT 的提问模板

下面这段可以和本文一起发送：

```text
下面是一份 MorphFlightLab 当前工程与功能框架说明。请你：

1. 根据“运行态节点”和“主要数据边”绘制一张 Mermaid 当前系统数据流图，
   要区分以下四条路径：
   - exp001 开环实验
   - LQR 闭环控制
   - PlotJuggler 实时可视化
   - MCAP 记录与回放

2. 再绘制一张目标架构图，分为：
   - Core 领域层
   - Physics Backend/Simulation 层
   - ROS 2 Adapter/Bridge 层
   - Controller/Experiment 层
   - PX4/硬件 Adapter 层
   - Visualization/Analysis 层

3. 在两张图之间做 gap analysis，明确：
   - 哪些模块已经有代码
   - 哪些模块只有依赖或源码
   - 哪些模块完全没有
   - 哪些已知问题会阻塞下一步

4. 给出一个按优先级排序的下一阶段开发路线，要求：
   - 先稳定当前单摆闭环仿真
   - 再抽象通用控制器和数据契约
   - 之后接入 PX4 SITL
   - 最后扩展复杂变形模型
   对每个阶段列出目标、改动模块、验收测试和主要风险。

5. 特别说明：
   - PX4 当前的源码存在不等于已经集成
   - 不要把 SmartTune 描述成已经接入 MCAP
   - 不要把小车倒立摆的 theta=0（向上）与向量摆的 theta=0
     （自然下垂）混为一谈
   - 不要把预留的 Wrench 类型描述成已在线运行
```

---

## 17. 结论

当前 MorphFlightLab 已经形成清晰的最小分层：

```text
领域接口 Core
    -> MuJoCo 物理实现 Backend
    -> ROS 2 消息与桥接 Bridge
    -> 实验、控制、记录和可视化 Experiment/Tooling
```

最现实的下一步不是立即扩展复杂变形飞行器，而是先把当前向量推力单摆的**配置、时间、坐标、控制器、记录和闭环实验**整理成稳定、可重复、可测试的基线。在这个基线之上，再通过 Adapter 层接入 PX4 SITL，最后进入复杂变形结构和数据驱动分析。
