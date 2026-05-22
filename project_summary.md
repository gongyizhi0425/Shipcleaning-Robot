# ShipCleaner 项目总结

## 1. 项目概述

本项目是一个面向**船舶清洗作业**的自主移动机器人系统，基于 **ROS2 Humble** 构建。项目分为两个核心工作空间：

- **`robot_code/`**：真实机器人的完整软件栈（控制、驱动、感知、导航、应用）
- **`simulation/`**：高保真 Hardware-in-the-Loop (HIL) 仿真环境，使用 **Ignition Gazebo Fortress**

设计核心思想是**让仿真端的话题接口与真实机器人完全一致**，从而使 `robot_code` 中的导航、控制、传感器融合代码可以**零修改**地在仿真中运行。

---

## 2. `robot_code/` — 真实机器人软件栈

### 2.1 目录结构

```
robot_code/
├── src/
│   ├── bringup/              # 系统总入口、rosbag 录制
│   ├── driver/
│   │   ├── controller/       # 运动学模型、里程计、EKF、电机驱动
│   │   ├── keyboard_control/ # 键盘遥控（WASD）
│   │   └── ros_robot_controller/  # 硬件抽象层（串口 ↔ STM32）
│   ├── peripherals/          # 手柄、IMU、激光雷达、深度相机驱动
│   ├── slam/                 # slam_toolbox / RTABMap
│   ├── navigation/           # Nav2 导航栈
│   ├── app/                  # 上层应用（巡线、追踪、手势、AR）
│   ├── example/              # 教学示例（YOLO、颜色识别、自动驾驶）
│   ├── large_models/         # 大模型交互（语音、VLM、Agent）
│   ├── opennav_coverage/     # 全覆盖路径规划（FCPP）
│   ├── yolov5_ros2/          # YOLOv5 目标检测
│   ├── apriltag_ros/         # AprilTag 视觉标签
│   ├── simulations/          # URDF/Xacro 描述（mentorpi_description）
│   └── ... (其他驱动和工具包)
├── rosbags/                  # 预录数据集（八字形、直线、正方形等）
├── RTK/                      # RTK GPS / NAssistant 驱动
└── docker-compose.yml        # Docker 完整环境
```

### 2.2 核心功能模块

| 层级 | 包/模块 | 功能 |
|------|---------|------|
| **应用层** | `app`, `example`, `large_models`, `yolov5_ros2` | 巡线、追踪、手势、YOLO、LLM 导航、颜色识别 |
| **导航层** | `navigation`, `opennav_coverage`, `fields2cover` | Nav2（AMCL + Planner + Controller）、全覆盖路径规划 |
| **状态估计** | `controller` (EKF), `rf2o_laser_odometry` | 双重 EKF（Local + Global）、激光里程计 |
| **控制层** | `controller`, `ros_robot_controller` | 逆运动学、电机驱动、串口通信 |
| **感知层** | `peripherals`, `laser_filters`, `imu_calib` | 激光雷达、IMU、深度相机、UWB |

### 2.3 关键架构：双重 EKF

```
┌─────────────────────────────────────────────────────────────┐
│  LOCAL EKF  (ekf.yaml)  world_frame = odom                  │
│  Inputs: /odom_rough (编码器速度) + /imu (姿态/角速度)       │
│  Output: /odom + TF: odom → base_footprint                  │
└─────────────────────────────────────────────────────────────┘
                              │
                              ▼
┌─────────────────────────────────────────────────────────────┐
│  GLOBAL EKF  (ekf_global.yaml)  world_frame = map           │
│  Inputs: /uwb_pose (绝对位姿) + /initialpose + /odom        │
│  Output: TF: map → odom                                     │
└─────────────────────────────────────────────────────────────┘
```

### 2.4 手柄/遥控控制

- **游戏手柄** (`joystick_control.py`)：通过 PyGame 读取 `/dev/input/js0`，左摇杆 Y→`linear.x`，右摇杆 X→`angular.z`，发布到 `/controller/cmd_vel`
- **键盘控制** (`keyboard_control.py`)：WASD 控制，发布到 `/cmd_vel`

### 2.5 数据收集

- **Rosbag 录制** (`record_rosbag.launch.py`)：自动录制 `/controller/cmd_vel`、`/imu_raw`、`/odom`、`/uwb_pose` 等关键话题
- **预录数据集**：`rosbags/` 包含八字形、阶跃响应、直线、单位正方形等标准测试轨迹

---

## 3. `simulation/` — 高保真仿真环境

### 3.1 目录结构

```
simulation/
├── src/
│   ├── gazebo_launch/        # 仿真启动、桥接、边缘节点
│   │   ├── launch/           # start_gazebo, start_gazebo_hull, record_rosbag
│   │   ├── config/           # bridge.yaml, sim_params.yaml, physical_static.yaml
│   │   ├── worlds/           # plate.world, hull.world (Jinja2 模板)
│   │   └── src/              # 电机桥接、IMU 修正、关节重发布、Pose 滤波、力控制
│   ├── wowbao_description/   # 机器人 SDF/URDF、STL 网格
│   ├── gazebo_map_creator/   # Gazebo 地图生成插件
│   ├── ros_robot_controller_msgs/  # 与 robot_code 共享的消息定义
│   └── sdk/                  # 与 robot_code 共享的 Python SDK
├── map/                      # 2D/3D 地图资产（pgm, pcd, bt, yaml）
├── rosbags/                  # 仿真录制的 bag 数据
├── docs/                     # 架构文档
└── scripts/                  # 分析/优化脚本（IMU 噪声、关节噪声、参数优化）
```

### 3.2 仿真场景

| 场景 | 用途 | 特点 |
|------|------|------|
| **Plate** (`start_gazebo.launch.py`) | 平地算法验证 | 10×10m 平板 + 围墙 |
| **Hull** (`start_gazebo_hull.launch.py`) | 船体/曲面作业验证 | 大型倾斜箱体，模拟船舶表面；机器人倾斜贴合；施加下压力确保接触 |

### 3.3 Jinja2 参数化渲染

SDF 和世界文件通过 YAML 配置动态渲染：
- **`render_sdf.py`**：`physical_static.yaml` + `sim_params.yaml` → `wowbao.sdf` + `plate.world`
- **`render_sdf_hull.py`**：同上 → `wowbao_hull.sdf` + `hull.world`

可调参数包括摩擦系数、接触刚度、执行器阻尼、IMU 噪声、轮距增益等。

---

## 4. ROS2 系统全流程：从手柄到仿真耦合

### 4.1 控制流（Command Flow）

```
[手柄/键盘/Nav2] 
    │
    ├─► /controller/cmd_vel (Twist) ───────────┐
    │                                            │
    ├─► /ros_robot_controller/set_motor          │
    │     (MotorsState: 左右轮 rps)              │
    │                                            │
    ▼                                            │
[robot_code: motor_driver]                       │
    │                                            │
    ├─ 逆运动学 ──► [ros_robot_controller]      │
    │     (串口) ──► STM32 主板 ──► 真实电机     │
    │                                            │
    └─ 或 ───────────────────────────────────────┘
                                                 │
    ═════════════════════════════════════════════╪══════ HIL 边界
                                                 │
    ▼                                            ▼
[simulation: motor_edge_node.py]          [robot_test.py / keyboard]
    │                                            │
    ▼                                            ▼
/cmd_vel_sim (Twist) ──────────────────────► /cmd_vel_sim
    │
    ▼
[Gazebo DiffDrive Plugin]
    │
    ├─► /odom_raw_encoder_clean (轮速里程计)
    ├─► /joint_states_sim (关节状态)
    └─► 物理仿真（轮子转动、车身运动）
```

### 4.2 传感流（Sensing Flow）

```
┌─────────────────────────────────────────────────────────────────────┐
│                         GAZEBO 仿真端                                │
│  ┌─────────────┐  ┌─────────────────┐  ┌───────────────────────┐   │
│  │ IMU Plugin  │  │ JointState      │  │ PosePublisher         │   │
│  │ (100Hz)     │  │ Publisher (50Hz)│  │ (Ground Truth)        │   │
│  └──────┬──────┘  └────────┬────────┘  └───────────┬───────────┘   │
│         │                  │                       │               │
│    /imu_raw_sim_time   /joint_states_sim   /world/default/pose/info │
│         │                  │                       │               │
│  ┌──────▼──────┐  ┌────────▼────────┐  ┌───────────▼───────────┐   │
│  │ imu_correct │  │ joint_state_    │  │ pose_filter.py        │   │
│  │ ed_covariance│  │ republisher.py  │  │ pose_filter_viz.py    │   │
│  └──────┬──────┘  └────────┬────────┘  └───────────┬───────────┘   │
│         │                  │                       │               │
│  /ros_robot_controller    /joint_states        /uwb_pose          │
│  /imu_raw                                            /uwb_pose_viz│
└─────────┬──────────────────┬───────────────────────┬──────────────┘
          │                  │                       │
══════════╪══════════════════╪═══════════════════════╪══════ HIL 边界
          │                  │                       │
┌─────────▼──────────────────▼───────────────────────▼──────────────┐
│                        ROBOT_CODE 端                               │
│  ┌─────────────────────────────────────────────────────────────┐  │
│  │  LOCAL EKF (ekf.yaml)                                       │  │
│  │  Inputs: /odom_rough (编码器速度) + /imu (姿态/角速度)       │  │
│  │  Output: /odom + TF: odom → base_footprint                  │  │
│  └─────────────────────────────────────────────────────────────┘  │
│                              │                                    │
│  ┌─────────────────────────────────────────────────────────────┐  │
│  │  GLOBAL EKF (ekf_global.yaml)                               │  │
│  │  Inputs: /uwb_pose (绝对位姿) + /odom                       │  │
│  │  Output: TF: map → odom                                     │  │
│  └─────────────────────────────────────────────────────────────┘  │
│                              │                                    │
│                    [Nav2 / SLAM / APP 层]                          │
└───────────────────────────────────────────────────────────────────┘
```

### 4.3 数据收集流（Logging Flow）

```
┌─────────────────────────────────────────────────────────────────┐
│  Rosbag 录制（robot_code & simulation 均有）                    │
│  ─────────────────────────────────────────────────────────────  │
│  录制话题：                                                      │
│    • /controller/cmd_vel        (控制指令)                      │
│    • /ros_robot_controller/imu_raw  (原始 IMU)                  │
│    • /imu, /imu_corrected       (滤波后 IMU)                    │
│    • /odom, /odom_rough, /odometry/filtered  (里程计)          │
│    • /uwb_pose, /uwb_pose_viz   (全局定位)                      │
│    • /joint_states              (编码器反馈)                    │
│    • /tf, /tf_static            (坐标变换)                      │
│  输出：sqlite3 格式，自动时间戳命名，支持优雅关闭                │
│  后处理：pos_covariance_plotter.py / ang_covariance_plotter.py  │
└─────────────────────────────────────────────────────────────────┘
```

### 4.4 仿真耦合的核心机制

| 耦合点 | 真实机器人 | 仿真替代 |
|--------|-----------|----------|
| **电机指令** | `/ros_robot_controller/set_motor` → STM32 | `motor_edge_node.py` 订阅并转换为 `/cmd_vel_sim` |
| **IMU 数据** | STM32 发布 `/imu_raw` | `imu_corrected_covariance.py` 修正时间戳 + 协方差 |
| **编码器** | 真实编码器 → `/joint_states` | `joint_state_republisher.py` 反转左轮 + 加噪 |
| **轮速里程计** | 编码器积分 → `/odom_rough` | Gazebo DiffDrive → `/odom_raw_encoder_clean` |
| **全局定位** | UWB 标签 → `/uwb_pose` | `pose_filter.py` 提取 Gazebo Ground Truth |
| **HIL 开关** | `/HIL_uwb_pose` 禁用真实 UWB | `pose_filter.py` 监听并控制是否发布 `/uwb_pose` |

---

## 5. 关键设计亮点

1. **双重 EKF 状态估计**：Local EKF 融合编码器 + IMU，Global EKF 融合 UWB 绝对位姿，实现粗到精的定位。
2. **Jinja2 参数化仿真**：物理参数、执行器参数全部 YAML 化，支持自动优化（差分进化 / 贝叶斯优化）。
3. **双向桥接架构**：`ros_gz_bridge` 负责底层 Gazebo ↔ ROS2 数据交换，自定义 Python 节点负责语义层适配（时间戳修正、噪声注入、方向反转、HIL 开关）。
4. **双场景验证**：`plate` 用于平地算法验证；`hull` 用于倾斜/曲面场景（如船舶清洗），并通过持续力节点模拟吸附效果。
5. **地图自动生成**：内置 `gazebo_map_creator`，可直接从仿真世界导出 Nav2 可用的 2D/3D 地图。
6. **Docker 化部署**：两个工作空间均提供 Docker 环境，确保开发和部署的一致性。

---

## 6. 典型工作流

### 6.1 真实机器人部署

```bash
# 1. 启动完整系统
ros2 launch bringup bringup.launch.py

# 2. 启动导航栈
ros2 launch navigation navigation.launch.py use_teb:=false map:=map

# 3. 手柄/键盘控制
ros2 launch peripherals joystick_control.launch.py
# 或
ros2 run keyboard_control keyboard_control

# 4. 录制数据
ros2 launch bringup record_rosbag.launch.py
```

### 6.2 仿真验证

```bash
# 1. 启动仿真（平地或船体）
ros2 launch gazebo_launch start_gazebo.launch.py
# 或
ros2 launch gazebo_launch start_gazebo_hull.launch.py

# 2. 启动 robot_code（HIL 模式）
ros2 launch bringup bringup.launch.py

# 3. 键盘控制
ros2 run keyboard_control keyboard_control

# 4. 录制仿真数据
ros2 launch gazebo_launch record_rosbag.launch.py

# 5. 参数优化（可选）
python3 scripts/sim_actuator_optimizer.py
python3 scripts/sim_physics_optimizer.py
```

---

*生成时间：2026-05-22*
