# WUST Nav Sim (`wust_nav_sim`)

基于 **ROS 2 Humble + Ignition Gazebo Fortress (gz-sim 6)** 的 RoboMaster 哨兵机器人独立仿真环境，**零第三方仿真包依赖**——内置底盘驱动、刚体运动学 IMU、弹丸发射等 Gazebo 插件，多赛季赛场模型，高保真 Livox Mid-360 非重复花瓣点云仿真，以及支持小陀螺与缩头变形互锁的模拟下位机 MCU 节点。

## 致谢与参考

本项目在机器人描述、仿真架构与赛场资产上参考并借鉴了以下优秀开源工作，特此致谢：

- **SMBU PolarBear Robotics Team** — [`pb2025_robot_description`](https://github.com/SMBU-PolarBear-Robotics-Team/pb2025_robot_description)（哨兵 URDF/Xacro 与仿真工程参考）
- **SMBU PolarBear Robotics Team** — [`rmu_gazebo_simulator`](https://github.com/SMBU-PolarBear-Robotics-Team/rmu_gazebo_simulator)（核心历史赛场与 Gazebo 仿真基础设施）

## 核心特性与改进

- **模拟下位机 MCU 上下行闭环 (`sim_mcu_node`)**：对齐实车电控通信语义，提供 100 Hz 大 Yaw/云台/底盘状态上行与速度/小陀螺/缩头指令下行；支持抬头态常驻小陀螺 + 大 Yaw 反向稳像巡扫，以及完整的「停车停稳 → 大 Yaw 归零对齐 → 折叠变形 → 锁死过洞 → 展开恢复」五状态互锁机。
- **高保真 Livox Mid-360 3D 仿真 (`sim_livox`)**：弥补传统 Gazebo 单平面/均匀线束扫描与真机差异大的不足，基于 GPU 稠密球面深度图重采样出与真机驱动同构的 **360° × [-7°, +52°] 非重复花瓣点云**（200,000 pts/s @ 10 Hz，含测距/角度噪声与近距盲区），并配套 200 Hz 刚体运动学 IMU（避免直接设速度引起的加速度尖峰导致 LIO 发散）。
- **可变形缩头哨兵模型 (`RM_9.2`)**：导入全新四连杆缩头机器人 URDF/Xacro 定义与关节控制器，用于在仿真中完整复现导航过洞、低矮通行区等场景下的车身变形与状态切换环节。

## 目录结构

```text
wust_nav_sim/
├── build.sh                     # 一键编译脚本（自动隔离 conda 环境）
└── src/
    ├── cs_sim_interfaces/       # 仿真与模拟 MCU 通信消息/服务定义
    └── cs_robot_description/    # 独立仿真包（URDF/Xacro、赛场模型、Gazebo 插件、节点、Launch、RViz）
```

## 环境依赖

- **系统与框架**：Ubuntu 22.04 + ROS 2 Humble + Ignition Gazebo Fortress (`gz-sim 6`)

```bash
sudo apt update
sudo apt install -y \
  ros-humble-ros-gz-sim \
  ros-humble-ros-gz-bridge \
  ros-humble-gz-ros2-control \
  ros-humble-ros2-control \
  ros-humble-ros2-controllers \
  ros-humble-xacro \
  ros-humble-robot-state-publisher \
  ros-humble-rviz2 \
  python3-yaml xterm mesa-utils
```

> `mesa-utils` 提供 `glxinfo`，用于启动时自动探测 OpenGL / NVIDIA 硬件渲染后端。

## 编译

```bash
source /opt/ros/humble/setup.bash
./build.sh
source install/setup.bash
```

## 快速启动

### 1. 一键启动独立仿真

默认加载 **`rmuc_2027_world`** 赛场 + 模拟 MCU 节点 + Mid-360 3D 点云 RViz2：

```bash
source install/setup.bash
ros2 launch cs_robot_description sim.launch.py
```

常用启动参数：

```bash
# 关闭 RViz2 / 无界面纯服务端运行
ros2 launch cs_robot_description sim.launch.py rviz:=false
ros2 launch cs_robot_description sim.launch.py gui:=false rviz:=false

# 切换至 RMUL 2027 场地与对应出生点
ros2 launch cs_robot_description sim.launch.py world:=rmul_2027_world x_pose:=5.2 y_pose:=6.5 z_pose:=0.3

# 临时覆盖底盘小陀螺与大 Yaw 巡扫角速度（默认读取 config/sim_mcu.yaml）
ros2 launch cs_robot_description sim.launch.py chassis_spin_wz:=3.5 big_yaw_patrol_wz:=-0.8

# 关闭模拟 MCU，切回简易关节控制器
ros2 launch cs_robot_description sim.launch.py mcu_sim:=false
```

> **内置赛场地图**（可通过 `world:=<name>` 切换）：`rmuc_2027_world`（默认）、`rmul_2027_world`、`rmul_2027_venue_world`、`rmuc_2025_world`、`rmul_2025_world`、`rmuc_2024_world`、`rmul_2024_world`、`empty_world`。

### 2. 渲染后端与多硬件环境适配（NVIDIA / AMD / Intel / 虚拟机）

本项目默认使用 `render_backend:=auto`：**有 NVIDIA 独显（含双显卡笔记本）时会自动启用 PRIME 独显硬解，没有 NVIDIA 显卡时会自动回退到系统 OpenGL（Intel / AMD 核显或软渲染）直接打开，不会因为缺少 N 卡而报错退出**。也可按需手动指定后端：

| 硬件 / 运行环境 | 推荐启动命令 | 说明 |
| --- | --- | --- |
| **通用默认（NVIDIA / AMD / Intel 均可直接打开）** | `ros2 launch cs_robot_description sim.launch.py` | 等价于 `render_backend:=auto`，优先自动启用 NVIDIA 独显，否则自动回退系统 OpenGL |
| **强制 NVIDIA 独显模式** | `ros2 launch cs_robot_description sim.launch.py render_backend:=nvidia` | 仅当需要确保走 NVIDIA 硬解时使用（若探测失败会直接报错提醒） |
| **原样继承系统环境 / 自定义环境变量** | `ros2 launch cs_robot_description sim.launch.py render_backend:=system` | 跳过 `glxinfo` 探测与环境变量注入，直接沿用当前终端配置 |
| **虚拟机（VMware / VirtualBox）/ WSL2 / 纯 CPU 软渲染** | `LIBGL_ALWAYS_SOFTWARE=1 ros2 launch cs_robot_description sim.launch.py render_backend:=system` | 强制 Mesa 软件渲染；若遇 OGRE2/OpenGL 版本报错可叠加 `MESA_GL_VERSION_OVERRIDE=3.3`（帧率会低于独显，建议配合 `rviz:=false`） |
| **无界面 / 纯服务端仿真** | `ros2 launch cs_robot_description sim.launch.py gui:=false rviz:=false render_backend:=system` | 关闭 Gazebo GUI 与 RViz2 降低开销（注：`gpu_lidar` 仍需可用 EGL/OpenGL 上下文，无显示器环境下可配合 `xvfb-run` 运行） |

### 3. 键盘遥控

另开终端运行（自动弹出独立按键窗口）：

```bash
source install/setup.bash
ros2 launch cs_robot_description teleop.launch.py
```

| 按键 | 功能 |
| --- | --- |
| `w` / `s` / `a` / `d` | 大 Yaw 坐标系下前后左右平移 |
| `q` / `e` | 左右转向 |
| `Space` / `x` | 急停 |
| `f` | 触发「停稳 → 归零 → 缩头」/ 恢复展开 |
| `p` | 发射 17 mm 弹丸 |
| `+` / `-` | 调节线速度 |
| `[` / `]` | 调节角速度 |

## 核心 ROS 2 话题接口

| 方向 | 话题 | 消息类型 | 说明 |
| --- | --- | --- | --- |
| 传感上行 | `/livox/lidar` | `sensor_msgs/msg/PointCloud2` | Mid-360 3D 非重复花瓣点云（10 Hz，frame=`livox_frame`，`SensorDataQoS`） |
| 传感上行 | `/livox/imu` | `sensor_msgs/msg/Imu` | 200 Hz 刚体运动学 IMU（加速度单位 `g`，frame=`imu_frame`） |
| 传感上行 | `/rm92/front_industrial_camera/image` | `sensor_msgs/msg/Image` | 云台前视工业相机（1280×720） |
| 传感上行 | `/rm92/gimbal_imu` | `sensor_msgs/msg/Imu` | 200 Hz 云台姿态 IMU |
| MCU 上行 | `/mcu/big_yaw_state` | `cs_sim_interfaces/msg/McuBigYawState` | 大 Yaw 偏角、世界航向、角速度、缩头状态与 FSM 阶段（100 Hz） |
| MCU 上行 | `/mcu/gimbal_state` | `cs_sim_interfaces/msg/McuGimbalState` | 云台姿态/角速度、大 Yaw 系线速度、底盘实测 `chassis_wz`（100 Hz） |
| MCU 下行 | `/mcu/nav_cmd` | `cs_sim_interfaces/msg/McuNavCmd` | 大 Yaw 系 `(vx, vy, wz)` + 缩头目标 `target_little_yaw_state`（`0` 缩头 / `1` 抬头） |
| MCU 下行 | `/mcu/spin_enable` | `std_msgs/msg/Bool` | 运行时动态开关底盘小陀螺 |

命令行测试一次「停稳 → 归零 → 缩头」与恢复抬头：

```bash
# 触发缩头
ros2 topic pub --once /mcu/nav_cmd cs_sim_interfaces/msg/McuNavCmd "{vx: 0.0, vy: 0.0, wz: 0.0, target_little_yaw_state: 0}"
# 恢复抬头展开
ros2 topic pub --once /mcu/nav_cmd cs_sim_interfaces/msg/McuNavCmd "{vx: 0.0, vy: 0.0, wz: 0.0, target_little_yaw_state: 1}"
```

## 常见问题排查

- **使用 `render_backend:=nvidia` 时报错 `NVIDIA OpenGL 探测失败` / 核显或虚拟机打开黑屏**：
  - 本机是 **NVIDIA 显卡**：确认已安装 `mesa-utils`（`sudo apt install mesa-utils`）、NVIDIA 驱动正常且在图形桌面终端下运行（`echo $DISPLAY` 非空）；
  - 本机是 **Intel / AMD 核显或虚拟机**：使用默认的 `render_backend:=auto` 即可直接打开；若虚拟机 / WSL2 出现黑屏或 OGRE2 报错，请改用 `LIBGL_ALWAYS_SOFTWARE=1 MESA_GL_VERSION_OVERRIDE=3.3 ros2 launch cs_robot_description sim.launch.py render_backend:=system`。
- **同时运行多个仿真导致大 Yaw 乱转 / 时钟跳变**：请先关闭同机正在运行的其他 ROS 2 / Gazebo 仿真实例；若确需并行运行，请指定独立域 ID（例如 `ROS_DOMAIN_ID=42 ros2 launch cs_robot_description sim.launch.py`）。
- **修改 `config/sim_mcu.yaml` 后 `sim_mcu_node` 退出**：ROS 2 对浮点参数做严格类型检查，角速度/增益/阈值类参数（如 `big_yaw_max_speed: 6.0`）必须保留小数点，不能写成整数 `6`。

## License

采用 **BSD-3-Clause** 开源协议（内含基于 **Apache-2.0** 的 `ProjectileShooter` 插件，均保留原版权声明）。

## 维护说明

本仿真包目前处于持续维护与迭代状态，如有任何问题、Bug 或改进建议，欢迎提交 Issue 或 PR 交流指正！