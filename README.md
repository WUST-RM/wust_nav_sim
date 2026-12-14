# WUST Nav Sim (`wust_nav_sim`)

基于 **ROS 2 Humble + Ignition Gazebo Fortress (gz-sim 6)** 的 RoboMaster 哨兵机器人独立纯仿真环境，**零第三方仿真包与 `ros2_control` 依赖**——内置底盘驱动 (`ChassisDrive`)、云台大 Yaw/折叠控制 (`GimbalDrive`) 与刚体运动学 IMU (`KinematicImu`) 三个原生 Gazebo 插件、多赛季赛场模型，以及高保真 Livox Mid-360 非重复花瓣点云仿真 (`sim_livox`)。

## 致谢与参考

本项目在机器人描述、仿真架构与赛场资产上参考并借鉴了以下优秀开源工作，特此致谢：

- **SMBU PolarBear Robotics Team** — [`pb2025_robot_description`](https://github.com/SMBU-PolarBear-Robotics-Team/pb2025_robot_description)（哨兵 URDF/Xacro 与仿真工程参考）
- **SMBU PolarBear Robotics Team** — [`rmu_gazebo_simulator`](https://github.com/SMBU-PolarBear-Robotics-Team/rmu_gazebo_simulator)（核心历史赛场与 Gazebo 仿真基础设施）

## 核心特性

- **Gazebo 驱动 (`ChassisDrive` + `GimbalDrive`)**：彻底移除 `gz_ros2_control` 与模拟下位机冗余节点，控制话题合一为 `/cmd_vel`（`linear.x/y` 沿大 Yaw 平移、`angular.z` 底盘旋转、`angular.y` 大 Yaw 角速度、`angular.x!=0` 最短路径回零）与 `/fold`（云台折叠/展开），`/joint_states` 100 Hz 直驱全局单根 `gimbal_yaw` TF 树。
- **Livox Mid-360 3D 仿真 (`sim_livox`)**：单雷达固定在大 Yaw (`gimbal_yaw -> livox_frame`)，基于 GPU 稠密球面深度图重采样出 **360° × [-7°, +52°] 非重复花瓣点云**（200,000 pts/s @ 10 Hz）并配套 200 Hz 刚体运动学 IMU。
- **可变形缩头哨兵模型 (`RM_9.2`)**：四连杆缩头机构支持仿真中一键折叠/展开变形。

## 目录结构

```text
wust_nav_sim/
├── build.sh                     # 一键编译脚本（自动隔离 conda 环境）
└── src/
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
| `w` / `s` / `a` / `d` | 大 Yaw 坐标系下前后左右平移（`/cmd_vel.linear.x/y`） |
| `q` / `e` | 底盘左右转向（`/cmd_vel.angular.z`） |
| `j` / `l` | 大 Yaw 持续左转 / 右转（`/cmd_vel.angular.y`） |
| `k` | 大 Yaw 停转并走最短路径回零对齐车头（`/cmd_vel.angular.x=1`） |
| `f` | 云台折叠 / 展开（`/fold`） |
| `Space` / `x` | 速度指令清零，底盘制动停车 |
| `+` / `-` | 调节线速度 |
| `[` / `]` | 调节角速度 |

### 4. 观察球轮驱动

每个轮子只有一根电机轴，正反转均由轮速闭环输出力矩。半径 76 mm 的球体承担轮地碰撞，沿轮轴方向低摩擦侧滑，垂直于轮轴的滚动方向提供牵引。轮外侧的黄色短线只用于观察转动，不参与碰撞。

在平地上按 `x` 停车，按 `k` 对齐车头后再测试。按键会保持各自的速度指令，每组之间按 `x` 清零。下表按 L1 左后、L2 左前、L3 右前、L4 右后排列。从各轮外侧看，正转为顺时针。

| 按键 | 运动 | L1 | L2 | L3 | L4 |
| --- | --- | --- | --- | --- | --- |
| `w` | 前进 | − | − | + | + |
| `s` | 后退 | + | + | − | − |
| `a` | 左移 | − | + | + | − |
| `w` 再按 `a` | 左前斜移 | − | 0 | + | 0 |
| `q` | 逆时针自转 | + | + | + | + |

在 `urdf/robot_base.xacro` 调整轮径、摩擦、最大转速和力矩，在 `urdf/gazebo_plugins.xacro` 调整轮速 PID。默认微分增益为零，使用 PI 控制。指令中断 0.5 秒后开始减速，实际停车距离取决于车速和地面附着力。

## 核心 ROS 2 话题接口

| 方向 | 话题 | 消息类型 | 说明 |
| --- | --- | --- | --- |
| 传感上行 | `/livox/lidar` | `sensor_msgs/msg/PointCloud2` | Mid-360 3D 非重复花瓣点云（10 Hz，frame=`livox_frame`，`SensorDataQoS`） |
| 传感上行 | `/livox/imu` | `sensor_msgs/msg/Imu` | 200 Hz 刚体运动学 IMU（加速度单位 `g`，frame=`livox_frame`） |
| 轮控观测 | `/wheel_commands` | `sensor_msgs/msg/JointState` | `velocity` 为目标角速度（rad/s），`effort` 为指令力矩（N·m）。按关节名 L1_JOINT 到 L4_JOINT 与 `/joint_states` 实测角速度对照 |
| 坐标与关节 | `/tf` / `/tf_static` / `/joint_states` | 标准 TF / `JointState` | 根为 `gimbal_yaw`（大 Yaw）的单一完整 TF 树，下挂 `chassis`（及 `L1~L4_Link` 四轮）、`livox_frame` 与折叠连杆 |
| 控制下行 | `/cmd_vel` | `geometry_msgs/msg/Twist` | `linear.x/y` 大 Yaw 朝向平移，`angular.z` 底盘角速度，`angular.y` 大 Yaw 角速度，`angular.x!=0` 触发大 Yaw 最短路径回零 |
| 控制下行 | `/fold` | `std_msgs/msg/Bool` | 云台折叠 (`true`) / 展开 (`false`) |

### TF 树与 RViz2 配置

- **RViz2 配置文件**：`src/cs_robot_description/rviz/sim_lidar.rviz`（`sim.launch.py` 默认加载，已预置 `Fixed Frame: gimbal_yaw`、RobotModel、全部 TF 坐标轴与 `/livox/lidar` 3D 点云；也可单独执行 `rviz2 -d src/cs_robot_description/rviz/sim_lidar.rviz` 打开）。
- **TF 树结构**（唯一根坐标系为大 Yaw `gimbal_yaw`，可通过 `ros2 run rqt_tf_tree rqt_tf_tree` 查看）：

```text
gimbal_yaw  (唯一根坐标系 = 大 Yaw, +X 朝枪口前方)
 ├── livox_frame                        [static]
 ├── 2_Link -> 1_Link -> 3_Link         [dynamic]
 └── chassis                       [dynamic]  (chassis_joint)
      └── L1_Link / L2_Link / L3_Link / L4_Link [static]
```

## 常见问题排查

- **使用 `render_backend:=nvidia` 时报错 `NVIDIA OpenGL 探测失败` / 核显或虚拟机打开黑屏**：
  - 本机是 **NVIDIA 显卡**：确认已安装 `mesa-utils`（`sudo apt install mesa-utils`）、NVIDIA 驱动正常且在图形桌面终端下运行（`echo $DISPLAY` 非空）；
  - 本机是 **Intel / AMD 核显或虚拟机**：使用默认的 `render_backend:=auto` 即可直接打开；若虚拟机 / WSL2 出现黑屏或 OGRE2 报错，请改用 `LIBGL_ALWAYS_SOFTWARE=1 MESA_GL_VERSION_OVERRIDE=3.3 ros2 launch cs_robot_description sim.launch.py render_backend:=system`。
- **同时运行多个仿真导致大 Yaw 乱转 / 时钟跳变**：请先关闭同机正在运行的其他 ROS 2 / Gazebo 仿真实例；若确需并行运行，请指定独立域 ID（例如 `ROS_DOMAIN_ID=42 ros2 launch cs_robot_description sim.launch.py`）。
- **修改 `config/sim_mcu.yaml` 后 `sim_mcu_node` 退出**：ROS 2 对浮点参数做严格类型检查，角速度/增益/阈值类参数（如 `big_yaw_max_speed: 6.0`）必须保留小数点，不能写成整数 `6`。

## License

采用 **BSD-3-Clause** 开源协议。

## 维护说明

本仿真包目前处于持续维护与迭代状态，如有任何问题、Bug 或改进建议，欢迎提交 Issue 或 PR 交流指正！