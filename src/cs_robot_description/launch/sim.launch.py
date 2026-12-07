"""独立仿真一键启动：Gazebo（默认 rmuc_2027_world）+ 哨兵模型 + sim_mcu_node + sim_livox + 可选 Mid-360 3D RViz2。

全部仿真资产与插件均内置于 cs_robot_description，不依赖任何外部仿真包。

用法：
    ros2 launch cs_robot_description sim.launch.py                     # 默认：Gazebo + 模拟 MCU + RViz2
    ros2 launch cs_robot_description sim.launch.py rviz:=false         # 只开 Gazebo 不开 RViz2
    ros2 launch cs_robot_description sim.launch.py gui:=false rviz:=false  # 无界面纯服务端仿真
    ros2 launch cs_robot_description sim.launch.py chassis_spin_wz:=3.5 big_yaw_patrol_wz:=-0.8
    ros2 launch cs_robot_description sim.launch.py mcu_sim:=false      # 切回简易 controller_joint

键盘遥控（另开终端）：
    ros2 launch cs_robot_description teleop.launch.py
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    GroupAction,
    IncludeLaunchDescription,
    OpaqueFunction,
    TimerAction,
)
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def _build_actions(context):
    pkg_share = get_package_share_directory('cs_robot_description')
    launch_dir = os.path.join(pkg_share, 'launch')

    # 在当前 scoped 上下文仍有效时立即求值，避免 TimerAction 延迟触发时作用域已弹出
    gui = LaunchConfiguration('gui').perform(context)
    world = LaunchConfiguration('world').perform(context)
    rviz = LaunchConfiguration('rviz').perform(context).lower() == 'true'
    rviz_delay = float(LaunchConfiguration('rviz_delay').perform(context))
    rviz_config = LaunchConfiguration('rviz_config').perform(context) or os.path.join(
        pkg_share, 'rviz', 'sim_lidar.rviz'
    )
    render_backend = LaunchConfiguration('render_backend').perform(context)
    ign_partition = LaunchConfiguration('ign_partition').perform(context)
    mcu_sim = LaunchConfiguration('mcu_sim').perform(context)
    spin_enable = LaunchConfiguration('spin_enable').perform(context)
    chassis_spin_wz = LaunchConfiguration('chassis_spin_wz').perform(context)
    big_yaw_patrol_wz = LaunchConfiguration('big_yaw_patrol_wz').perform(context)
    x_pose = LaunchConfiguration('x_pose').perform(context)
    y_pose = LaunchConfiguration('y_pose').perform(context)
    z_pose = LaunchConfiguration('z_pose').perform(context)
    yaw = LaunchConfiguration('yaw').perform(context)

    gazebo = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(launch_dir, 'gazebo.launch.py')),
        launch_arguments={
            'gui': gui,
            'run': 'true',
            'world': world,
            'render_backend': render_backend,
            'ign_partition': ign_partition,
        }.items(),
    )

    # 等 Gazebo 世界加载完再生成机器人
    spawn = TimerAction(
        period=3.0,
        actions=[IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(launch_dir, 'spawn_robots.launch.py')),
            launch_arguments={
                'mcu_sim': mcu_sim,
                'spin_enable': spin_enable,
                'chassis_spin_wz': chassis_spin_wz,
                'big_yaw_patrol_wz': big_yaw_patrol_wz,
                'x_pose': x_pose,
                'y_pose': y_pose,
                'z_pose': z_pose,
                'yaw': yaw,
                'ign_partition': ign_partition,
            }.items(),
        )],
    )

    actions = [gazebo, spawn]

    if rviz:
        actions.append(
            TimerAction(
                period=rviz_delay,
                actions=[
                    GroupAction(
                        scoped=True,
                        actions=[
                            IncludeLaunchDescription(
                                PythonLaunchDescriptionSource(
                                    os.path.join(launch_dir, 'rendering.launch.py')
                                ),
                                launch_arguments={'render_backend': render_backend}.items(),
                            ),
                            Node(
                                package='rviz2',
                                executable='rviz2',
                                name='sim_rviz',
                                output='log',
                                parameters=[{'use_sim_time': True}],
                                arguments=['-d', rviz_config],
                                remappings=[
                                    ('/tf', '/rm92/tf'),
                                    ('/tf_static', '/rm92/tf_static'),
                                ],
                            ),
                        ],
                    )
                ],
            )
        )

    return actions


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument(
            'gui', default_value='true',
            description='是否打开 Gazebo 图形界面',
        ),
        DeclareLaunchArgument(
            'world', default_value='',
            description='覆盖 sim.yaml 的世界名（如 rmuc_2027_world / rmul_2027_world）',
        ),
        DeclareLaunchArgument(
            'rviz', default_value='true',
            description='是否同步启动 Mid-360 3D 点云 RViz2 视图',
        ),
        DeclareLaunchArgument(
            'rviz_delay', default_value='4.0',
            description='等待仿真机器人生成后再启动 RViz2 的延迟（秒）',
        ),
        DeclareLaunchArgument(
            'rviz_config', default_value='',
            description='自定义 RViz 配置文件路径（留空默认使用 cs_robot_description/rviz/sim_lidar.rviz）',
        ),
        DeclareLaunchArgument(
            'mcu_sim', default_value='true',
            description='是否启用模拟下位机节点 sim_mcu_node 替代 controller_joint',
        ),
        DeclareLaunchArgument(
            'spin_enable', default_value='',
            description='覆盖 sim_mcu.yaml 的 spin_enabled（留空读取配置文件）',
        ),
        DeclareLaunchArgument(
            'chassis_spin_wz', default_value='',
            description='覆盖 sim_mcu.yaml 的底盘小陀螺角速度 (rad/s，留空读取配置文件)',
        ),
        DeclareLaunchArgument(
            'big_yaw_patrol_wz', default_value='',
            description='覆盖 sim_mcu.yaml 的大 Yaw 世界系巡扫角速度 (rad/s，留空读取配置文件)',
        ),
        DeclareLaunchArgument('x_pose', default_value='', description='覆盖 sim.yaml 出生点 x'),
        DeclareLaunchArgument('y_pose', default_value='', description='覆盖 sim.yaml 出生点 y'),
        DeclareLaunchArgument('z_pose', default_value='', description='覆盖 sim.yaml 出生点 z'),
        DeclareLaunchArgument('yaw', default_value='', description='覆盖 sim.yaml 出生点 yaw'),
        DeclareLaunchArgument(
            'ign_partition', default_value='',
            description='Ignition Transport 分区名（默认 wust_nav_sim，隔离同机其他 Gazebo 实例）',
        ),
        DeclareLaunchArgument(
            'render_backend', default_value='auto',
            choices=['auto', 'nvidia', 'system'],
            description='渲染后端：auto（默认，优先 NVIDIA 独显，无独显自动回退系统 OpenGL）| nvidia 强制独显 | system 继承环境',
        ),
        OpaqueFunction(function=_build_actions),
    ])
