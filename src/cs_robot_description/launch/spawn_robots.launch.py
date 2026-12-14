import getpass
import os
import re
import socket
import subprocess

import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction, SetEnvironmentVariable
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def _build_actions(context):
    pkg_share = get_package_share_directory('cs_robot_description')
    pkg_prefix = os.path.dirname(os.path.dirname(pkg_share))

    sim_config_path = os.path.join(pkg_share, 'config', 'sim.yaml')
    with open(sim_config_path) as f:
        sim_config = yaml.safe_load(f)
    robot = sim_config['robot']

    x_pose = LaunchConfiguration('x_pose').perform(context).strip() or str(robot['x_pose'])
    y_pose = LaunchConfiguration('y_pose').perform(context).strip() or str(robot['y_pose'])
    z_pose = LaunchConfiguration('z_pose').perform(context).strip() or str(robot['z_pose'])
    yaw = LaunchConfiguration('yaw').perform(context).strip() or str(robot['yaw'])

    xacro_path = os.path.join(pkg_share, 'urdf', 'RM_9.2.xacro')

    # 用系统 xacro 命令处理，避免 conda Python 环境下 yaml 模块缺失导致展开失败
    result = subprocess.run(
        ['/opt/ros/humble/bin/xacro', xacro_path],
        capture_output=True, text=True, check=True,
    )
    robot_description = result.stdout

    plugin_paths = [os.path.join(pkg_prefix, 'lib')]
    if os.environ.get('IGN_GAZEBO_SYSTEM_PLUGIN_PATH'):
        plugin_paths.append(os.environ['IGN_GAZEBO_SYSTEM_PLUGIN_PATH'])
    set_plugin_path = SetEnvironmentVariable(
        name='IGN_GAZEBO_SYSTEM_PLUGIN_PATH',
        value=os.pathsep.join(plugin_paths),
    )

    # 隔离 Ignition Transport 分区并绑定本机回环，与 gazebo.launch.py 保持完全一致
    default_partition = re.sub(
        r'[^A-Za-z0-9_-]+', '_', f'wust_nav_sim_{socket.gethostname()}_{getpass.getuser()}'
    )
    ign_partition = (
        LaunchConfiguration('ign_partition').perform(context).strip()
        or os.environ.get('IGN_PARTITION', '').strip()
        or default_partition
    )
    set_ign_partition = SetEnvironmentVariable(
        name='IGN_PARTITION',
        value=ign_partition,
    )
    ign_ip = os.environ.get('IGN_IP', '').strip() or '127.0.0.1'
    set_ign_ip = SetEnvironmentVariable(name='IGN_IP', value=ign_ip)
    set_gz_ip = SetEnvironmentVariable(name='GZ_IP', value=os.environ.get('GZ_IP', '').strip() or ign_ip)

    # robot_state_publisher 运行在根命名空间，直接发布全局 /tf、/tf_static、/robot_description
    robot_state_publisher = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        parameters=[{
            'use_sim_time': True,
            'publish_frequency': 100.0,
            'robot_description': robot_description,
        }],
        output='screen',
    )

    spawn_robot = Node(
        package='ros_gz_sim',
        executable='create',
        arguments=[
            '-world', 'default',
            '-string', robot_description,
            '-name', robot['name'],
            '-x', x_pose,
            '-y', y_pose,
            '-z', z_pose,
            '-Y', yaw,
        ],
        output='screen',
    )

    # 极简直通桥接：控制(/cmd_vel, /fold) + 轮控与关节状态(/wheel_commands, /joint_states) + 隐藏原始传感(/_sim/*)
    sensor_bridge = Node(
        package='ros_gz_bridge',
        executable='parameter_bridge',
        name='sim_bridge',
        arguments=[
            '/cmd_vel@geometry_msgs/msg/Twist]ignition.msgs.Twist',
            '/fold@std_msgs/msg/Bool]ignition.msgs.Boolean',
            '/wheel_commands@sensor_msgs/msg/JointState[ignition.msgs.Model',
            '/joint_states@sensor_msgs/msg/JointState[ignition.msgs.Model',
            '/_sim/lidar/points@sensor_msgs/msg/PointCloud2[ignition.msgs.PointCloudPacked',
            '/_sim/imu_raw@sensor_msgs/msg/Imu[ignition.msgs.IMU',
        ],
        output='screen',
    )

    lidar_cfg = sim_config.get('lidar', {}) or {}
    sim_livox_params = {
        'use_sim_time': True,
        'min_range': float(lidar_cfg.get('min_range', 0.45)),
        'max_range': float(lidar_cfg.get('max_range', 40.0)),
        'self_filter_enabled': bool(lidar_cfg.get('self_filter_enabled', True)),
    }
    for key in ('self_filter_min', 'self_filter_max', 'lidar_in_body_xyz', 'lidar_in_body_rpy'):
        if key in lidar_cfg:
            sim_livox_params[key] = [float(v) for v in lidar_cfg[key]]

    sim_livox = Node(
        package='cs_robot_description',
        executable='sim_livox',
        name='sim_livox',
        parameters=[sim_livox_params],
        output='screen',
    )

    return [
        set_ign_partition,
        set_ign_ip,
        set_gz_ip,
        set_plugin_path,
        robot_state_publisher,
        spawn_robot,
        sensor_bridge,
        sim_livox,
    ]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('x_pose', default_value='', description='覆盖 sim.yaml 出生点 x'),
        DeclareLaunchArgument('y_pose', default_value='', description='覆盖 sim.yaml 出生点 y'),
        DeclareLaunchArgument('z_pose', default_value='', description='覆盖 sim.yaml 出生点 z'),
        DeclareLaunchArgument('yaw', default_value='', description='覆盖 sim.yaml 出生点 yaw'),
        DeclareLaunchArgument(
            'ign_partition', default_value='',
            description='Ignition Transport 分区名（默认 wust_nav_sim，隔离同机其他 Gazebo 实例）',
        ),
        OpaqueFunction(function=_build_actions),
    ])
