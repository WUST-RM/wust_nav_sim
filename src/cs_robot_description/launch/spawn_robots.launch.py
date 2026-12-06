import os
import subprocess

import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction, SetEnvironmentVariable, TimerAction
from launch.conditions import IfCondition, UnlessCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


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

    # 确保内置插件（<pkg_prefix>/lib）与 gz_ros2_control（/opt/ros/humble/lib）均在搜索路径内
    plugin_paths = [os.path.join(pkg_prefix, 'lib'), '/opt/ros/humble/lib']
    if os.environ.get('IGN_GAZEBO_SYSTEM_PLUGIN_PATH'):
        plugin_paths.append(os.environ['IGN_GAZEBO_SYSTEM_PLUGIN_PATH'])
    set_plugin_path = SetEnvironmentVariable(
        name='IGN_GAZEBO_SYSTEM_PLUGIN_PATH',
        value=os.pathsep.join(plugin_paths),
    )

    # 隔离 Ignition Transport 分区，避免与同机其他 Gazebo 仿真实例串场
    ign_partition = (
        LaunchConfiguration('ign_partition').perform(context).strip()
        or os.environ.get('IGN_PARTITION', '').strip()
        or 'wust_nav_sim'
    )
    set_ign_partition = SetEnvironmentVariable(
        name='IGN_PARTITION',
        value=ign_partition,
    )

    # robot_state_publisher 位于 /rm92 命名空间下，必须把 joint_states 重映射到根命名空间 /joint_states，
    # 否则收不到 joint_state_broadcaster 的关节角，导致 base_link -> 0_Link -> livox_frame TF 断链、RViz2 点云无法显示
    remappings = [
        ('/tf', 'tf'),
        ('/tf_static', 'tf_static'),
        ('joint_states', '/joint_states'),
    ]

    robot_state_publisher = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        namespace='rm92',
        parameters=[{
            'use_sim_time': True,
            'robot_description': robot_description,
        }],
        remappings=remappings,
        output='screen',
    )

    spawn_robot = Node(
        package='ros_gz_sim',
        executable='create',
        arguments=[
            '-string', robot_description,
            '-name', robot['name'],
            '-x', x_pose,
            '-y', y_pose,
            '-z', z_pose,
            '-Y', yaw,
        ],
        output='screen',
    )

    rname = robot['name']
    sensor_bridge = Node(
        package='ros_gz_bridge',
        executable='parameter_bridge',
        arguments=[
            '/imu/data@sensor_msgs/msg/Imu[ignition.msgs.IMU',
            '/imu/mid360@sensor_msgs/msg/Imu[ignition.msgs.IMU',
            '/lidar/points@sensor_msgs/msg/PointCloud2[ignition.msgs.PointCloudPacked',
            f'/{rname}/cmd_vel@geometry_msgs/msg/Twist]ignition.msgs.Twist',
            f'/{rname}/kinematic_imu@sensor_msgs/msg/Imu[ignition.msgs.IMU',
            f'/{rname}/odometry@nav_msgs/msg/Odometry[ignition.msgs.Odometry',
            f'/{rname}/front_industrial_camera/image@sensor_msgs/msg/Image[ignition.msgs.Image',
            f'/{rname}/front_industrial_camera/camera_info@sensor_msgs/msg/CameraInfo[ignition.msgs.CameraInfo',
            f'/{rname}/gimbal_imu@sensor_msgs/msg/Imu[ignition.msgs.IMU',
            f'/{rname}/small_shooter/shoot@std_msgs/msg/Int32]ignition.msgs.Int32',
            f'/{rname}/small_shooter/set_vel@std_msgs/msg/Float64]ignition.msgs.Double',
            '/referee_system/shoot_info@std_msgs/msg/String[ignition.msgs.StringMsg',
            '/referee_system/attack_info@std_msgs/msg/String[ignition.msgs.StringMsg',
        ],
        remappings=[
            (f'/{rname}/odometry', f'/{rname}/chassis_odometry_gt'),
        ],
        output='screen',
    )

    activate_controllers = TimerAction(
        period=3.0,
        actions=[Node(
            package='controller_manager',
            executable='spawner',
            arguments=['joint_state_broadcaster', 'gimbal_position_controller',
                       'gimbal_yaw_controller',
                       '--controller-manager', '/controller_manager',
                       '--controller-manager-timeout', '30'],
            output='screen',
        )],
    )

    sim_livox = Node(
        package='cs_robot_description',
        executable='sim_livox',
        name='sim_livox',
        parameters=[{'use_sim_time': True,
                     'input_imu_topic': f"/{robot['name']}/kinematic_imu"}],
        output='screen',
    )

    controller_joint = Node(
        package='cs_robot_description',
        executable='controller_joint',
        name='controller_joint',
        condition=UnlessCondition(LaunchConfiguration('mcu_sim')),
        parameters=[
            os.path.join(pkg_share, 'config', 'controller_joint.yaml'),
            {
                'robot_name': rname,
                'chassis_cmd_vel_topic': f'/{rname}/cmd_vel',
                'chassis_odom_topic': f'/{rname}/chassis_odometry_gt',
            },
        ],
        output='screen',
    )

    mcu_overrides = {
        'use_sim_time': True,
        'robot_name': rname,
    }
    spin_enable_str = LaunchConfiguration('spin_enable').perform(context).strip()
    if spin_enable_str:
        mcu_overrides['spin_enabled'] = spin_enable_str.lower() in ('true', '1', 'yes', 'on')
    chassis_spin_str = LaunchConfiguration('chassis_spin_wz').perform(context).strip()
    if chassis_spin_str:
        mcu_overrides['chassis_spin_wz'] = float(chassis_spin_str)
    big_yaw_patrol_str = LaunchConfiguration('big_yaw_patrol_wz').perform(context).strip()
    if big_yaw_patrol_str:
        mcu_overrides['big_yaw_patrol_wz'] = float(big_yaw_patrol_str)

    sim_mcu_node = Node(
        package='cs_robot_description',
        executable='sim_mcu_node',
        name='sim_mcu_node',
        condition=IfCondition(LaunchConfiguration('mcu_sim')),
        parameters=[
            os.path.join(pkg_share, 'config', 'sim_mcu.yaml'),
            mcu_overrides,
        ],
        output='screen',
    )

    return [
        set_ign_partition,
        set_plugin_path,
        robot_state_publisher,
        spawn_robot,
        sensor_bridge,
        activate_controllers,
        controller_joint,
        sim_mcu_node,
        sim_livox,
    ]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument(
            'mcu_sim', default_value='true',
            description='是否用 sim_mcu_node 替代 controller_joint（小陀螺 + 大 Yaw 巡扫 + 缩头归零互锁 + MCU 上行）',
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
        OpaqueFunction(function=_build_actions),
    ])
