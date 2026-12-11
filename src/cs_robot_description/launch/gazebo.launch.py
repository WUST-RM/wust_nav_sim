import os
import subprocess
import time

import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    IncludeLaunchDescription,
    OpaqueFunction,
    RegisterEventHandler,
    SetEnvironmentVariable,
    TimerAction,
)
from launch.conditions import IfCondition, UnlessCondition
from launch.event_handlers import OnShutdown
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PythonExpression
from launch_ros.actions import Node


def _build_actions(context):
    pkg_share = get_package_share_directory('cs_robot_description')
    pkg_prefix = os.path.dirname(os.path.dirname(pkg_share))
    pkg_ros_gz_sim = get_package_share_directory('ros_gz_sim')

    sim_config_path = os.path.join(pkg_share, 'config', 'sim.yaml')
    with open(sim_config_path) as f:
        sim_config = yaml.safe_load(f)
    world_override = LaunchConfiguration('world').perform(context).strip()
    world_name = world_override or sim_config['world']

    worlds_dir = os.path.join(pkg_share, 'world', 'worlds')
    world_sdf = os.path.join(worlds_dir, world_name + '.sdf')
    if not os.path.isfile(world_sdf):
        alt_sdf = os.path.join(worlds_dir, world_name + '_world.sdf')
        if os.path.isfile(alt_sdf):
            world_sdf = alt_sdf
        else:
            available = sorted(
                f[:-4] for f in os.listdir(worlds_dir) if f.endswith('.sdf')
            )
            raise FileNotFoundError(
                f"找不到世界文件 '{world_name}.sdf'（目录：{worlds_dir}）。可用世界：{', '.join(available)}"
            )

    # 模型与网格资源路径：全部内置于 cs_robot_description
    pkg_share_parent = os.path.dirname(pkg_share)
    world_models = os.path.join(pkg_share, 'world', 'models')
    local_models = os.path.join(pkg_share, 'models')
    existing = os.environ.get('IGN_GAZEBO_RESOURCE_PATH', '')
    parts = [pkg_share_parent, world_models, local_models] + ([existing] if existing else [])
    resource_path = os.pathsep.join(parts)

    ign_config = os.path.join(pkg_share, 'world', 'ign', 'gui.config')

    set_resource_path = SetEnvironmentVariable(
        name='IGN_GAZEBO_RESOURCE_PATH',
        value=resource_path,
    )
    set_gz_resource_path = SetEnvironmentVariable(
        name='GZ_SIM_RESOURCE_PATH',
        value=resource_path,
    )

    # 隔离 Ignition Transport 分区，避免与同机其他 Gazebo 仿真实例（同样 world name='default'）抢占地图与时钟
    ign_partition = (
        LaunchConfiguration('ign_partition').perform(context).strip()
        or os.environ.get('IGN_PARTITION', '').strip()
        or 'wust_nav_sim'
    )
    set_ign_partition = SetEnvironmentVariable(
        name='IGN_PARTITION',
        value=ign_partition,
    )

    # 插件路径：内置 ChassisDrive / GimbalDrive / KinematicImu 在 <pkg_prefix>/lib
    plugin_dirs = [os.path.join(pkg_prefix, 'lib')]
    existing_plugins = os.environ.get('IGN_GAZEBO_SYSTEM_PLUGIN_PATH', '')
    if existing_plugins:
        plugin_dirs.append(existing_plugins)
    set_plugin_path = SetEnvironmentVariable(
        name='IGN_GAZEBO_SYSTEM_PLUGIN_PATH',
        value=os.pathsep.join(plugin_dirs),
    )

    gui = LaunchConfiguration('gui').perform(context).lower() == 'true'
    run = LaunchConfiguration('run').perform(context).lower() == 'true'
    gui_delay = float(LaunchConfiguration('gui_delay').perform(context))
    run_flag = ' -r' if run else ''
    gz_sim_launch = os.path.join(pkg_ros_gz_sim, 'launch', 'gz_sim.launch.py')

    # 先独立启动 Gazebo server (-s)，等大场地网格加载并发布 /world/default/scene/info 后再拉起 GUI (-g)，
    # 彻底消除 MinimalScene / GzSceneManager 抢跑导致的偶发空场景/黑屏；任意一方退出即联动清理整个仿真。
    gazebo_server = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(gz_sim_launch),
        launch_arguments={
            'gz_version': '6',
            'gz_args': f'{world_sdf} -s{run_flag}',
            'on_exit_shutdown': 'true',
        }.items(),
    )

    gazebo_gui = TimerAction(
        period=gui_delay,
        actions=[
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(gz_sim_launch),
                launch_arguments={
                    'gz_version': '6',
                    'gz_args': f'-g --gui-config {ign_config}',
                    'on_exit_shutdown': 'true',
                }.items(),
            )
        ],
    ) if gui else None

    clock_bridge = Node(
        package='ros_gz_bridge',
        executable='parameter_bridge',
        name='clock_bridge',
        arguments=['/clock@rosgraph_msgs/msg/Clock[ignition.msgs.Clock'],
        output='screen',
    )

    # ign 的 ruby 外壳收到 SIGINT 后，ign gazebo server / gui 子进程会改写 argv[0]（不再含 world_sdf）且经常不退出，
    # 残留下来会和下次启动冲突。退出时同时按 world_sdf 与 ign_config 找到 server/gui 外壳 PID，连同全部子进程一起先 TERM、3 s 后 KILL。
    def _kill_gazebo(_ctx):
        targets = set()
        for pattern in ('gazebo ' + world_sdf, '--gui-config ' + ign_config):
            res = subprocess.run(['pgrep', '-f', pattern], capture_output=True, text=True, check=False)
            parents = [p.strip() for p in res.stdout.splitlines() if p.strip().isdigit()]
            targets.update(parents)
            for pid in parents:
                ch = subprocess.run(['pgrep', '-P', pid], capture_output=True, text=True, check=False)
                for c in ch.stdout.splitlines():
                    if c.strip().isdigit():
                        targets.add(c.strip())
        if not targets:
            return []
        for sig in ('-TERM', '-KILL'):
            for pid in list(targets):
                subprocess.run(['kill', sig, pid], check=False)
            if sig == '-TERM':
                for _ in range(30):
                    alive = [p for p in targets if os.path.exists(f'/proc/{p}')]
                    if not alive:
                        return []
                    time.sleep(0.1)
        return []

    cleanup_on_shutdown = RegisterEventHandler(
        OnShutdown(on_shutdown=[OpaqueFunction(function=_kill_gazebo)])
    )

    actions = [
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                os.path.join(pkg_share, 'launch', 'rendering.launch.py')
            ),
            launch_arguments={
                'render_backend': LaunchConfiguration('render_backend').perform(context),
            }.items(),
        ),
        cleanup_on_shutdown,
        set_ign_partition,
        set_resource_path,
        set_gz_resource_path,
        set_plugin_path,
        gazebo_server,
        clock_bridge,
    ]
    if gazebo_gui is not None:
        actions.append(gazebo_gui)
    return actions


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('gui', default_value='true'),
        DeclareLaunchArgument('run', default_value='false'),
        DeclareLaunchArgument('gui_delay', default_value='2.5',
                              description='等待 Gazebo server 加载世界后再启动 GUI 的延迟（秒），避免空视口竞态'),
        DeclareLaunchArgument('world', default_value='',
                              description='覆盖 sim.yaml 的世界名，如 rmuc_2027_world / rmul_2027_world'),
        DeclareLaunchArgument('render_backend', default_value='auto',
                              choices=['auto', 'nvidia', 'system'],
                              description='渲染后端：auto（默认，优先 NVIDIA 自动回退）| nvidia | system'),
        DeclareLaunchArgument('ign_partition', default_value='',
                              description='Ignition Transport 分区名（默认 wust_nav_sim）'),
        OpaqueFunction(function=_build_actions),
    ])
