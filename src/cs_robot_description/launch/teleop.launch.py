"""哨兵键盘遥控启动入口：弹出独立交互终端运行 cs_robot_description/keyboard_teleop.py。

因为 keyboard_teleop.py 通过 termios 读取标准输入，ros2 launch 直接拉起子节点没有交互 TTY；
这里默认通过 xterm（或可选 gnome-terminal）弹出独立按键窗口，并显式使用 /usr/bin/python3
避免 conda 环境覆盖系统 rclpy。

用法：
    ros2 launch cs_robot_description teleop.launch.py
    ros2 launch cs_robot_description teleop.launch.py linear_speed:=0.6 angular_speed:=1.0  # 建图慢速模式
    ros2 launch cs_robot_description teleop.launch.py terminal:=gnome-terminal
"""
import shutil

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def _resolve_prefix(terminal: str) -> str:
    python_bin = '/usr/bin/python3'
    if terminal == 'none':
        return python_bin

    if terminal == 'auto':
        if shutil.which('xterm'):
            terminal = 'xterm'
        elif shutil.which('gnome-terminal'):
            terminal = 'gnome-terminal'
        else:
            return python_bin

    if terminal == 'xterm':
        return (
            'xterm -u8 -fa "Noto Sans Mono CJK SC" -fs 11 '
            '-bg "#1e1e22" -fg "#f0f0f0" -geometry 92x24 '
            f'-title "Sentry Keyboard Teleop" -e {python_bin}'
        )
    if terminal == 'gnome-terminal':
        return f'gnome-terminal --wait --title="哨兵键盘遥控" -- {python_bin}'
    raise ValueError(f'Unsupported terminal option: {terminal}')


def _build_actions(context):
    linear_speed = float(LaunchConfiguration('linear_speed').perform(context))
    angular_speed = float(LaunchConfiguration('angular_speed').perform(context))
    use_sim_time = LaunchConfiguration('use_sim_time').perform(context).lower() == 'true'
    terminal = LaunchConfiguration('terminal').perform(context)
    cmd_vel_topic = LaunchConfiguration('cmd_vel_topic').perform(context)

    remappings = []
    if cmd_vel_topic and cmd_vel_topic != 'cmd_vel':
        remappings.append(('cmd_vel', cmd_vel_topic))

    return [
        Node(
            package='cs_robot_description',
            executable='keyboard_teleop.py',
            name='keyboard_teleop',
            output='screen',
            prefix=_resolve_prefix(terminal),
            parameters=[{
                'use_sim_time': use_sim_time,
                'linear_speed': linear_speed,
                'angular_speed': angular_speed,
            }],
            remappings=remappings,
        )
    ]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument(
            'linear_speed', default_value='1.0',
            description='初始线速度 (m/s)，建图推荐 0.5~0.8',
        ),
        DeclareLaunchArgument(
            'angular_speed', default_value='2.0',
            description='初始角速度 (rad/s)，建图推荐 0.8~1.2',
        ),
        DeclareLaunchArgument(
            'use_sim_time', default_value='true',
            description='是否使用仿真时钟',
        ),
        DeclareLaunchArgument(
            'terminal', default_value='auto',
            choices=['auto', 'xterm', 'gnome-terminal', 'none'],
            description='交互终端：auto（优先 xterm）| xterm | gnome-terminal | none',
        ),
        DeclareLaunchArgument(
            'cmd_vel_topic', default_value='cmd_vel',
            description='速度控制输出话题名',
        ),
        OpaqueFunction(function=_build_actions),
    ])
