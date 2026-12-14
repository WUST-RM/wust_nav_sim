from ament_index_python.packages import get_package_share_path
from launch import LaunchDescription
from launch.actions import Shutdown
from launch_ros.actions import Node
import xacro


def generate_launch_description():
    share = get_package_share_path('cs_robot_description')
    model = xacro.process_file(str(share / 'urdf' / 'RM_9.2.xacro'))
    return LaunchDescription([
        Node(
            package='robot_state_publisher', executable='robot_state_publisher',
            parameters=[{'robot_description': model.toxml()}],
        ),
        Node(package='joint_state_publisher_gui', executable='joint_state_publisher_gui'),
        Node(
            package='rviz2', executable='rviz2',
            arguments=['-d', str(share / 'rviz' / 'display.rviz')],
            on_exit=Shutdown(),
        ),
    ])
