from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    package_share = Path(get_package_share_directory('a200_ros2_control'))
    robot_description = (package_share / 'urdf' / 'a200_test.urdf').read_text()

    return LaunchDescription([
        Node(
            package='robot_state_publisher',
            executable='robot_state_publisher',
            name='robot_state_publisher',
            parameters=[{'robot_description': robot_description}],
            output='screen',
        ),
        Node(
            package='controller_manager',
            executable='ros2_control_node',
            name='controller_manager',
            parameters=[str(package_share / 'config' / 'controllers.yaml')],
            remappings=[('robot_description', '/robot_description')],
            output='screen',
        ),
    ])
