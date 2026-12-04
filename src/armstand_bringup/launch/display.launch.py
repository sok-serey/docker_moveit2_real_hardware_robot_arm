"""Show the arm in RViz and move each joint with sliders.

    ros2 launch armstand_bringup display.launch.py
"""
import os

import xacro
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    description_pkg = get_package_share_directory('armstand_description')
    bringup_pkg = get_package_share_directory('armstand_bringup')

    urdf_file = os.path.join(description_pkg, 'urdf', 'armstand_moveit_config.urdf.xacro')
    robot_description = xacro.process_file(urdf_file).toxml()

    return LaunchDescription([
        Node(
            package='robot_state_publisher',
            executable='robot_state_publisher',
            parameters=[{'robot_description': robot_description}],
        ),
        Node(
            package='joint_state_publisher_gui',
            executable='joint_state_publisher_gui',
        ),
        Node(
            package='rviz2',
            executable='rviz2',
            arguments=['-d', os.path.join(bringup_pkg, 'rviz', 'display.rviz')],
        ),
    ])
