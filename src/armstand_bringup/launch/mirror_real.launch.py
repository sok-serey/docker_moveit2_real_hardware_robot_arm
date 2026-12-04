"""Show the REAL arm in RViz (motors stay off) to check every joint turns the right way.

Start the bridge on the PC first:
    python hardware/moveit_bridge.py --mirror
Then in the container:
    ros2 launch armstand_bringup mirror_real.launch.py

Move the real arm by hand: the arm in RViz must move the same way. If a joint turns the
opposite way, flip its SIGN in hardware/moveit_bridge.py.
"""
import os

import xacro
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    description_pkg = get_package_share_directory('armstand_description')
    bringup_pkg = get_package_share_directory('armstand_bringup')
    urdf_file = os.path.join(description_pkg, 'urdf', 'armstand_moveit_config.urdf.xacro')
    robot_description = xacro.process_file(urdf_file).toxml()

    return LaunchDescription([
        DeclareLaunchArgument('host', default_value='host.docker.internal,192.168.65.254'),
        DeclareLaunchArgument('port', default_value='5566'),
        Node(
            package='robot_state_publisher',
            executable='robot_state_publisher',
            parameters=[{'robot_description': robot_description}],
        ),
        Node(
            package='armstand_bringup',
            executable='real_arm_bridge.py',
            parameters=[{'mode': 'mirror',
                         'host': LaunchConfiguration('host'),
                         'port': LaunchConfiguration('port')}],
            output='screen',
        ),
        Node(
            package='rviz2',
            executable='rviz2',
            arguments=['-d', os.path.join(bringup_pkg, 'rviz', 'display.rviz')],
        ),
    ])
