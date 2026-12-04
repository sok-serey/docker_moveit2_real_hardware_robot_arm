"""Plan with MoveIt in RViz and move the REAL arm.

Start the bridge on the PC first (it drives the motors):
    python hardware/moveit_bridge.py
Then in the container:
    ros2 launch armstand_bringup real_arm.launch.py

MoveIt runs its demo (mock hardware): Plan & Execute moves the simulated arm, and
real_arm_bridge streams its joint angles to the bridge, which makes the motors follow.
The real joint angles are published on /real_joint_states.
"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('host', default_value='host.docker.internal,192.168.65.254',
                              description='address(es) of the PC running moveit_bridge.py'),
        DeclareLaunchArgument('port', default_value='5566'),
        IncludeLaunchDescription(PythonLaunchDescriptionSource(
            PathJoinSubstitution([FindPackageShare('armstand_moveit_config'), 'launch', 'demo.launch.py']))),
        Node(
            package='armstand_bringup',
            executable='real_arm_bridge.py',
            parameters=[{'mode': 'follow',
                         'host': LaunchConfiguration('host'),
                         'port': LaunchConfiguration('port')}],
            output='screen',
        ),
    ])
