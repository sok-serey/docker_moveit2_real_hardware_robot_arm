"""Gazebo + MoveIt 2 + RViz for the armstand robot.

    ros2 launch armstand_bringup sim.launch.py              # Gazebo GUI + RViz
    ros2 launch armstand_bringup sim.launch.py gui:=false   # Gazebo without its window (faster)

Then, in another terminal:
    ros2 launch armstand_bringup pick_place.launch.py
"""
import os
import sys

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (AppendEnvironmentVariable, DeclareLaunchArgument,
                            IncludeLaunchDescription, RegisterEventHandler, TimerAction)
from launch.conditions import IfCondition
from launch.event_handlers import OnProcessExit
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PythonExpression
from launch_ros.actions import Node

sys.path.insert(0, os.path.dirname(os.path.realpath(__file__)))
from armstand_moveit import moveit_config  # noqa: E402


def generate_launch_description():
    bringup = get_package_share_directory('armstand_bringup')
    description = get_package_share_directory('armstand_description')
    world = os.path.join(bringup, 'worlds', 'pick_place.sdf')

    gui = LaunchConfiguration('gui')
    rviz = LaunchConfiguration('rviz')
    config = moveit_config()
    sim_time = {'use_sim_time': True}

    # Let Gazebo find package://armstand_description/meshes/...
    resource_path = AppendEnvironmentVariable(
        'GZ_SIM_RESOURCE_PATH', os.path.dirname(description))

    gazebo = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(
            get_package_share_directory('ros_gz_sim'), 'launch', 'gz_sim.launch.py')),
        launch_arguments={
            'gz_args': PythonExpression([
                "'-r -v 1 ", world, "' + ('' if '", gui, "' == 'true' else ' -s')"]),
            'on_exit_shutdown': 'true',
        }.items(),
    )

    clock_bridge = Node(
        package='ros_gz_bridge', executable='parameter_bridge',
        arguments=['/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock'],
        output='screen',
    )

    robot_state_publisher = Node(
        package='robot_state_publisher', executable='robot_state_publisher',
        parameters=[config.robot_description, sim_time],
        output='screen',
    )

    spawn_robot = Node(
        package='ros_gz_sim', executable='create',
        arguments=['-topic', 'robot_description', '-name', 'armstand'],
        output='screen',
    )

    # Start all controllers once the robot is in Gazebo. One spawner for all of them,
    # with long timeouts: Gazebo can run slower than real time on software rendering.
    spawner = Node(
        package='controller_manager', executable='spawner',
        arguments=['joint_state_broadcaster', 'arm_controller', 'gripper_controller',
                   '--controller-manager-timeout', '120', '--switch-timeout', '60'],
        output='screen',
    )
    controllers = RegisterEventHandler(OnProcessExit(
        target_action=spawn_robot, on_exit=[spawner]))

    move_group = Node(
        package='moveit_ros_move_group', executable='move_group',
        parameters=[config.to_dict(), sim_time],
        output='screen',
    )

    rviz_node = Node(
        package='rviz2', executable='rviz2',
        arguments=['-d', os.path.join(bringup, 'rviz', 'moveit.rviz')],
        parameters=[config.robot_description, config.robot_description_semantic,
                    config.robot_description_kinematics, config.planning_pipelines,
                    config.joint_limits, sim_time],
        condition=IfCondition(rviz),
        output='log',
    )

    return LaunchDescription([
        DeclareLaunchArgument('gui', default_value='true', description='Show the Gazebo window'),
        DeclareLaunchArgument('rviz', default_value='true', description='Start RViz'),
        resource_path,
        gazebo,
        clock_bridge,
        robot_state_publisher,
        spawn_robot,
        controllers,
        # Give the controllers a moment before MoveIt starts listening
        TimerAction(period=5.0, actions=[move_group, rviz_node]),
    ])
