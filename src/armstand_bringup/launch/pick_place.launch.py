"""Run the pick and place task (start sim.launch.py first).

    ros2 launch armstand_bringup pick_place.launch.py
"""
import os
import sys

from launch import LaunchDescription
from launch_ros.actions import Node

sys.path.insert(0, os.path.dirname(os.path.realpath(__file__)))
from armstand_moveit import moveit_config  # noqa: E402


def generate_launch_description():
    config = moveit_config()
    return LaunchDescription([
        Node(
            name='moveit_py',
            package='armstand_bringup',
            executable='pick_place.py',
            parameters=[config.to_dict(), {'use_sim_time': True}],
            output='screen',
        ),
    ])
