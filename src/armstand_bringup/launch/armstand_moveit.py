"""Shared MoveIt configuration for the armstand robot (used by the launch files)."""
from moveit_configs_utils import MoveItConfigsBuilder


def moveit_config(sim_gazebo=True):
    return (
        MoveItConfigsBuilder('armstand', package_name='armstand_bringup')
        .robot_description(file_path='urdf/armstand.urdf.xacro',
                           mappings={'sim_gazebo': 'true' if sim_gazebo else 'false'})
        .robot_description_semantic(file_path='config/armstand.srdf')
        .robot_description_kinematics(file_path='config/kinematics.yaml')
        .joint_limits(file_path='config/joint_limits.yaml')
        .trajectory_execution(file_path='config/moveit_controllers.yaml')
        .planning_pipelines(pipelines=['ompl', 'pilz_industrial_motion_planner'],
                            default_planning_pipeline='ompl')
        .pilz_cartesian_limits(file_path='config/pilz_cartesian_limits.yaml')
        .moveit_cpp(file_path='config/moveit_py.yaml')
        .to_moveit_configs()
    )
