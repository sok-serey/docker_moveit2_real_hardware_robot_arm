#!/usr/bin/env python3
"""Pick the red cube and place it on top of the blue block, using MoveIt 2 (moveit_py).

Start the simulation first:
    ros2 launch armstand_bringup sim.launch.py
Then:
    ros2 launch armstand_bringup pick_place.launch.py
"""
import os
import time

import rclpy
from geometry_msgs.msg import Pose, PoseStamped
from moveit.planning import MoveItPy, PlanRequestParameters
from moveit_msgs.msg import AttachedCollisionObject, CollisionObject, PlanningScene
from moveit_msgs.srv import ApplyPlanningScene
from shape_msgs.msg import SolidPrimitive

# ---------------------------------------------------------------------------
# Scene (must match worlds/pick_place.sdf). Positions are box centers in metres.
# The arm reaches best with the gripper pointing down between z = 0.10 and 0.20 m.
# ---------------------------------------------------------------------------
TABLE = {'pos': (0.0, -0.30, 0.04), 'size': (0.50, 0.22, 0.08)}
CUBE = {'pos': (-0.08, -0.27, 0.095), 'size': (0.03, 0.03, 0.03)}       # object to pick
TARGET = {'pos': (0.08, -0.27, 0.095), 'size': (0.05, 0.05, 0.03)}       # place on top of this

APPROACH = 0.06       # how far above the object to start the straight-down move (m)
GRASP_OFFSET = 0.005  # hold the cube slightly above its center so fingertips don't hit the table
GRIPPER_CLOSED = 1.0  # joint8: 0 = open, 1 = closed (stops on the cube before that)

FRAME = 'world'
TCP = 'tcp'
FINGER_LINKS = ['gripper_L', 'gripper_R', 'j8_link', 'j7_link']


class PickPlace:
    def __init__(self):
        self.robot = MoveItPy(node_name='moveit_py')
        self.arm = self.robot.get_planning_component('arm')
        self.gripper = self.robot.get_planning_component('gripper')
        self.scene_monitor = self.robot.get_planning_scene_monitor()
        self.free_params = PlanRequestParameters(self.robot, 'free_move')
        self.lin_params = PlanRequestParameters(self.robot, 'lin_move')

        # Copy the scene to move_group too, so the objects show up in RViz
        self.node = rclpy.create_node('pick_place_rviz_scene')
        self.rviz_scene = self.node.create_client(ApplyPlanningScene, '/apply_planning_scene')

    # ----------------------------------------------------------------- helpers
    def log(self, msg):
        print(f'[pick_place] {msg}', flush=True)

    @staticmethod
    def box(name, pos, size):
        co = CollisionObject()
        co.header.frame_id = FRAME
        co.id = name
        prim = SolidPrimitive(type=SolidPrimitive.BOX, dimensions=list(size))
        pose = Pose()
        pose.position.x, pose.position.y, pose.position.z = pos
        pose.orientation.w = 1.0
        co.primitives.append(prim)
        co.primitive_poses.append(pose)
        co.operation = CollisionObject.ADD
        return co

    @staticmethod
    def tcp_pose(x, y, z):
        """Gripper pointing straight down, fingers closing along the world Y axis."""
        ps = PoseStamped()
        ps.header.frame_id = FRAME
        ps.pose.position.x, ps.pose.position.y, ps.pose.position.z = x, y, z
        ps.pose.orientation.w = 1.0
        return ps

    def execute(self, component, params, what):
        result = component.plan(single_plan_parameters=params)
        if not result:
            return False
        self.robot.execute(result.trajectory, controllers=[])
        self.log(f'done: {what}')
        return True

    def move_to_pose(self, x, y, z, what, straight=False):
        """Move the TCP to (x, y, z). straight=True tries a straight line first (Pilz LIN)."""
        self.log(f'moving: {what}')
        for params in ([self.lin_params, self.free_params] if straight else [self.free_params]):
            self.arm.set_start_state_to_current_state()
            self.arm.set_goal_state(pose_stamped_msg=self.tcp_pose(x, y, z), pose_link=TCP)
            if self.execute(self.arm, params, what):
                return
        raise RuntimeError(f'could not plan: {what}')

    def move_to_named(self, component, name):
        self.log(f'moving: {name}')
        component.set_start_state_to_current_state()
        component.set_goal_state(configuration_name=name)
        if not self.execute(component, self.free_params, name):
            raise RuntimeError(f'could not plan: {name}')

    def set_gripper(self, value, what):
        self.log(f'gripper: {what}')
        self.gripper.set_start_state_to_current_state()
        state = self.gripper.get_start_state()
        state.joint_positions = {'joint8': value}
        self.gripper.set_goal_state(robot_state=state)
        if not self.execute(self.gripper, self.free_params, what):
            raise RuntimeError(f'could not move gripper: {what}')
        time.sleep(0.5)

    # ------------------------------------------------------------ scene steps
    def update_rviz(self, objects=(), attached=()):
        """Send the same change to move_group so RViz shows it (optional, best effort)."""
        if not self.rviz_scene.wait_for_service(timeout_sec=2.0):
            return
        diff = PlanningScene(is_diff=True)
        diff.robot_state.is_diff = True
        diff.world.collision_objects = list(objects)
        diff.robot_state.attached_collision_objects = list(attached)
        future = self.rviz_scene.call_async(ApplyPlanningScene.Request(scene=diff))
        rclpy.spin_until_future_complete(self.node, future, timeout_sec=2.0)

    def setup_scene(self):
        objects = [self.box('table', **TABLE), self.box('red_cube', **CUBE),
                   self.box('blue_block', **TARGET)]
        with self.scene_monitor.read_write() as scene:
            for co in objects:
                scene.apply_collision_object(co)
            # The fingers may touch the cube, and the cube may touch the
            # table / blue block it is resting on
            acm = scene.allowed_collision_matrix
            for link in FINGER_LINKS + ['table', 'blue_block']:
                acm.set_entry('red_cube', link, True)
            scene.current_state.update()
        self.update_rviz(objects=objects)
        self.log('scene ready: table, red_cube, blue_block')

    def attach_cube(self, attach=True):
        aco = AttachedCollisionObject()
        aco.link_name = TCP
        aco.object.id = 'red_cube'
        aco.object.header.frame_id = FRAME
        aco.object.operation = CollisionObject.ADD if attach else CollisionObject.REMOVE
        aco.touch_links = FINGER_LINKS
        with self.scene_monitor.read_write() as scene:
            scene.process_attached_collision_object(aco)
            scene.current_state.update()
        self.update_rviz(attached=[aco])

    def detach_cube(self):
        self.attach_cube(attach=False)

    # ------------------------------------------------------------- main task
    def run(self):
        self.setup_scene()

        cx, cy, cz = CUBE['pos']
        tx, ty, tz = TARGET['pos']
        grasp_z = cz + GRASP_OFFSET
        # Cube bottom sits on the block top: block top + half cube (+ 5 mm to drop gently)
        place_z = tz + TARGET['size'][2] / 2 + CUBE['size'][2] / 2 + GRASP_OFFSET + 0.005

        # Pick
        self.set_gripper(0.0, 'open')
        self.move_to_pose(cx, cy, grasp_z + APPROACH, 'above the red cube')
        self.move_to_pose(cx, cy, grasp_z, 'down to the red cube', straight=True)
        self.set_gripper(GRIPPER_CLOSED, 'close (grasp)')
        self.attach_cube()
        self.move_to_pose(cx, cy, grasp_z + APPROACH, 'lift', straight=True)

        # Place
        self.move_to_pose(tx, ty, place_z + APPROACH, 'above the blue block')
        self.move_to_pose(tx, ty, place_z, 'down onto the blue block', straight=True)
        self.set_gripper(0.0, 'open (release)')
        self.detach_cube()
        self.move_to_pose(tx, ty, place_z + APPROACH, 'move up', straight=True)

        self.move_to_named(self.arm, 'home')
        self.log('pick and place finished!')


def main():
    rclpy.init()
    task = PickPlace()
    ok = False
    try:
        task.run()
        ok = True
    except RuntimeError as e:
        task.log(f'FAILED: {e}')
    # moveit_py can crash while cleaning up at exit, so leave directly
    os._exit(0 if ok else 1)


if __name__ == '__main__':
    main()
