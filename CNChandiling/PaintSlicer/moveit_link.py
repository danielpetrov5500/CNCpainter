"""Send a checked paint trajectory to a running RobotPainterCNC simulation."""

import math
import time

from builtin_interfaces.msg import Duration
from controller_manager_msgs.srv import ListControllers
from geometry_msgs.msg import Point, Pose, Quaternion
from moveit_msgs.action import ExecuteTrajectory, MoveGroup
from moveit_msgs.msg import (
    AttachedCollisionObject, CollisionObject, Constraints, DisplayTrajectory,
    JointConstraint, MoveItErrorCodes, RobotState, RobotTrajectory,
)
from moveit_msgs.srv import ApplyPlanningScene, GetStateValidity
import numpy as np
import rclpy
from rclpy.action import ActionClient
from rclpy.qos import DurabilityPolicy, QoSProfile
from sensor_msgs.msg import JointState
from shape_msgs.msg import Mesh, MeshTriangle
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint


def joint_state(names, positions):
    return JointState(name=list(names), position=list(positions))


def trajectory_message(names, positions, times):
    points = []
    for pose, time in zip(positions, times):
        nanoseconds = round(time * 1_000_000_000)
        points.append(JointTrajectoryPoint(
            positions=list(pose),
            time_from_start=Duration(sec=nanoseconds // 1_000_000_000, nanosec=nanoseconds % 1_000_000_000)))
    return RobotTrajectory(joint_trajectory=JointTrajectory(joint_names=list(names), points=points))


def figurine_object(triangles):
    vertices, indices = np.unique(triangles.reshape(-1, 3), axis=0, return_inverse=True)
    mesh = Mesh(
        vertices=[Point(x=x/1000, y=y/1000, z=z/1000) for x, y, z in vertices],
        triangles=[MeshTriangle(vertex_indices=face.tolist()) for face in indices.reshape(-1, 3)],
    )
    figurine = CollisionObject(
        id="paint_slicer_figurine", operation=CollisionObject.ADD,
        pose=Pose(orientation=Quaternion(w=1.0)),
        meshes=[mesh], mesh_poses=[Pose(orientation=Quaternion(w=1.0))],
    )
    figurine.header.frame_id = "turntable"
    return AttachedCollisionObject(link_name="turntable", object=figurine, touch_links=["turntable"])


class MoveItSession:
    def __init__(self, node):
        self.node = node
        self.display = node.create_publisher(
            DisplayTrajectory, "/display_planned_path",
            QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))

    def wait(self, future, timeout, description):
        rclpy.spin_until_future_complete(self.node, future, timeout_sec=timeout)
        if not future.done():
            raise RuntimeError(f"MoveIt timed out during {description}")
        return future.result()

    def service(self, service_type, name):
        client = self.node.create_client(service_type, name)
        if not client.wait_for_service(timeout_sec=5.0):
            raise RuntimeError(f"Cannot reach {name}. Use the launcher with bridge OFF and its ROS domain.")
        return client

    def check_simulation(self):
        controllers = self.service(ListControllers, "/controller_manager/list_controllers")
        response = self.wait(controllers.call_async(ListControllers.Request()), 5, "controller check")
        if not any(c.name == "painter_controller" and c.state == "active" for c in response.controller):
            raise RuntimeError("The simulated painter controller is not active")

    def add_figurine(self, figurine):
        scene_client = self.service(ApplyPlanningScene, "/apply_planning_scene")
        request = ApplyPlanningScene.Request()
        request.scene.is_diff = True
        request.scene.robot_state.is_diff = True
        request.scene.robot_state.attached_collision_objects = [figurine]
        if not self.wait(scene_client.call_async(request), 15, "attaching the figurine").success:
            raise RuntimeError("MoveIt could not attach the figurine to the turntable")

    def validate_path(self, names, positions):
        validity = self.service(GetStateValidity, "/check_state_validity")
        # Check the waypoints and their midpoints against the live planning scene.
        states = np.empty((2 * len(positions) - 1, len(names)))
        states[::2] = positions
        states[1::2] = (positions[:-1] + positions[1:]) / 2
        for pose in states:
            request = GetStateValidity.Request(
                robot_state=RobotState(joint_state=joint_state(names, pose), is_diff=True),
                group_name="painter",
            )
            response = self.wait(validity.call_async(request), 5, "checking the paint path")
            if not response.valid:
                pairs = ", ".join(f"{c.contact_body_1} / {c.contact_body_2}" for c in response.contacts[:3])
                detail = f" ({pairs})" if pairs else ""
                raise RuntimeError(f"MoveIt rejected the pose at table {math.degrees(pose[3]):.1f}°{detail}")

    def show_path(self, names, first, figurine, trajectory):
        message = DisplayTrajectory(model_id="cnc_painter",
            trajectory_start=RobotState(joint_state=joint_state(names, first),
                                        attached_collision_objects=[figurine], is_diff=True),
            trajectory=[trajectory])
        # Give RViz time to match the publisher and receive the preview.
        if not self.wait_for_rviz():
            raise RuntimeError("RViz is not listening to /display_planned_path")
        self.display.publish(message)
        for _ in range(3):
            rclpy.spin_once(self.node, timeout_sec=0.1)

    def wait_for_rviz(self):
        deadline = time.monotonic() + 5.0
        while self.display.get_subscription_count() == 0 and time.monotonic() < deadline:
            rclpy.spin_once(self.node, timeout_sec=0.1)
        return self.display.get_subscription_count() > 0

    def run_action(self, action_type, topic, goal, timeout):
        client = ActionClient(self.node, action_type, topic)
        try:
            if not client.wait_for_server(timeout_sec=5.0):
                raise RuntimeError(f"Cannot reach {topic}")
            handle = self.wait(client.send_goal_async(goal), 5, topic)
            if not handle.accepted:
                raise RuntimeError(f"MoveIt rejected the goal for {topic}")
            try:
                result = self.wait(handle.get_result_async(), timeout, topic).result
            except (KeyboardInterrupt, RuntimeError):
                self.wait(handle.cancel_goal_async(), 5, f"canceling {topic}")
                raise
            if result.error_code.val != MoveItErrorCodes.SUCCESS:
                raise RuntimeError(f"{topic} failed with MoveIt error {result.error_code.val}")
        finally:
            client.destroy()

    def move_to_start(self, names, positions):
        goal = MoveGroup.Goal()
        goal.request.group_name = "painter"
        goal.request.start_state.is_diff = True
        goal.request.allowed_planning_time = 5.0
        goal.request.num_planning_attempts = 5
        goal.request.max_velocity_scaling_factor = 0.5
        goal.request.max_acceleration_scaling_factor = 0.5
        goal.request.goal_constraints = [Constraints(joint_constraints=[
            JointConstraint(joint_name=name, position=float(position),
                            tolerance_above=0.001, tolerance_below=0.001, weight=1.0)
            for name, position in zip(names, positions)
        ])]
        goal.planning_options.planning_scene_diff.is_diff = True
        goal.planning_options.planning_scene_diff.robot_state.is_diff = True
        self.run_action(MoveGroup, "/move_action", goal, 45)


def send_to_moveit(names, positions, times, triangles, execute):
    rclpy.init()
    node = rclpy.create_node("paint_slicer")
    try:
        session = MoveItSession(node)
        session.check_simulation()
        figurine = figurine_object(triangles)
        session.add_figurine(figurine)
        session.validate_path(names, positions)
        trajectory = trajectory_message(names, positions, times)
        if execute:
            print("Moving to the beginning of the pass in simulation...", flush=True)
            session.move_to_start(names, positions[0])
        session.show_path(names, positions[0], figurine, trajectory)
        if execute:
            goal = ExecuteTrajectory.Goal(trajectory=trajectory)
            print("Executing the rotary paint path in simulation...", flush=True)
            session.run_action(ExecuteTrajectory, "/execute_trajectory", goal, float(times[-1]) * 2 + 15)
        print("Paint path sent to RViz.")
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
