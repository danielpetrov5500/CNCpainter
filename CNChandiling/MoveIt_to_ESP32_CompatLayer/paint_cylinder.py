"""Paint the side of a cylinder standing on the centre of the turntable.

The turntable turns the cylinder while the level airbrush strokes up and down its
side, so the paint goes on as a zigzag that the turning table spreads around the
cylinder. Needs the ESP32 bridge and MoveIt to be running.

The launcher talks to this over standard input and output: PAINT_READY asks the
operator to place the cylinder and waits for "go"; "stop" ends the job at any time.
"""
import math
import sys
import threading
import time

import rclpy
from control_msgs.action import FollowJointTrajectory
from geometry_msgs.msg import Pose
from moveit_msgs.action import MoveGroup
from moveit_msgs.msg import CollisionObject, Constraints, JointConstraint, MotionPlanRequest, PlanningScene, RobotState
from moveit_msgs.srv import ApplyPlanningScene, GetPositionFK, GetPositionIK
from rclpy.action import ActionClient
from sensor_msgs.msg import JointState
from shape_msgs.msg import SolidPrimitive
from std_srvs.srv import Trigger
from trajectory_msgs.msg import JointTrajectoryPoint

ARM = ("shoulder", "elbow")
SPRAY_DISTANCE = 0.040  # From the tip of the airbrush to the cylinder.
BAND = 0.010  # Width one stroke paints. There is one stroke for every band around the cylinder.
STEP = 0.002  # Spacing of the points along the side.
STROKE_SPEED = 0.030  # Metres a second along the side.
JOINT_SPEED = 0.25  # Radians a second, under the bridge's 20 degrees a second.
TURN_PAUSE = 0.4  # Seconds at each end of a stroke, for the servos to catch up before turning back.
HIGHEST = 0.300  # Above anything the arm can reach.
# MoveIt places the point where the wrist holds the airbrush; the tip is this far in front of it.
GRIP_TO_TIP = 0.078
OBJECT = "paint_cylinder"


class Stopped(Exception):
    pass


class Job:
    def __init__(self, diameter, height):
        self.diameter, self.height = diameter, height
        self.node = rclpy.create_node("painter_cylinder_job")
        self.joints = None
        self.stop = threading.Event()
        self.go = threading.Event()
        self.goals = []
        self.node.create_subscription(JointState, "/joint_states", self.on_joints, 10)
        threading.Thread(target=rclpy.spin, args=(self.node,), daemon=True).start()
        threading.Thread(target=self.read_operator, daemon=True).start()

    def on_joints(self, message):
        self.joints = dict(zip(message.name, message.position))

    def read_operator(self):
        for line in sys.stdin:
            if line.strip() == "go":
                self.go.set()
            else:
                self.stop.set()

    def wait(self, future, seconds, what):
        deadline = time.monotonic() + seconds
        while not future.done():
            if self.stop.is_set():
                raise Stopped
            if time.monotonic() > deadline:
                raise RuntimeError(what + " did not answer.")
            time.sleep(0.02)
        return future.result()

    def call(self, kind, name, request, seconds=10, missing=None):
        client = self.node.create_client(kind, name)
        if not client.wait_for_service(timeout_sec=5):
            raise RuntimeError(missing or name + " is not available.")
        return self.wait(client.call_async(request), seconds, name)

    def trigger(self, name, seconds=40):
        result = self.call(Trigger, "/painter_esp32_bridge/" + name, Trigger.Request(), seconds,
                           "The ESP32 bridge is not running. Switch it on first.")
        if not result.success:
            raise RuntimeError(result.message)

    def state(self, joints):
        return RobotState(joint_state=JointState(name=list(joints), position=list(joints.values())))

    def solve(self, x, y, z, seed):
        """Shoulder and elbow angles that put the tip of the airbrush there, or None."""
        request = GetPositionIK.Request()
        request.ik_request.group_name = "arm"
        request.ik_request.robot_state = self.state(seed)
        request.ik_request.avoid_collisions = True
        request.ik_request.pose_stamped.header.frame_id = "base"
        pose = request.ik_request.pose_stamped.pose
        pose.position.x, pose.position.y, pose.position.z = x - GRIP_TO_TIP, y, z
        pose.orientation.w = 1.0
        request.ik_request.timeout.nanosec = 20_000_000
        result = self.call(GetPositionIK, "/compute_ik", request, missing="MoveIt is not running. Use Start MoveIt first.")
        if result.error_code.val != 1:
            return None
        found = dict(zip(result.solution.joint_state.name, result.solution.joint_state.position))
        return {name: found[name] for name in ARM}

    def scene(self, operation):
        thing = CollisionObject(id=OBJECT, operation=operation)
        thing.header.frame_id = "base"
        if operation == CollisionObject.ADD:
            thing.primitives = [SolidPrimitive(type=SolidPrimitive.CYLINDER, dimensions=[self.height, self.diameter / 2])]
            pose = Pose()
            pose.position.z = self.height / 2
            pose.orientation.w = 1.0
            thing.primitive_poses = [pose]
        scene = PlanningScene(is_diff=True)
        scene.world.collision_objects = [thing]
        self.call(ApplyPlanningScene, "/apply_planning_scene", ApplyPlanningScene.Request(scene=scene))

    def act(self, client, goal, seconds, what):
        handle = self.wait(client.send_goal_async(goal), 20, what)
        if not handle.accepted:
            raise RuntimeError(what + " was refused. Use Go to zero first and let other movements finish.")
        self.goals.append(handle)
        try:
            return self.wait(handle.get_result_async(), seconds, what).result
        finally:
            if self.stop.is_set():
                handle.cancel_goal_async()
            self.goals.remove(handle)

    def run(self):
        deadline = time.monotonic() + 5
        while self.joints is None or any(name not in self.joints for name in ARM):
            if time.monotonic() > deadline:
                raise RuntimeError("The arm's position is unknown. Switch the bridge on and use Go to zero first.")
            time.sleep(0.05)
        now = {name: self.joints[name] for name in ARM}
        request = GetPositionFK.Request(fk_link_names=["airbrush_tip"], robot_state=self.state(now))
        request.header.frame_id = "base"
        tip = self.call(GetPositionFK, "/compute_fk", request,
                        missing="MoveIt is not running. Use Start MoveIt first.").pose_stamped[0].pose.position
        x = -(self.diameter / 2 + SPRAY_DISTANCE)

        # Which heights can the tip reach at this distance from the cylinder?
        column, seed = [], now
        for index in range(round(HIGHEST / STEP), -1, -1):
            z = index * STEP
            found = self.solve(x, tip.y, z, seed)
            column.append((z, found))
            seed = found or seed
        reachable = [z for z, found in column if found]
        if not reachable:
            raise RuntimeError(f"The airbrush cannot get {SPRAY_DISTANCE * 1000:.0f} mm in front of a "
                               f"{self.diameter * 1000:.0f} mm cylinder at any height.")
        # The longest unbroken run of reachable points that lies on the cylinder, from the top down.
        path = []
        for z, found in column:
            if z > self.height + 1e-9:
                continue
            if found:
                path.append((z, found))
            elif path:
                break
        if len(path) < 2:
            raise RuntimeError(
                f"The airbrush cannot reach this cylinder. {SPRAY_DISTANCE * 1000:.0f} mm in front of it the tip gets to "
                f"heights from {min(reachable) * 1000:.0f} to {max(reachable) * 1000:.0f} mm above the turntable, "
                f"and the cylinder is {self.height * 1000:.0f} mm high.")
        top, bottom = path[0][0], path[-1][0]
        print(f"Painting from {top * 1000:.0f} mm down to {bottom * 1000:.0f} mm above the turntable.", flush=True)

        # Go to the top of the side while the cylinder is not there yet.
        plan = MotionPlanRequest(group_name="arm", num_planning_attempts=5, allowed_planning_time=5.0,
                                 max_velocity_scaling_factor=1.0, max_acceleration_scaling_factor=1.0)
        plan.goal_constraints = [Constraints(joint_constraints=[
            JointConstraint(joint_name=name, position=value, tolerance_above=0.001, tolerance_below=0.001, weight=1.0)
            for name, value in path[0][1].items()])]
        move = ActionClient(self.node, MoveGroup, "/move_action")
        if not move.wait_for_server(timeout_sec=5):
            raise RuntimeError("MoveIt is not running. Use Start MoveIt first.")
        goal = MoveGroup.Goal(request=plan)
        result = self.act(move, goal, 120, "The move to the start")
        if result.error_code.val != 1:
            raise RuntimeError(f"MoveIt could not move the arm to the start (code {result.error_code.val}). "
                               "Use Go to zero first.")

        # Strokes down and up the side, slow enough for the servos at every point.
        strokes = max(2, math.ceil(math.pi * self.diameter / BAND))
        times, seconds = [0.0], 0.0
        for (_, before), (_, after) in zip(path, path[1:]):
            seconds += max(STEP / STROKE_SPEED, max(abs(after[name] - before[name]) for name in ARM) / JOINT_SPEED)
            times.append(seconds)
        stroke = seconds + TURN_PAUSE
        duration = strokes * stroke
        unpainted = "" if bottom <= STEP else f" The lowest {bottom * 1000:.0f} mm are out of reach and stay unpainted."
        print(f"PAINT_READY Place the cylinder on the centre of the turntable. It will be painted from "
              f"{top * 1000:.0f} mm down to {bottom * 1000:.0f} mm with {strokes} strokes, in about {duration / 60:.1f} minutes."
              + unpainted, flush=True)
        while not self.go.wait(0.1):
            if self.stop.is_set():
                raise Stopped
        self.scene(CollisionObject.ADD)
        self.trigger("turntable_start")

        sweep = FollowJointTrajectory.Goal()
        sweep.trajectory.joint_names = list(ARM)
        for number in range(strokes):
            down = number % 2 == 0
            for index in (range(len(path)) if down else range(len(path) - 1, -1, -1)):
                if number and index == (0 if down else len(path) - 1):
                    continue  # The end of the last stroke: wait there for TURN_PAUSE.
                seconds = number * stroke + (times[index] if down else times[-1] - times[index])
                point = JointTrajectoryPoint(positions=[path[index][1][name] for name in ARM])
                point.time_from_start.sec = int(seconds)
                point.time_from_start.nanosec = int((seconds - int(seconds)) * 1e9)
                sweep.trajectory.points.append(point)
        controller = ActionClient(self.node, FollowJointTrajectory, "/painter_controller/follow_joint_trajectory")
        if not controller.wait_for_server(timeout_sec=5):
            raise RuntimeError("The ESP32 bridge is not running. Switch it on first.")
        result = self.act(controller, sweep, duration * 1.5 + 60, "The painting movement")
        if result.error_code != FollowJointTrajectory.Result.SUCCESSFUL:
            raise RuntimeError("The painting movement stopped: " + (result.error_string or f"code {result.error_code}"))

    def finish(self):
        """Leave the turntable still and the planning scene empty, whatever happened."""
        self.stop.clear()
        for name, action in (("turntable", lambda: self.trigger("turntable_stop", 10)),
                             ("scene", lambda: self.scene(CollisionObject.REMOVE))):
            try:
                action()
            except (RuntimeError, Stopped) as error:
                print(f"Could not tidy up the {name}: {error}", flush=True)


def main():
    try:
        diameter, height = (float(value) / 1000 for value in sys.argv[1:3])
        if not (0.005 <= diameter <= 0.24 and 0.005 <= height <= 0.3):
            raise ValueError
    except ValueError:
        print("PAINT_FAILED Give the diameter (5-240) and the height (5-300) in millimetres.", flush=True)
        return 1
    rclpy.init(args=[])
    job = Job(diameter, height)
    try:
        job.run()
        print("PAINT_DONE The cylinder is painted. Take it off the turntable before using Go to zero.", flush=True)
        return 0
    except Stopped:
        for handle in list(job.goals):
            handle.cancel_goal_async()
        print("PAINT_FAILED Painting was stopped.", flush=True)
        return 2
    except RuntimeError as error:
        print(f"PAINT_FAILED {error}", flush=True)
        return 1
    finally:
        job.finish()
        rclpy.try_shutdown()


if __name__ == "__main__":
    sys.exit(main())
