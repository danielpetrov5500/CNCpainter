"""Expose MoveIt's painter_controller action over the ESP32 USB serial link."""

import math
import secrets
import threading
import time

import rclpy
from control_msgs.action import FollowJointTrajectory
from rclpy.action import ActionServer, CancelResponse, GoalResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from sensor_msgs.msg import JointState
from std_srvs.srv import Trigger
from trajectory_msgs.msg import JointTrajectoryPoint

JOINTS = ("shoulder", "elbow", "wrist", "table_rotation")
SEGMENT_MS = 80
MAX_SPEED_DEG_PER_SECOND = 20.0  # Match the firmware.
START_TOLERANCE_RAD = 0.01


class SerialMotors:
    def __init__(self, port):
        try:
            import serial
        except ImportError as error:
            raise RuntimeError("Install pyserial in the painter's Pixi environment") from error

        self.connection = serial.Serial(port, baudrate=115200, timeout=0.5, write_timeout=0.5)
        self.connection.reset_input_buffer()

    def request(self, command, *arguments):
        request_id = secrets.token_hex(4)
        frame = " ".join(("@PAINTER", request_id, command, *map(str, arguments)))
        self.connection.write((frame + "\n").encode("ascii"))
        deadline = time.monotonic() + 0.5
        while time.monotonic() < deadline and (reply := self.connection.readline()):
            fields = reply.decode("ascii", errors="replace").split()
            if fields[:2] != ["@PAINTER", request_id]:
                continue
            if fields[2:] == ["ERR", "not_referenced"]:
                raise Unreferenced("ESP32 lost its position reference")
            if len(fields) >= 4 and fields[2] == "ERR":
                raise MotorCommandRejected(" ".join(fields[3:]))
            if len(fields) == 7 and fields[2] == "OK":
                degrees = tuple(map(float, fields[3:]))
                if all(math.isfinite(value) for value in degrees):
                    return tuple(map(math.radians, degrees))
            raise RuntimeError("ESP32 response: " + " ".join(fields[2:]))
        raise TimeoutError("No reply from ESP32")

    def close(self):
        self.connection.close()


class Unreferenced(RuntimeError):
    pass


class MotorCommandRejected(RuntimeError):
    pass


class InvalidTrajectory(ValueError):
    pass


def trajectory_waypoints(trajectory, current):
    """Fill omitted joints from the current pose and validate time and speed."""
    names = list(trajectory.joint_names)
    if not names or len(set(names)) != len(names) or any(name not in JOINTS for name in names):
        raise InvalidTrajectory("Use unique painter joint names")
    if not trajectory.points:
        raise InvalidTrajectory("Trajectory contains no points")
    indices = [JOINTS.index(name) for name in names]
    previous_ms = 0
    previous = current
    for index, point in enumerate(trajectory.points):
        seconds = point.time_from_start.sec + point.time_from_start.nanosec / 1e9
        time_ms = round(seconds * 1000)
        if len(point.positions) != len(names) or not all(map(math.isfinite, point.positions)):
            raise InvalidTrajectory("Each point needs one finite position per joint")
        target = list(current)
        for joint, position in zip(indices, point.positions):
            target[joint] = position
        if index == 0 and seconds == 0:
            if max(abs(end - start) for start, end in zip(current, target)) > START_TOLERANCE_RAD:
                raise InvalidTrajectory("The first point differs from the current pose. Replan from it.")
            continue
        duration = time_ms - previous_ms
        if duration < 1:
            raise InvalidTrajectory("Waypoint times must increase by at least one millisecond")
        max_change_deg = max(abs(math.degrees(end - start)) for start, end in zip(previous, target))
        if max_change_deg > MAX_SPEED_DEG_PER_SECOND * duration / 1000 + 0.0001:
            raise InvalidTrajectory("Waypoint exceeds the firmware speed limit")
        yield duration, tuple(target)
        previous_ms, previous = time_ms, target


def segments(start, end, duration_ms):
    elapsed = 0
    while elapsed < duration_ms:
        next_time = min(duration_ms, elapsed + SEGMENT_MS)
        fraction = next_time / duration_ms
        target = tuple(begin + (finish - begin) * fraction for begin, finish in zip(start, end))
        yield next_time - elapsed, target
        elapsed = next_time


class PainterBridge(Node):
    def __init__(self):
        super().__init__("painter_esp32_bridge")
        self.declare_parameter("serial_port", "")
        self.port = self.get_parameter("serial_port").value
        if not self.port:
            raise ValueError("Set serial_port to the ESP32 MicroPython console port")
        self.motors = None
        self.position = None
        self.operation = threading.Lock()
        self.callbacks = ReentrantCallbackGroup()
        self.joint_states = self.create_publisher(JointState, "/joint_states", 10)
        self.create_timer(0.05, self.publish_joint_states)
        self.create_service(
            Trigger, "~/reference_zero", self.reference_zero, callback_group=self.callbacks)
        self.action = ActionServer(
            self, FollowJointTrajectory, "/painter_controller/follow_joint_trajectory",
            execute_callback=self.execute, goal_callback=self.accept_goal,
            cancel_callback=lambda _: CancelResponse.ACCEPT, callback_group=self.callbacks)

    def disconnect(self):
        self.position = None
        if self.motors is not None:
            self.motors.close()
            self.motors = None

    def reference_zero(self, request, response):
        if not self.operation.acquire(blocking=False):
            response.message = "A trajectory or reference operation is active"
            return response
        try:
            if self.motors is None:
                self.motors = SerialMotors(self.port)
            try:
                self.position = self.motors.request("STATUS")
                response.message = "Resumed the ESP32's existing joint reference"
            except Unreferenced:
                self.position = self.motors.request("ZERO")
                response.message = "Started servo PWM at the calibrated zero pose"
            response.success = True
        except (OSError, RuntimeError, ValueError) as error:
            self.disconnect()
            response.message = str(error)
        finally:
            self.operation.release()
        return response

    def publish_joint_states(self):
        position = self.position
        if position is not None:
            message = JointState()
            message.header.stamp = self.get_clock().now().to_msg()
            message.name = list(JOINTS)
            message.position = list(position)
            self.joint_states.publish(message)

    def accept_goal(self, goal):
        if not self.operation.acquire(blocking=False):
            return GoalResponse.REJECT
        if self.position is None:
            self.get_logger().warning("Reference the ESP32 before executing a trajectory")
            self.operation.release()
            return GoalResponse.REJECT
        return GoalResponse.ACCEPT

    def execute(self, goal_handle):
        result = FollowJointTrajectory.Result()
        trajectory = goal_handle.request.trajectory
        try:
            # MoveIt's controller sends immediate trajectories.
            stamp = trajectory.header.stamp
            if stamp.sec or stamp.nanosec:
                raise InvalidTrajectory("Use a zero header timestamp for immediate execution")
            start = self.motors.request("STATUS")
            self.position = start
            waypoints = list(trajectory_waypoints(trajectory, start))
            for _, target in waypoints:
                if goal_handle.is_cancel_requested:
                    goal_handle.canceled()
                    return result
                try:
                    self.motors.request("CHECK", *map(math.degrees, target))
                except MotorCommandRejected as error:
                    raise InvalidTrajectory(str(error)) from error
            for duration, target in waypoints:
                for segment_ms, commanded in segments(start, target, duration):
                    if goal_handle.is_cancel_requested:
                        goal_handle.canceled()
                        return result
                    self.position = self.motors.request("MOVE", segment_ms, *map(math.degrees, commanded))
                    feedback = FollowJointTrajectory.Feedback()
                    feedback.header.stamp = self.get_clock().now().to_msg()
                    feedback.joint_names = list(trajectory.joint_names)
                    indices = [JOINTS.index(name) for name in feedback.joint_names]
                    feedback.desired = JointTrajectoryPoint(positions=[commanded[i] for i in indices])
                    feedback.actual = JointTrajectoryPoint(positions=[self.position[i] for i in indices])
                    feedback.error = JointTrajectoryPoint(
                        positions=[commanded[i] - self.position[i] for i in indices])
                    goal_handle.publish_feedback(feedback)
                start = target
            if goal_handle.is_cancel_requested:
                goal_handle.canceled()
            else:
                goal_handle.succeed()
        except InvalidTrajectory as error:
            result.error_code = FollowJointTrajectory.Result.INVALID_GOAL
            result.error_string = str(error)
            goal_handle.abort()
        except (OSError, RuntimeError, ValueError) as error:
            self.disconnect()
            result.error_code = FollowJointTrajectory.Result.PATH_TOLERANCE_VIOLATED
            result.error_string = str(error)
            goal_handle.abort()
        finally:
            self.operation.release()
        return result


def main():
    rclpy.init()
    executor = MultiThreadedExecutor(num_threads=2)
    node = None
    try:
        node = PainterBridge()
        executor.add_node(node)
        executor.spin()
    except KeyboardInterrupt:
        pass
    finally:
        executor.shutdown()
        if node is not None:
            node.disconnect()
            node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
