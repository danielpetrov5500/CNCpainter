"""Expose MoveIt's painter_controller action over the ESP32 USB serial link."""

import math
from queue import Empty, Full, Queue
import secrets
import threading
import time

import rclpy
from control_msgs.action import FollowJointTrajectory
from rclpy.action import ActionServer, CancelResponse, GoalResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rcl_interfaces.msg import ParameterType, SetParametersResult
from rcl_interfaces.srv import SetParameters
from sensor_msgs.msg import JointState
from std_msgs.msg import String
from std_srvs.srv import Trigger
from trajectory_msgs.msg import JointTrajectoryPoint

# What the ESP32 is told. Its wrist value is the airbrush's angle to the table and
# stays where it is: the ESP32 turns the wrist motor against the arm by itself.
JOINTS = ("shoulder", "elbow", "wrist", "table_rotation")
# What MoveIt plans and is shown. The model levels its airbrush from these.
PLANNED = ("shoulder", "elbow", "table_rotation")
SEGMENT_MS = 80
MAX_SPEED_DEG_PER_SECOND = 20.0  # Match the firmware.
START_TOLERANCE_RAD = 0.01
RETURN_DEG_PER_SECOND = 18.0  # Same pace as MoveIt: 90 degrees in 5 seconds.
SERVO_SETTLE_SECONDS = 1.5  # Time for the servos to reach zero from an unknown pose.
SETTLED_RAD = 0.002
TURNTABLE_RPM = 3  # Positive is clockwise.
TURNTABLE_REPEAT_SECONDS = 2.0  # The ESP32 stops the turntable after 5 s without a repeat.
SETTLE_TIMEOUT_SECONDS = 4.0
# Commands that do no harm when the ESP32 gets them twice, so a lost reply is asked for again.
REPEATABLE = ("STATUS", "CHECK", "MOVE", "SPIN")


class MotorProtocol:
    reply_timeout = 0.5

    def __init__(self, reference_pose):
        self.reference_pose = tuple(reference_pose)
        # One request at a time, so the turntable can be commanded during an arm move.
        self.exchange = threading.Lock()

    def relative_degrees(self, model_pose):
        return tuple(round(math.degrees(angle - zero), 9)
                     for angle, zero in zip(model_pose, self.reference_pose))

    def request(self, command, *arguments):
        with self.exchange:
            try:
                return self.exchange_frames(command, *arguments)
            except TimeoutError:
                if command not in REPEATABLE:
                    raise
                return self.exchange_frames(command, *arguments)

    def exchange_frames(self, command, *arguments):
        request_id = secrets.token_hex(4)
        frame = " ".join(("@PAINTER", request_id, command, *map(str, arguments)))
        self.send_frame(frame)
        deadline = time.monotonic() + self.reply_timeout
        while (remaining := deadline - time.monotonic()) > 0 and (reply := self.read_frame(remaining)):
            fields = reply.split()
            if fields[:2] != ["@PAINTER", request_id]:
                continue
            if fields[2:] == ["ERR", "not_referenced"]:
                raise Unreferenced("ESP32 lost its position reference")
            if len(fields) >= 4 and fields[2] == "ERR":
                raise MotorCommandRejected(" ".join(fields[3:]))
            if len(fields) == 7 and fields[2] == "OK":
                degrees = tuple(map(float, fields[3:]))
                if all(math.isfinite(value) for value in degrees):
                    return tuple(zero + math.radians(delta) for zero, delta in zip(self.reference_pose, degrees))
            raise RuntimeError("ESP32 response: " + " ".join(fields[2:]))
        raise TimeoutError("No reply from ESP32")


class SerialMotors(MotorProtocol):
    def __init__(self, port, reference_pose):
        super().__init__(reference_pose)
        try:
            import serial
        except ImportError as error:
            raise RuntimeError("Install pyserial in the painter's Pixi environment") from error

        # The USB-UART adapter uses DTR and RTS for automatic reset and boot.
        self.connection = serial.Serial(port=None, baudrate=115200, timeout=0.5, write_timeout=0.5)
        self.connection.dtr = False
        self.connection.rts = False
        self.connection.port = port
        self.connection.open()
        self.connection.reset_input_buffer()

    def send_frame(self, frame):
        self.connection.write((frame + "\n").encode("ascii"))

    def read_frame(self, timeout):
        return self.connection.readline().decode("ascii", errors="replace")

    def close(self):
        self.connection.close()


class MicroRosMotors(MotorProtocol):
    reply_timeout = 1.5

    def __init__(self, node, reference_pose, callback_group):
        super().__init__(reference_pose)
        self.node = node
        self.replies = Queue(maxsize=8)
        self.publisher = node.create_publisher(String, "/painter_esp32_motor/request", 1)
        self.subscription = node.create_subscription(
            String, "/painter_esp32_motor/reply", self.on_reply, 1, callback_group=callback_group)

    def on_reply(self, message):
        try:
            self.replies.put_nowait(message.data)
        except Full:
            pass

    def send_frame(self, frame):
        deadline = time.monotonic() + 2.0
        while (self.node.count_subscribers("/painter_esp32_motor/request") == 0
               or self.node.count_publishers("/painter_esp32_motor/reply") == 0):
            if time.monotonic() >= deadline:
                raise TimeoutError("ESP32 micro-ROS topics are missing. Check the USB port, Agent and ESP32 firmware.")
            time.sleep(0.02)
        self.publisher.publish(String(data=frame))

    def read_frame(self, timeout):
        try:
            return self.replies.get(timeout=timeout)
        except Empty:
            return ""

    def close(self):
        # The topics stay: destroying them while another thread waits on them stops the whole bridge.
        pass


class Unreferenced(RuntimeError):
    pass


class MotorCommandRejected(RuntimeError):
    pass


class InvalidTrajectory(ValueError):
    pass


def motor_error_message(error):
    code = str(error)
    if code == "restart_esp32_before_pulse_test":
        return "Restart the ESP32 before a pulse test. The servos are being driven since the arm went to zero."
    if code == "invalid_pulse_test":
        return "Use 0–10000 µs and 20–200 ms for a pulse test."
    if code == "unknown_command":
        return "This ESP32 firmware is too old for this launcher. Flash the current firmware."
    if code == "joint_angle_out_of_range":
        return "The plan leaves the joint range the ESP32 firmware allows. Nothing was moved."
    if code == "invalid_wrist_command":
        return "The ESP32 firmware accepts wrist corrections of up to 90 degrees at a time."
    if code == "invalid_turntable_speed":
        return "The ESP32 firmware rejected the turntable speed."
    if code == "turntable_pins_not_enabled":
        return "Turntable pins are disabled in this ESP32 firmware build."
    return code


def trajectory_waypoints(trajectory, current):
    """Fill omitted joints from the current pose and validate time and speed."""
    names = list(trajectory.joint_names)
    if not names or len(set(names)) != len(names) or any(name not in PLANNED for name in names):
        raise InvalidTrajectory("Use unique painter joint names. The wrist is levelled by the ESP32 and cannot be planned.")
    if not trajectory.points:
        raise InvalidTrajectory("Trajectory contains no points")
    indices = [JOINTS.index(name) for name in names]
    previous_ms = 0
    previous_ns = 0
    previous = current
    for index, point in enumerate(trajectory.points):
        time_ns = point.time_from_start.sec * 1_000_000_000 + point.time_from_start.nanosec
        if len(point.positions) != len(names) or not all(map(math.isfinite, point.positions)):
            raise InvalidTrajectory("Each point needs one finite position per joint")
        target = list(current)
        for joint, position in zip(indices, point.positions):
            target[joint] = position
        if index == 0 and time_ns == 0:
            if max(abs(end - start) for start, end in zip(current, target)) > START_TOLERANCE_RAD:
                raise InvalidTrajectory("The first point differs from the current pose. Replan from it.")
            continue
        if time_ns == previous_ns and max(abs(end - start) for start, end in zip(previous, target)) <= 1e-9:
            continue
        if time_ns <= previous_ns:
            raise InvalidTrajectory("Waypoint times must increase when the position changes")
        # MoveIt can sample two valid waypoints less than a millisecond apart.
        time_ms = max(round(time_ns / 1_000_000), previous_ms + 1)
        duration = time_ms - previous_ms
        max_change_deg = max(abs(math.degrees(end - start)) for start, end in zip(previous, target))
        if max_change_deg > MAX_SPEED_DEG_PER_SECOND * duration / 1000 + 0.0001:
            raise InvalidTrajectory("Waypoint exceeds the firmware speed limit")
        yield duration, tuple(target)
        previous_ms, previous_ns, previous = time_ms, time_ns, target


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
        self.transport = self.declare_parameter("transport", "microros").value
        if self.transport not in ("microros", "serial"):
            raise ValueError("Set transport to microros or serial")
        if self.transport == "serial" and not self.port:
            raise ValueError("Set serial_port to the ESP32 MicroPython console port")
        self.reference_pose = self.declare_parameter("reference_pose", [0.0] * len(JOINTS)).value
        if len(self.reference_pose) != len(JOINTS) or not all(map(math.isfinite, self.reference_pose)):
            raise ValueError("reference_pose needs four finite joint angles in radians")
        self.motors = None
        self.position = None
        self.operation = threading.Lock()
        self.callbacks = ReentrantCallbackGroup()
        self.joint_states = self.create_publisher(JointState, "/joint_states", 10)
        self.create_timer(0.05, self.publish_joint_states)
        self.create_service(
            Trigger, "~/reference_zero", self.go_to_zero, callback_group=self.callbacks)
        self.turntable_on = False
        self.turntable_repeat = threading.Lock()
        self.create_service(
            Trigger, "~/turntable_start", lambda _, response: self.spin_turntable(response, True),
            callback_group=self.callbacks)
        self.create_service(
            Trigger, "~/turntable_stop", lambda _, response: self.spin_turntable(response, False),
            callback_group=self.callbacks)
        self.create_timer(TURNTABLE_REPEAT_SECONDS, self.keep_turntable_spinning, callback_group=self.callbacks)
        if self.transport == "microros":
            self.create_service(
                SetParameters, "~/servo_pulse", self.servo_pulse, callback_group=self.callbacks)
            self.create_service(
                SetParameters, "~/wrist_trim", self.wrist_trim, callback_group=self.callbacks)
        self.action = ActionServer(
            self, FollowJointTrajectory, "/painter_controller/follow_joint_trajectory",
            execute_callback=self.execute, goal_callback=self.accept_goal,
            cancel_callback=lambda _: CancelResponse.ACCEPT, callback_group=self.callbacks)

    def connect_motors(self):
        if self.transport == "microros":
            return MicroRosMotors(self, self.reference_pose, self.callbacks)
        return SerialMotors(self.port, self.reference_pose)

    def servo_pulse(self, request, response):
        """Briefly drive one servo at a chosen pulse width, then release it."""
        result = SetParametersResult()
        response.results = [result]
        value = request.parameters[0].value if len(request.parameters) == 1 else None
        if (value is None or request.parameters[0].name != "pulse"
                or value.type != ParameterType.PARAMETER_STRING_ARRAY or len(value.string_array_value) != 3):
            result.reason = "Expected servo index, pulse in microseconds and duration in milliseconds"
            return response
        if not self.operation.acquire(blocking=False):
            result.reason = "A trajectory or reference operation is active"
            return response
        try:
            if self.motors is None:
                self.motors = self.connect_motors()
            # The firmware forgets the pose because the joint may move.
            self.position = None
            self.motors.request("PULSE", *value.string_array_value)
            result.successful = True
            result.reason = "Pulse sent and servo released"
        except MotorCommandRejected as error:
            result.reason = motor_error_message(error)
        except (OSError, RuntimeError, ValueError) as error:
            self.disconnect()
            result.reason = str(error)
        finally:
            self.operation.release()
        return response

    def wrist_trim(self, request, response):
        """The Level wrist window: turn the wrist a few degrees, confirm that the
        airbrush is level so the ESP32 keeps it through a power cut, or reverse the
        way the wrist works against the arm. Works in any arm position."""
        result = SetParametersResult()
        response.results = [result]
        value = request.parameters[0].value if len(request.parameters) == 1 else None
        if (value is None or request.parameters[0].name != "trim"
                or value.type != ParameterType.PARAMETER_STRING_ARRAY or len(value.string_array_value) != 1):
            result.reason = "Expected degrees, confirm or reverse"
            return response
        word = value.string_array_value[0]
        try:
            if self.motors is None:
                self.motors = self.connect_motors()
            if word == "confirm":
                self.motors.request("LEVEL")
                result.reason = "Level saved. The wrist returns to it after the next power-up."
            elif word == "reverse":
                self.motors.request("REVERSE")
                result.reason = "The wrist now turns the other way when the arm moves."
            else:
                degrees = float(word)
                self.motors.request("TRIM", degrees)
                result.reason = f"Wrist turned {degrees:+g} degrees"
            result.successful = True
        except MotorCommandRejected as error:
            result.reason = motor_error_message(error)
        except ValueError:
            result.reason = "Expected degrees, confirm or reverse"
        except (OSError, RuntimeError) as error:
            result.reason = str(error)
        self.get_logger().info("Wrist: " + result.reason)
        return response

    def spin_turntable(self, response, start):
        """Spin the turntable clockwise at a fixed speed, or stop it. It runs apart from the arm."""
        try:
            if self.motors is None:
                self.motors = self.connect_motors()
            self.turntable_on = False
            self.motors.request("SPIN", TURNTABLE_RPM if start else 0)
            self.turntable_on = start
            response.success = True
            response.message = f"Turntable turning clockwise at {TURNTABLE_RPM} RPM" if start else "Turntable stopped"
            self.get_logger().info(response.message)
        except MotorCommandRejected as error:
            response.message = motor_error_message(error)
        except (OSError, RuntimeError, ValueError) as error:
            response.message = str(error)
        return response

    def keep_turntable_spinning(self):
        motors = self.motors
        # Never more than one repeat waiting, so the repeats cannot use up the worker threads.
        if self.turntable_on and motors is not None and self.turntable_repeat.acquire(blocking=False):
            try:
                motors.request("SPIN", TURNTABLE_RPM)
            except (OSError, RuntimeError, ValueError) as error:
                self.turntable_on = False
                self.get_logger().warning(f"Turntable stopped: {error}")
            finally:
                self.turntable_repeat.release()

    def disconnect(self):
        self.position = None
        self.turntable_on = False
        if self.motors is not None and self.transport == "serial":
            self.motors.close()
            self.motors = None

    def go_to_zero(self, request, response):
        """Drive the arm to the zero position built into the firmware."""
        if not self.operation.acquire(blocking=False):
            response.message = "A trajectory or another operation is active"
            return response
        try:
            if self.motors is None:
                self.motors = self.connect_motors()
            try:
                start = self.motors.request("STATUS")
            except Unreferenced:
                # The pose is unknown after a restart, so the servos run to zero at their own speed.
                self.position = self.motors.request("HOME")
                time.sleep(SERVO_SETTLE_SECONDS)
                response.message = "The arm is at its zero position"
            else:
                self.position = start
                zero = (*self.reference_pose[:3], start[3])
                change = max(abs(math.degrees(end - begin)) for begin, end in zip(start, zero))
                duration_ms = math.ceil(change / RETURN_DEG_PER_SECOND * 1000)
                self.follow(segments(start, zero, duration_ms))
                self.settle(zero)
                response.message = "The arm returned to its zero position"
            response.success = True
        except MotorCommandRejected as error:
            response.message = motor_error_message(error)
        except (OSError, RuntimeError, ValueError) as error:
            self.disconnect()
            response.message = str(error)
        finally:
            self.operation.release()
        return response

    def follow(self, parts, should_stop=lambda: False, report=None):
        """Send a path as timed pieces. The ESP32 replies at once and moves on its
        own clock, so each piece is sent when the previous one is due to end."""
        due = time.monotonic()
        for duration, pose in parts:
            if should_stop():
                return False
            self.position = self.motors.request("MOVE", duration, *self.motors.relative_degrees(pose))
            if report is not None:
                report(pose)
            due += duration / 1000
            time.sleep(max(0.0, due - time.monotonic()))
        return True

    def settle(self, target):
        """Wait until the arm, which trails the commanded path a little, has arrived."""
        deadline = time.monotonic() + SETTLE_TIMEOUT_SECONDS
        while True:
            self.position = self.motors.request("STATUS")
            if (max(abs(end - now) for now, end in zip(self.position, target)) <= SETTLED_RAD
                    or time.monotonic() >= deadline):
                return
            time.sleep(0.05)

    def publish_joint_states(self):
        position = self.position
        if position is not None:
            message = JointState()
            message.header.stamp = self.get_clock().now().to_msg()
            message.name = list(PLANNED)
            message.position = [position[JOINTS.index(name)] for name in PLANNED]
            self.joint_states.publish(message)

    def accept_goal(self, goal):
        if not self.operation.acquire(blocking=False):
            return GoalResponse.REJECT
        if self.position is None:
            self.get_logger().warning("Use Go to zero before executing a trajectory")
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
            # The ESP32 limits each joint by itself, so the lowest and the highest angle of
            # every joint cover the whole path. Asking about each waypoint made the arm
            # wait several seconds before it started.
            poses = [target for _, target in waypoints]
            for target in {tuple(map(min, zip(*poses))), tuple(map(max, zip(*poses)))} if poses else ():
                try:
                    self.motors.request("CHECK", *self.motors.relative_degrees(target))
                except MotorCommandRejected as error:
                    raise InvalidTrajectory(motor_error_message(error)) from error
            def report(commanded):
                feedback = FollowJointTrajectory.Feedback()
                feedback.header.stamp = self.get_clock().now().to_msg()
                feedback.joint_names = list(trajectory.joint_names)
                indices = [JOINTS.index(name) for name in feedback.joint_names]
                feedback.desired = JointTrajectoryPoint(positions=[commanded[i] for i in indices])
                feedback.actual = JointTrajectoryPoint(positions=[self.position[i] for i in indices])
                feedback.error = JointTrajectoryPoint(
                    positions=[commanded[i] - self.position[i] for i in indices])
                goal_handle.publish_feedback(feedback)

            def path():
                begin = start
                for duration, target in waypoints:
                    yield from segments(begin, target, duration)
                    begin = target

            if self.follow(path(), lambda: goal_handle.is_cancel_requested, report) and waypoints:
                self.settle(waypoints[-1][1])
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
    # A trajectory, a button and the turntable repeat can each hold a thread while they
    # wait for the ESP32, and its reply needs a free thread to be delivered.
    executor = MultiThreadedExecutor(num_threads=8)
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
