"""ESP32-S3 motor controller. Joint positions on the serial link are degrees."""

# Increase this release number when distributing an automatic controller update.
FIRMWARE_VERSION = 1

# Change each switch independently after checking positive motion on the machine.
REVERSE_Y35ST26_TURNTABLE = False
REVERSE_MG996R_LEFT_BASE = False
REVERSE_MG996R_RIGHT_BASE = False
REVERSE_MG996R_ELBOW = False
REVERSE_28BYJ_48_WRIST = False

# Leave each zero as None until measured with the linkage uncoupled.
# Measure the pulse at the operator-set launch pose and the pulse change per
# output degree for each positional servo. Include any external gearing.
MG996R_LEFT_BASE_ZERO_US = None
MG996R_RIGHT_BASE_ZERO_US = None
MG996R_ELBOW_ZERO_US = None
MG996R_LEFT_BASE_US_PER_DEGREE = 10.0
MG996R_RIGHT_BASE_US_PER_DEGREE = 10.0
MG996R_ELBOW_US_PER_DEGREE = 10.0
SERVO_PULSE_LIMITS_US = (1000, 2000)

# Output steps per revolution, including gearing and driver step mode.
Y35ST26_TURNTABLE_STEPS_PER_REV = 200
WRIST_28BYJ_48_HALF_STEPS_PER_REV = 4096

# Order shared with the bridge: shoulder, elbow, wrist, table_rotation.
# Shoulder and elbow zero are the rear stops. Negative angles move forward.
# Match the shoulder and elbow travel in painter.urdf. Verify forward travel
# and wrist travel on the machine, including hose clearance.
JOINT_LIMITS_DEG = ((-30, 0), (-30, 0), (-30, 30), (-3600, 3600))
MAX_SPEED_DEG_PER_SECOND = 20.0
MAX_SEGMENT_MS = 100

import sys
from machine import Pin, PWM
from time import sleep_us, ticks_add, ticks_diff, ticks_us


def direction_sign(reverse):
    return -1 if reverse else 1


class PositionalServo:
    def __init__(self, gpio, reverse, zero_us, us_per_degree):
        self.gpio = gpio
        self.sign = direction_sign(reverse)
        self.pwm = None
        self.zero_us = zero_us
        self.us_per_degree = us_per_degree

    def pulse_us(self, degrees):
        if self.zero_us is None:
            raise ValueError("servo_zero_unset_gpio%d" % self.gpio)
        pulse = round(self.zero_us + self.sign * degrees * self.us_per_degree)
        low, high = SERVO_PULSE_LIMITS_US
        if not low <= pulse <= high:
            raise ValueError("servo_pulse_out_of_range")
        return pulse

    def set_angle(self, degrees):
        pulse = self.pulse_us(degrees)
        if self.pwm is None:
            self.pwm = PWM(Pin(self.gpio), freq=50, duty_u16=0)
        self.pwm.duty_ns(pulse * 1000)


class TurntableStepper:
    def __init__(self):
        self.enable = Pin(37, Pin.OUT, value=1)  # A4988 ENABLE is active-low.
        self.step = Pin(36, Pin.OUT, value=0)
        self.direction = Pin(35, Pin.OUT, value=0)
        self.sign = direction_sign(REVERSE_Y35ST26_TURNTABLE)
        self.steps = 0

    def move_to(self, degrees):
        target = round(self.sign * degrees * Y35ST26_TURNTABLE_STEPS_PER_REV / 360)
        if target == self.steps:
            return
        increment = 1 if target > self.steps else -1
        self.direction.value(int(increment > 0))
        self.enable.value(0)
        sleep_us(3)
        while self.steps != target:
            self.step.value(1)
            sleep_us(3)
            self.step.value(0)
            sleep_us(3)
            self.steps += increment


class WristStepper:
    # Half-step sequence for ULN2003 inputs IN1, IN2, IN3, IN4.
    PHASES = ((1, 0, 0, 0), (1, 1, 0, 0), (0, 1, 0, 0), (0, 1, 1, 0),
              (0, 0, 1, 0), (0, 0, 1, 1), (0, 0, 0, 1), (1, 0, 0, 1))

    def __init__(self):
        self.coils = [Pin(gpio, Pin.OUT, value=0) for gpio in (4, 5, 6, 7)]
        self.sign = direction_sign(REVERSE_28BYJ_48_WRIST)
        self.steps = 0

    def move_to(self, degrees):
        target = round(self.sign * degrees * WRIST_28BYJ_48_HALF_STEPS_PER_REV / 360)
        while self.steps != target:
            self.steps += 1 if target > self.steps else -1
            for coil, energized in zip(self.coils, self.PHASES[self.steps % 8]):
                coil.value(energized)
            sleep_us(1000)


class PainterMotors:
    def __init__(self):
        self.mg996r_left_base = PositionalServo(
            10, REVERSE_MG996R_LEFT_BASE, MG996R_LEFT_BASE_ZERO_US, MG996R_LEFT_BASE_US_PER_DEGREE)
        self.mg996r_right_base = PositionalServo(
            11, REVERSE_MG996R_RIGHT_BASE, MG996R_RIGHT_BASE_ZERO_US, MG996R_RIGHT_BASE_US_PER_DEGREE)
        self.mg996r_elbow = PositionalServo(
            12, REVERSE_MG996R_ELBOW, MG996R_ELBOW_ZERO_US, MG996R_ELBOW_US_PER_DEGREE)
        self.y35st26_turntable = TurntableStepper()
        self.wrist_28byj_48 = WristStepper()
        self.position = (0.0, 0.0, 0.0, 0.0)
        self.referenced = False

    def reference_zero(self):
        if self.referenced:
            raise ValueError("already_referenced")
        self.referenced = True

    def check_target(self, target):
        if len(target) != 4:
            raise ValueError("expected_four_joint_angles")
        for angle, (low, high) in zip(target, JOINT_LIMITS_DEG):
            if not low <= angle <= high:
                raise ValueError("joint_angle_out_of_range")
        shoulder, elbow, _, _ = target
        if shoulder != self.position[0]:
            self.mg996r_left_base.pulse_us(shoulder)
            self.mg996r_right_base.pulse_us(shoulder)
        if elbow != self.position[1]:
            self.mg996r_elbow.pulse_us(elbow)

    def move(self, duration_ms, target):
        self.check_target(target)
        if not 1 <= duration_ms <= MAX_SEGMENT_MS:
            raise ValueError("segment_duration_out_of_range")
        start = self.position
        changes = tuple(end - begin for begin, end in zip(start, target))
        if max(abs(change) for change in changes) > MAX_SPEED_DEG_PER_SECOND * duration_ms / 1000 + 0.0001:
            raise ValueError("joint_speed_out_of_range")

        duration_us = duration_ms * 1000
        start_us = ticks_us()
        next_servo_update = start_us
        while True:
            now = ticks_us()
            fraction = min(1.0, ticks_diff(now, start_us) / duration_us)
            shoulder, elbow, wrist, table = (
                angle + change * fraction for angle, change in zip(start, changes))
            if fraction == 1.0 or ticks_diff(now, next_servo_update) >= 0:
                if changes[0]:
                    self.mg996r_left_base.set_angle(shoulder)
                    self.mg996r_right_base.set_angle(shoulder)
                if changes[1]:
                    self.mg996r_elbow.set_angle(elbow)
                next_servo_update = ticks_add(now, 20000)
            self.wrist_28byj_48.move_to(wrist)
            self.y35st26_turntable.move_to(table)
            if fraction == 1.0:
                break
            sleep_us(500)
        self.position = target


def handle_command(motors, command, arguments):
    if command == "VERSION" and not arguments:
        return (FIRMWARE_VERSION,)
    if command == "ZERO" and not arguments:
        motors.reference_zero()
    if not motors.referenced:
        raise ValueError("not_referenced")
    if command in ("STATUS", "ZERO") and not arguments:
        return motors.position
    if command == "CHECK":
        motors.check_target(tuple(map(float, arguments)))
        return motors.position
    if command == "MOVE" and len(arguments) == 5:
        motors.move(int(arguments[0]), tuple(map(float, arguments[1:])))
        return motors.position
    raise ValueError("unknown_command")


def main():
    motors = PainterMotors()
    while True:
        line = sys.stdin.readline().split()
        if len(line) < 3 or line[0] != "@PAINTER":
            continue
        _, request_id, command, *arguments = line
        try:
            position = handle_command(motors, command, arguments)
            print("@PAINTER", request_id, "OK", *position)
        except ValueError as error:
            print("@PAINTER", request_id, "ERR", str(error))


if __name__ == "__main__":
    main()
