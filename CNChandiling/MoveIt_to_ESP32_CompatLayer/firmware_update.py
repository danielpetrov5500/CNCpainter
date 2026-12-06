"""Update a CNCpainter controller through its MicroPython USB console."""

import ast
import binascii
import math
from pathlib import Path
import secrets
import time


FIRMWARE = Path(__file__).resolve().parents[1] / "ESP32_controller" / "main.py"
MAIN = "/main.py"
BACKUP = "/main.py.painter-backup"
STAGED = "/main.py.painter-new"
RAW_PROMPT = b"raw REPL; CTRL-B to exit\r\n>"
MP_PROMPT = b">>> "
LEGACY = 0


def firmware_source(source):
    """Read the identity, version and calibration without executing board code."""
    nodes = ast.parse(source).body
    classes = {node.name for node in nodes if isinstance(node, ast.ClassDef)}
    functions = {node.name for node in nodes if isinstance(node, ast.FunctionDef)}
    if "PainterMotors" not in classes or not {"handle_command", "main"} <= functions:
        raise RuntimeError("The ESP32 main.py is not recognized as CNCpainter firmware")
    settings = {}
    for node in nodes:
        if isinstance(node, ast.Assign) and len(node.targets) == 1 and isinstance(node.targets[0], ast.Name):
            settings[node.targets[0].id] = node
    version = ast.literal_eval(settings["FIRMWARE_VERSION"].value) if "FIRMWARE_VERSION" in settings else LEGACY
    if type(version) is not int or version < LEGACY:
        raise RuntimeError("Invalid CNCpainter firmware version")
    return version, settings


def servo_calibration(arguments):
    """Translate the three launcher rows into firmware settings."""
    servos = ("MG996R_LEFT_BASE", "MG996R_RIGHT_BASE", "MG996R_ELBOW")
    if len(arguments) != 3 * len(servos):
        raise ValueError("Provide a zero pulse, direction and scale for each of the three servos")
    settings = {}
    for index, servo in enumerate(servos):
        zero, reverse, scale = arguments[3 * index:3 * index + 3]
        if reverse not in ("0", "1"):
            raise ValueError(f"Invalid servo direction for GPIO{index + 10}")
        settings[f"{servo}_ZERO_US"] = int(zero)
        settings[f"REVERSE_{servo}"] = reverse == "1"
        settings[f"{servo}_US_PER_DEGREE"] = float(scale)
    return settings


def calibrated_source(new_source, installed_source, overrides=None):
    _, local = firmware_source(new_source)
    _, installed = firmware_source(installed_source)
    overrides = overrides or {}
    if overrides.keys() - local.keys():
        raise RuntimeError("The installed controller does not support these servo calibration settings")
    if overrides:
        limits = installed.get("SERVO_PULSE_LIMITS_US", local["SERVO_PULSE_LIMITS_US"])
        low, high = ast.literal_eval(limits.value)
        for gpio, servo in enumerate(("MG996R_LEFT_BASE", "MG996R_RIGHT_BASE", "MG996R_ELBOW"), 10):
            if not low <= overrides[f"{servo}_ZERO_US"] <= high:
                raise ValueError(f"GPIO{gpio} zero pulse must be within the controller limits ({low}–{high} µs)")
    lines = new_source.splitlines(keepends=True)
    names = local.keys() & (installed.keys() | overrides.keys())
    for name in sorted(names, key=lambda key: local[key].lineno, reverse=True):
        if not (name.startswith("REVERSE_") or name.endswith((
            "_ZERO_US", "_US_PER_DEGREE", "_STEPS_PER_REV",
        )) or name == "SERVO_PULSE_LIMITS_US"):
            continue
        value = overrides[name] if name in overrides else ast.literal_eval(installed[name].value)
        if value is None:
            continue
        if name.startswith("REVERSE_"):
            valid = type(value) is bool
        elif name == "SERVO_PULSE_LIMITS_US":
            valid = (isinstance(value, (tuple, list)) and len(value) == 2
                     and all(type(bound) is int for bound in value) and value[0] < value[1])
        else:
            valid = type(value) in (int, float) and math.isfinite(value) and value > 0
        if not valid:
            raise RuntimeError(f"Invalid saved calibration for {name}")
        assignment = local[name]
        if ast.literal_eval(assignment.value) == value:
            continue
        newline = "\r\n" if lines[assignment.lineno - 1].endswith("\r\n") else "\n"
        lines[assignment.lineno - 1:assignment.end_lineno] = [f"{name} = {value!r}{newline}"]
    result = "".join(lines)
    compile(result, MAIN, "exec")
    return result.encode("utf-8")


def probe_version(connection, timeout):
    """Return a version only for a matching CNCpainter response."""
    deadline = time.monotonic() + timeout
    idle_prompt = False
    while time.monotonic() < deadline:
        token = secrets.token_hex(4).encode("ascii")
        connection.write(b"@PAINTER " + token + b" VERSION\n")
        retry_at = min(deadline, time.monotonic() + 0.5)
        while time.monotonic() < retry_at:
            line = connection.readline()
            idle_prompt = idle_prompt or line.endswith(MP_PROMPT)
            fields = line.split()
            if fields[:2] != [b"@PAINTER", token]:
                continue
            if len(fields) == 4 and fields[2] == b"OK" and fields[3].isdigit():
                return int(fields[3]), False
            if fields[2:] in ([b"ERR", b"not_referenced"], [b"ERR", b"unknown_command"]):
                return LEGACY, False
            raise RuntimeError("Unexpected ESP32 firmware version response")
    return None, idle_prompt


class MicroPythonConsole:
    def __init__(self, connection):
        self.connection = connection

    def read_until(self, marker, timeout=5.0):
        received = bytearray()
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            received.extend(self.connection.read(max(1, self.connection.in_waiting)))
            if received.endswith(marker):
                return bytes(received[:-len(marker)])
        raise RuntimeError("Timed out communicating with the MicroPython console")

    def enter(self):
        self.connection.write(b"\r\x03\x03")
        time.sleep(0.1)
        self.connection.reset_input_buffer()
        self.connection.write(b"\r\x01")
        self.read_until(RAW_PROMPT)

    def execute(self, source):
        command = source.encode("ascii")
        for offset in range(0, len(command), 128):
            self.connection.write(command[offset:offset + 128])
            time.sleep(0.01)
        self.connection.write(b"\x04")
        result = self.read_until(b"\x04>")
        output, separator, error = result.partition(b"\x04")
        if not output.startswith(b"OK") or not separator or error:
            raise RuntimeError("ESP32 update command failed: " + error.decode("ascii", "replace").strip())
        return output[2:]

    def read_file(self, path):
        size = int(self.execute(
            f"import os, binascii\n"
            f"if {path[1:]!r} in os.listdir('/'):\n"
            f" print(os.stat({path!r})[6])\n"
            "else:\n"
            " print(-1)\n"
        ))
        if size == -1:
            return None
        if not 0 <= size <= 65536:
            raise RuntimeError(f"Unexpected ESP32 firmware file size for {path}")

        # The ESP32 USB console can drop the start of a long reply.
        block_size = 48
        data = bytearray()
        for offset in range(0, size, block_size):
            count = min(block_size, size - offset)
            encoded = self.execute(
                f"with open({path!r}, 'rb') as f:\n"
                f" f.seek({offset})\n"
                f" print(binascii.hexlify(f.read({count})).decode())\n"
            ).strip()
            try:
                block = binascii.unhexlify(encoded)
                if len(block) != count:
                    raise ValueError("ESP32 file block size mismatch")
            except ValueError as error:
                raise RuntimeError(f"Could not read {path} intact from the ESP32 at byte {offset}") from error
            data.extend(block)
        return bytes(data)

    def install(self, content, has_main):
        self.execute(f"with open({STAGED!r}, 'wb') as f:\n pass\n")
        for offset in range(0, len(content), 256):
            block = binascii.hexlify(content[offset:offset + 256])
            self.execute(
                f"with open({STAGED!r}, 'ab') as f:\n"
                f" f.write(binascii.unhexlify({block!r}))\n"
            )
        if self.read_file(STAGED) != content:
            raise RuntimeError("Staged ESP32 firmware failed verification")
        self.execute(
            f"with open({STAGED!r}) as f:\n"
            f" compile(f.read(), {MAIN!r}, 'exec')\n"
            f"if {has_main!r}:\n"
            f" if {BACKUP[1:]!r} in os.listdir('/'):\n"
            f"  os.remove({BACKUP!r})\n"
            f" os.rename({MAIN!r}, {BACKUP!r})\n"
            "try:\n"
            f" os.rename({STAGED!r}, {MAIN!r})\n"
            "except OSError:\n"
            f" os.rename({BACKUP!r}, {MAIN!r})\n"
            " raise\n"
        )

    def exit(self, restart):
        self.connection.write(b"\x02")
        self.read_until(MP_PROMPT)
        if restart:
            # A soft reset from the friendly REPL runs main.py.
            self.connection.write(b"\x04")


def ensure_on_connection(connection, source, calibration=None):
    version, _ = firmware_source(source)
    if version == LEGACY:
        raise RuntimeError("The bundled CNCpainter firmware needs a release version")
    running, idle_prompt = probe_version(connection, timeout=2.0)
    if running is not None and running >= version and calibration is None:
        print(f"ESP32 is running CNCpainter firmware {running}.", flush=True)
        return
    if running is None and not idle_prompt:
        raise RuntimeError("No CNCpainter firmware response. Check the selected COM port and close serial terminals.")

    console = MicroPythonConsole(connection)
    restart = running is not None
    installed = False
    expected = version
    console.enter()
    try:
        if console.execute("import sys; print(sys.platform)").strip() != b"esp32":
            raise RuntimeError("The selected MicroPython board is not an ESP32")
        current = console.read_file(MAIN)
        previous = current if current is not None else console.read_file(BACKUP)
        if previous is None:
            raise RuntimeError("No existing CNCpainter firmware found on the ESP32")
        previous_source = previous.decode("utf-8")
        previous_version, _ = firmware_source(previous_source)
        expected = max(previous_version, version)
        if current is None or previous_version < version or calibration is not None:
            bundled_is_newer = previous_version < version
            base = source if bundled_is_newer else previous_source
            content = calibrated_source(base, previous_source, calibration) if bundled_is_newer or calibration else previous
            if current != content:
                action = "Saving servo calibration" if calibration is not None else f"Installing CNCpainter firmware {expected}"
                print(f"{action} on the ESP32. Support the arm during restart.", flush=True)
                restart = True
                console.install(content, has_main=current is not None)
                installed = True
        restart = True
    finally:
        console.exit(restart)

    running, _ = probe_version(connection, timeout=8.0)
    if running != expected:
        raise RuntimeError(f"ESP32 did not start CNCpainter firmware {expected}. The previous file is saved as {BACKUP}.")
    if calibration is not None:
        print("ESP32 servo calibration verified. Align the arm and use Reference zero.", flush=True)
    elif installed:
        print(f"CNCpainter firmware {running} verified. Align the arm and use Reference zero.", flush=True)
    else:
        print(f"ESP32 is running CNCpainter firmware {running}.", flush=True)


def ensure_firmware(port, calibration=None):
    try:
        import serial
    except ImportError as error:
        raise RuntimeError("Install pyserial in the painter's Pixi environment") from error

    source = FIRMWARE.read_text(encoding="utf-8")
    with serial.Serial(port=None, baudrate=115200, timeout=0.1, write_timeout=1.0) as connection:
        connection.dtr = False
        connection.rts = False
        connection.port = port
        connection.open()
        connection.reset_input_buffer()
        ensure_on_connection(connection, source, calibration)
