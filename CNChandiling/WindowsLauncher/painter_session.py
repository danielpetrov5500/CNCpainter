"""Run ROS commands after Pixi activation and register the workspace model."""

import os
import runpy
from pathlib import Path
import sys

from ros2cli.cli import main

workspace = Path(__file__).resolve().parents[1]
project = workspace / "MoveItVersions/CNC-Painter-Team-Windows-x64/painter-simulation"
os.environ["AMENT_PREFIX_PATH"] = os.pathsep.join(
    filter(None, (str(project), os.getenv("AMENT_PREFIX_PATH")))
)

if sys.argv[1] in ("calibrate_microros", "pulse_microros", "trim_microros"):
    import rclpy
    from rcl_interfaces.msg import Parameter, ParameterType, ParameterValue
    from rcl_interfaces.srv import SetParameters

    if sys.argv[1] == "calibrate_microros":
        service, parameter, failure = "servo_calibration", "servos", "Could not save ESP32 calibration."
    elif sys.argv[1] == "trim_microros":
        service, parameter, failure = "wrist_trim", "trim", "Could not turn the wrist."
    else:
        service, parameter, failure = "servo_pulse", "pulse", "Could not send the servo pulse."
    rclpy.init(args=[])
    node = rclpy.create_node("painter_servo_setup")
    client = node.create_client(SetParameters, "/painter_esp32_bridge/" + service)

    def call(values):
        if not client.wait_for_service(timeout_sec=6):
            return False, "Turn on the micro-ROS bridge first."
        value = ParameterValue(type=ParameterType.PARAMETER_STRING_ARRAY, string_array_value=values)
        result = client.call_async(SetParameters.Request(parameters=[Parameter(name=parameter, value=value)]))
        rclpy.spin_until_future_complete(node, result, timeout_sec=8)
        if not result.done():
            client.remove_pending_request(result)
            return False, "The bridge did not respond."
        response = result.result().results[0]
        return response.successful, response.reason

    try:
        if sys.argv[1:] in (["pulse_microros"], ["trim_microros"]):
            # The dialog keeps this process open: starting ROS for every click takes seconds.
            for line in sys.stdin:
                successful, reason = call(line.split())
                print(("PULSE_OK " if successful else "PULSE_ERR ") + reason, flush=True)
            raise SystemExit(0)
        successful, reason = call(sys.argv[2:])
        if not successful:
            raise SystemExit(f"{failure} {reason}")
        print(reason)
        raise SystemExit(0)
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
elif sys.argv[1:] == ["trigger_microros"]:
    # The launcher keeps this process open while the bridge runs, so a button acts at once.
    import rclpy
    from std_srvs.srv import Trigger

    rclpy.init(args=[])
    node = rclpy.create_node("painter_launcher_commands")
    clients = {}
    try:
        for line in sys.stdin:
            name = line.strip()
            if not name:
                continue
            if name not in clients:
                clients[name] = node.create_client(Trigger, "/painter_esp32_bridge/" + name)
            client = clients[name]
            if not client.wait_for_service(timeout_sec=6):
                print("PULSE_ERR The ESP32 bridge is unavailable.", flush=True)
                continue
            result = client.call_async(Trigger.Request())
            rclpy.spin_until_future_complete(node, result, timeout_sec=30)
            if not result.done():
                client.remove_pending_request(result)
                print("PULSE_ERR The ESP32 bridge timed out.", flush=True)
                continue
            response = result.result()
            print(("PULSE_OK " if response.success else "PULSE_ERR ") + response.message, flush=True)
        raise SystemExit(0)
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
elif sys.argv[1] == "paint_cylinder":
    job = workspace / "MoveIt_to_ESP32_CompatLayer/paint_cylinder.py"
    sys.argv = [str(job), *sys.argv[2:]]
    runpy.run_path(str(job), run_name="__main__")
    raise SystemExit(0)
elif sys.argv[1] == "calibrate":
    updater = runpy.run_path(str(workspace / "MoveIt_to_ESP32_CompatLayer/firmware_update.py"))
    try:
        updater["ensure_firmware"](sys.argv[2], updater["servo_calibration"](sys.argv[3:]))
    except (OSError, RuntimeError, ValueError) as error:
        raise SystemExit(f"Could not save ESP32 calibration. {error}") from error
    raise SystemExit(0)
elif sys.argv[1] in ("turntable_start", "turntable_stop", "reference"):
    import rclpy
    from std_srvs.srv import Trigger

    rclpy.init(args=[])
    reference = sys.argv[1] == "reference"
    command = "reference_zero" if reference else sys.argv[1]
    label = "Go to zero" if reference else command.replace("_", " ").capitalize()
    node = rclpy.create_node(f"painter_{command}_client")
    try:
        client = node.create_client(Trigger, f"/painter_esp32_bridge/{command}")
        if not client.wait_for_service(timeout_sec=6):
            print(f"{label}: ESP32 bridge is unavailable.")
            raise SystemExit(1)
        result = client.call_async(Trigger.Request())
        # Going to zero from an unknown pose takes about 8 s.
        rclpy.spin_until_future_complete(node, result, timeout_sec=30)
        if not result.done():
            print(f"{label}: The ESP32 bridge timed out.")
            raise SystemExit(1)
        response = result.result()
        print(f"{label}: {response.message}" if reference else response.message)
        raise SystemExit(0 if response.success else 1)
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
elif sys.argv[1] == "simulate":
    arguments = ["launch", "cnc_painter_description", "painter.launch.py"]
elif sys.argv[1] in ("hardware", "hardware_microros", "bridge_microros", "moveit_microros"):
    launch_file = workspace / "MoveIt_to_ESP32_CompatLayer/painter_hardware.launch.py"
    arguments = ["launch", str(launch_file)]
    if sys.argv[1] == "moveit_microros":
        arguments += ["parts:=moveit"]
    else:
        arguments += ["serial_port:=" + sys.argv[2]]
    if sys.argv[1] == "bridge_microros":
        arguments += ["parts:=bridge"]
    if sys.argv[1] == "hardware":
        arguments += ["transport:=serial"]
else:
    raise SystemExit("Expected simulate, hardware, hardware_microros, bridge_microros, moveit_microros, calibrate, calibrate_microros, pulse_microros, trim_microros, trigger_microros, turntable_start, turntable_stop or reference")

# ROS command extensions can also read the process arguments directly.
sys.argv[1:] = arguments
raise SystemExit(main())
