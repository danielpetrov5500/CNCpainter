"""Start MoveIt with micro-ROS hardware or the legacy MicroPython serial link."""

import os
from pathlib import Path
import runpy
import shutil
import sys

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, EmitEvent, ExecuteProcess, OpaqueFunction, SetEnvironmentVariable
from launch.events import Shutdown
from launch.substitutions import LaunchConfiguration

HERE = Path(__file__).resolve().parent
DESCRIPTION = (
    HERE.parent / "MoveItVersions" / "CNC-Painter-Team-Windows-x64" / "painter-simulation"
    / "share" / "cnc_painter_description"
)


def start_hardware(context):
    root = Path(LaunchConfiguration("description_dir").perform(context)).resolve()
    port = LaunchConfiguration("serial_port").perform(context)
    transport = LaunchConfiguration("transport").perform(context)
    parts = LaunchConfiguration("parts").perform(context)
    if parts not in ("all", "bridge", "moveit"):
        raise ValueError("parts must be all, bridge or moveit")
    if transport not in ("microros", "serial"):
        raise ValueError("transport must be microros or serial")
    config = runpy.run_path(str(DESCRIPTION / "painter.launch.py"))
    reference = config["reference_pose"](root)
    # The bridge also carries the wrist, which MoveIt does not plan.
    offsets = [reference.get(joint, 0.0) for joint in ("shoulder", "elbow", "wrist", "table_rotation")]
    bridge_args = ["--ros-args", "-p", f"transport:={transport}", "-p", f"reference_pose:={offsets}"]
    if port:
        bridge_args += ["-p", f"serial_port:={port}"]
    bridge = ExecuteProcess(cmd=[sys.executable, str(HERE / "bridge.py"), *bridge_args], output="screen")
    if parts == "moveit":
        # The bridge is already running; start only MoveIt and RViz next to it.
        return [SetEnvironmentVariable("ROS_DOMAIN_ID", "18"),
                *config["painter_actions"](root, simulation=False)]
    actions = [bridge] if parts == "bridge" else config["painter_actions"](root, hardware_bridge=bridge)
    if transport == "serial":
        if not port:
            raise ValueError("Choose the legacy ESP32 COM port")
        runpy.run_path(str(HERE / "firmware_update.py"))["ensure_firmware"](port)
        return actions
    agent = os.environ.get("CNC_PAINTER_MICROROS_AGENT") or shutil.which("MicroXRCEAgent") or shutil.which("micro_ros_agent")
    if not agent:
        raise RuntimeError("Install a Humble-compatible micro-ROS Agent and set CNC_PAINTER_MICROROS_AGENT to its executable")
    if not port:
        raise ValueError("Choose the ESP32 native USB COM port")
    return [
        SetEnvironmentVariable("ROS_DOMAIN_ID", "18"),
        ExecuteProcess(cmd=[agent, "udp4", "--port", "8888"], output="screen",
                       additional_env={
                           "FASTRTPS_DEFAULT_PROFILES_FILE": str(HERE / "agent_loopback.xml"),
                           "FASTDDS_DEFAULT_PROFILES_FILE": str(HERE / "agent_loopback.xml"),
                       },
                       on_exit=[EmitEvent(event=Shutdown(reason="micro-ROS Agent exited"))]),
        ExecuteProcess(cmd=[sys.executable, str(HERE / "micro_ros_usb.py"), port], output="screen",
                       on_exit=[EmitEvent(event=Shutdown(reason="micro-ROS USB cable relay exited"))]),
        *actions,
    ]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("transport", default_value="microros"),
        DeclareLaunchArgument("serial_port", default_value="", description="ESP32 USB COM port"),
        DeclareLaunchArgument("parts", default_value="all", description="all, bridge (no MoveIt) or moveit (no bridge)"),
        DeclareLaunchArgument("description_dir", default_value=str(DESCRIPTION)),
        OpaqueFunction(function=start_hardware),
    ])
