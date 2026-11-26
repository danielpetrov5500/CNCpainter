"""Start the existing painter model with the serial bridge and no mock controller."""

from pathlib import Path
import runpy
import sys

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, OpaqueFunction
from launch.substitutions import LaunchConfiguration

HERE = Path(__file__).resolve().parent
DESCRIPTION = (
    HERE.parent / "MoveItVersions" / "CNC-Painter-Team-Windows-x64" / "painter-simulation"
    / "share" / "cnc_painter_description"
)


def start_hardware(context):
    root = Path(LaunchConfiguration("description_dir").perform(context)).resolve()
    port = LaunchConfiguration("serial_port").perform(context)
    painter_actions = runpy.run_path(str(DESCRIPTION / "painter.launch.py"))["painter_actions"]
    bridge = ExecuteProcess(
        cmd=[sys.executable, str(HERE / "bridge.py"), "--ros-args", "-p", f"serial_port:={port}"],
        output="screen",
    )
    return painter_actions(root, hardware_bridge=bridge)


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("serial_port", description="ESP32 MicroPython console port, e.g. COM5"),
        DeclareLaunchArgument("description_dir", default_value=str(DESCRIPTION)),
        OpaqueFunction(function=start_hardware),
    ])
