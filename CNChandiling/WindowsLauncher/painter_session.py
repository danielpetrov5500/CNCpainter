"""Run ROS commands after Pixi activation and register the workspace model."""

import os
from pathlib import Path
import sys

from ros2cli.cli import main

workspace = Path(__file__).resolve().parents[1]
project = workspace / "MoveItVersions/CNC-Painter-Team-Windows-x64/painter-simulation"
os.environ["AMENT_PREFIX_PATH"] = os.pathsep.join(
    filter(None, (str(project), os.getenv("AMENT_PREFIX_PATH")))
)

if sys.argv[1] == "simulate":
    arguments = ["launch", "cnc_painter_description", "painter.launch.py"]
elif sys.argv[1] == "hardware":
    launch_file = workspace / "MoveIt_to_ESP32_CompatLayer/painter_hardware.launch.py"
    arguments = ["launch", str(launch_file), "serial_port:=" + sys.argv[2]]
elif sys.argv[1] == "reference":
    arguments = [
        "service", "call", "/painter_esp32_bridge/reference_zero",
        "std_srvs/srv/Trigger", "{}",
    ]
else:
    raise SystemExit("Expected simulate, hardware or reference")

raise SystemExit(main(argv=arguments))
