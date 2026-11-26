# CNC Painter hardware control

MoveIt uses its existing `/painter_controller/follow_joint_trajectory` action.
`bridge.py` converts radians to degrees and sends timed position segments to
`ESP32_controller/main.py` over the MicroPython USB console. The hardware
launch uses the repository's painter model, SRDF and RViz settings.

| KiCad reference and model | MoveIt joint | ESP32-S3 connection |
| --- | --- | --- |
| M2 MG996R Left Base | `shoulder` | GPIO10 PWM |
| M3 MG996R Right Base | `shoulder` | GPIO11 PWM |
| M4 MG996R Elbow | `elbow` | GPIO12 PWM |
| M5 28BYJ-48 Wrist | `wrist` | GPIO4–7 to ULN2003 IN1–IN4 |
| M1 Y35ST26 Turntable | `table_rotation` | A4988 STEP GPIO36, DIR GPIO35, ENABLE GPIO37 |

## Set up the ESP32

1. Check the ESP32-S3 module variant before running the firmware. GPIO35–37
   are used by octal memory on some variants. The schematic also labels the
   servo supply +7 V. Verify the permitted voltage for the installed servos
   before powering them.
2. Edit the five `REVERSE_` switches at the top of `main.py`. Set each
   positional servo's zero pulse and pulse change per degree independently.
   Verify the two shoulder servos separately before coupling them. Confirm
   the output step counts and set the joint limits from actual travel. The
   values in the file are starting estimates. Position commands require
   position-control MG996Rs.
3. Copy `main.py` to the board's filesystem with Thonny or mpremote and
   restart the board. Close the uploader or serial terminal to free the COM
   port for the bridge.

## Launch from PowerShell

Run from the RobotPainterCNC workspace root. Set the COM port for the
MicroPython console. Install pyserial once into the existing painter Pixi
environment if it is absent.

```powershell
$manifest = "$env:USERPROFILE/cnc-painter/pixi.toml"
$hardwareLaunch = (Resolve-Path 'CNChandiling/MoveIt_to_ESP32_CompatLayer/painter_hardware.launch.py').Path
pixi add --manifest-path $manifest pyserial
pixi run --manifest-path $manifest ros2 launch $hardwareLaunch serial_port:=COM5
```

In another PowerShell, align the machine to the calibrated zero pose before
calling the reference service for the first time after an ESP32 reset. The
servos start receiving PWM immediately on this call.

```powershell
$manifest = "$env:USERPROFILE/cnc-painter/pixi.toml"
pixi run --manifest-path $manifest ros2 service call /painter_esp32_bridge/reference_zero std_srvs/srv/Trigger "{}"
```

Use small motions in RViz first. **Plan & Execute** sends motion to the actual
machine in this launch. To use a different local MoveIt copy, pass
`description_dir:=<absolute path>` to the directory with `painter.urdf`,
`painter.srdf`, `painter.rviz` and `meshes`. Close the simulation launch
before starting the hardware launch so only one action server controls the
painter.

## Position reference and motion

The ESP32 tracks the commanded servo angles and generated step counts. There
are no encoders or homing switches in the schematic. RViz shows an open-loop
estimate. A stalled motor or a joint moved by hand requires realigning and
referencing again after restarting the board. Reconnecting to an already
running board resumes its existing estimate.

The bridge accepts immediate position trajectories, including partial joint
goals, and interpolates linearly between positions using the waypoint times.
Velocity and acceleration fields and action tolerances are unused. Serial
round trips add time to the planned movement. Canceling or losing USB stops
the trajectory after the last accepted segment (up to 80 ms of commanded
motion). Outputs that have been driven retain their last command.
