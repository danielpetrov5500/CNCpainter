# CNC Painter hardware control

This folder holds the PC side of the hardware connection: `bridge.py` (MoveIt to ESP32), `micro_ros_usb.py` (USB relay), `painter_hardware.launch.py` and `paint_cylinder.py` (the cylinder painting job). The ESP32 firmware is described in the [micro-ROS over USB guide](../ESP32_micro_ROS/README.md). The overall state of the project is in `ChatGPT/Handoff-2026-12-04.md`.

The MicroPython serial fallback (`ESP32_controller/main.py`, `firmware_update.py`) is still in the project but has none of the changes below. The board runs the native firmware.

| KiCad reference and model | MoveIt joint | ESP32-S3 connection |
| --- | --- | --- |
| M2 MG996R Left Base | `shoulder` | GPIO9 PWM (GPIO10 is damaged) |
| M3 MG996R Right Base | `shoulder` | GPIO11 PWM |
| M4 MG996R Elbow | `elbow` | GPIO12 PWM |
| M5 28BYJ-48 Wrist | none: levelled by the ESP32 | GPIO4–7 to ULN2003 IN1–IN4 |
| M1 SY35ST26 Turntable | `table_rotation` | A4988 STEP GPIO36, DIR GPIO35, ENABLE GPIO37 |

## Normal use

1. Open `RobotPainterCNC.exe`, select the ESP32's COM port (COM9 on this PC) and switch **ESP32 bridge** on.
2. Support the arm and click **Go to zero**. The servos drive to their zero pulses: limb 1 46° above level leaning toward the table, limb 2 25° below level.
3. If the airbrush is not level, open **Level wrist**, turn it with the −10/−1/+1/+10 buttons and click **Confirm wrist level**. **Reverse** flips the direction the wrist corrects in. Levelling works at any time, also before Go to zero.
4. Click **Start MoveIt**. In RViz drag the point on the wrist axis and use **Plan & Execute**.

After changing `bridge.py` or the MoveIt model, switch the bridge off and on and restart MoveIt.

## What the bridge does

- **Trajectories.** MoveIt sends to `/painter_controller/follow_joint_trajectory`. Accepted joints are `shoulder`, `elbow` and `table_rotation`, but the firmware on the board refuses to turn the table to an angle: plan with the **arm** group and use the turntable button to spin the table. A trajectory that names a wrist joint is refused: the ESP32 levels the wrist by itself.
- **Limit check.** Before moving, the bridge asks the ESP32 whether the lowest and the highest angle of each joint on the path are allowed. The ESP32 limits each joint separately, so these two questions cover the whole path.
- **Motion.** The path is sent as timed pieces of up to 80 ms, interpolated linearly between waypoints. Faster than 20°/s is refused. After the last piece the bridge waits until the arm, which trails a little, has arrived.
- **Joint states.** `/joint_states` carries the three planned joints. They are commanded positions; the arm has no encoders.
- **Lost replies.** `STATUS`, `CHECK`, `MOVE` and `SPIN` are tried once more after a timeout. The bridge runs eight threads so a trajectory, a button and the turntable can wait for the ESP32 at the same time.

| Service under `/painter_esp32_bridge/` | Type | Use |
| --- | --- | --- |
| `reference_zero` | `std_srvs/srv/Trigger` | **Go to zero**. |
| `turntable_start`, `turntable_stop` | `std_srvs/srv/Trigger` | Turntable at 3 RPM (`TURNTABLE_RPM` in `bridge.py`). The bridge repeats the command every 2 s; the ESP32 stops the table 5 s after the last one. |
| `wrist_trim` | `rcl_interfaces/srv/SetParameters` | Parameter `trim`, one string: a number of degrees, `confirm` or `reverse`. |
| `servo_pulse` | `rcl_interfaces/srv/SetParameters` | Single test pulses for **Find zero pulse**. Releases the servos; use Go to zero afterwards. |

## Cylinder painting

**Paint → Cylinder example** in the launcher asks for a diameter and a height and runs `paint_cylinder.py`. The bridge and MoveIt must be running and Go to zero done.

1. The job asks MoveIt which heights the airbrush tip can reach 40 mm in front of the cylinder's side.
2. It moves the arm to the top of the reachable part, then asks you to place the cylinder on the centre of the turntable.
3. After you confirm, it adds the cylinder to MoveIt's planning scene, starts the turntable and strokes the airbrush up and down the side at 30 mm/s. There is one stroke for every 10 mm of circumference, with a 0.4 s pause at each end.
4. It stops the turntable and removes the cylinder from the planning scene. The **Paint** button stops the job at any time.

The job does not press the airbrush trigger. Take the cylinder off before Go to zero: the zero position puts the airbrush over the table centre. The settings are the constants at the top of `paint_cylinder.py`.

## Position and limits

The ESP32 counts from the zero position; toward the table is negative. A joint moved by hand, or a stalled servo, is not noticed: use Go to zero again.

| Joint | Range from zero | In `painter.urdf` (rad) |
| --- | --- | --- |
| Shoulder | 31.5° forward to 92.0° back | `-0.8151 .. 1.3402` |
| Elbow | 79.9° forward (folded down) to 89.0° back | `-1.9628 .. 0.9856` |

The firmware and `painter.urdf` must carry the same limits. The measurements behind them are in the firmware guide.

## Launch from PowerShell

The launcher does this for you. By hand, from the project root:

```powershell
pixi run --manifest-path "$env:USERPROFILE/cnc-painter/pixi.toml" ros2 launch (Resolve-Path 'CNChandiling/MoveIt_to_ESP32_CompatLayer/painter_hardware.launch.py').Path serial_port:=COM9
```

The real system uses `ROS_DOMAIN_ID=18` and `ROS_LOCALHOST_ONLY=1`. To use a different MoveIt copy, pass `description_dir:=<absolute path>` to the folder with `painter.urdf`, `painter.srdf`, `painter.rviz` and `meshes`.
