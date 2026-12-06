# CNCpainter micro-ROS over USB

The board runs native ESP-IDF firmware. The Windows launcher starts the Agent,
the USB relay, and the MoveIt bridge. The relay forwards XRCE datagrams between
the native ESP32-S3 USB Serial/JTAG COM port and the Agent on PC loopback at
127.0.0.1:8888. The board communicates over USB. Use one hardware session at a time.

## Set up the board and PC

1. Install ESP-IDF 5.4 or 5.5 and the Humble micro-ROS component's
   [build prerequisites](https://github.com/micro-ROS/micro_ros_espidf_component/tree/humble).
   Use an environment with GNU Make and colcon. The component manager
   downloads the Humble 22.x component.
2. Obtain a Windows-compatible Micro XRCE-DDS Agent that matches the
   Humble micro-ROS component. Put MicroXRCEAgent.exe on PATH or set
   CNC_PAINTER_MICROROS_AGENT to its absolute path before opening the
   launcher. The launcher starts its UDP endpoint on port 8888. The PC
   relay opens the physical COM port and the Agent receives packets from
   loopback. Keep the port unexposed to the LAN.
3. Keep a backup of the current flash before migrating. Switch off motor
   power, connect the board's native USB port, and close the launcher and
   Thonny to release the port. From this firmware directory in the ESP-IDF
   environment, run **idf.py set-target esp32s3**, then **idf.py build**, then
   **idf.py -p COM7 flash** using the actual COM port. This installs a native
   application in place of MicroPython. The older main.py updater only
   operates on boards running MicroPython.
4. Open **RobotPainterCNC.exe**, leave **micro-ROS (USB)** selected,
   select the native USB COM port, and turn on **ESP32 bridge**. The
   micro-ROS firmware and launcher use ROS domain 18.

The turntable is driven on GPIO35–37 by the `SPIN` command in every build. On other ESP32-S3 modules these pins can be used by octal flash or PSRAM: see the [Espressif pin guidance](https://docs.espressif.com/projects/esp-hardware-design-guidelines/en/latest/esp32s3/schematic-checklist.html). The option **CNCpainter → Enable turntable on GPIO35–37** in **idf.py menuconfig** is a separate thing: it lets `MOVE` turn the table to an angle. It is off in the build on the board, so the table can only spin at a speed, and a MoveIt target for `table_rotation` is refused with `turntable_pins_not_enabled`.

On this PC the firmware is built in the staging project `D:\CNCpainterTools\fw-prebuilt` (copy `main/painter_motors.c` there first) and flashed over COM9 with the bridge switched off. Support the arm during a flash: the board restarts.

## Pins

| Output | Pin |
| --- | --- |
| Left shoulder servo | GPIO9 (GPIO10 is damaged) |
| Right shoulder servo | GPIO11 |
| Elbow servo | GPIO12 |
| Wrist stepper, ULN2003 IN1–IN4 | GPIO4–7 |
| Turntable A4988 DIR, STEP, ENABLE (active low) | GPIO35, GPIO36, GPIO37 |

## Commands

The bridge sends text on `/painter_esp32_motor/request` and reads `/painter_esp32_motor/reply`: `@PAINTER <8 hex digits> <COMMAND> <values>`. Angles are degrees from the zero position; toward the table is negative.

| Command | Does |
| --- | --- |
| `VERSION`, `STATUS` | Read only. `STATUS` returns the four positions. |
| `HOME` | Drives the servos to the zero position (**Go to zero**). |
| `CHECK s e w t` | Says whether the angles are inside the limits. Moves nothing. |
| `MOVE ms s e w t` | Moves to the angles within `ms` milliseconds. Refused above 20°/s. |
| `PULSE` | One test pulse on one servo, for **Find zero pulse**. |
| `SPIN rpm` | Turns the turntable at a speed; 0 stops it. It stops by itself 5 s after the last `SPIN`. The table angle is not tracked while it spins. |
| `TRIM deg`, `LEVEL`, `REVERSE` | Turn the wrist, confirm it is level, flip its correcting direction. |

## Servo calibration

The calibration is measured on this arm and built into `painter_motors.c`. There is no calibration dialog any more.

| Item | Value |
| --- | --- |
| Zero position | Limb 1 46° above level, leaning toward the table. Limb 2 25° below level. |
| Shoulder zero | Left 2155 µs, right 1500 µs |
| Shoulder pulse pairs (left/right) | 2500/1155 full forward, 2155/1500 zero, 1655/2100, 1195/2500 full back. The right servo follows these so the two do not work against each other. |
| Shoulder scale | 10.16 µs per degree on the left servo. From one reading: limb 1 is 3° in front of vertical with the right servo on 2000 µs. |
| Shoulder range | 31.5° forward to 92.0° back from zero |
| Elbow zero | 1500 µs; a higher pulse folds limb 2 down |
| Elbow scale | 10.95 µs per degree: 173.5° between 500 and 2400 µs |
| Elbow range | 79.9° forward to 89.0° back from zero |

Both ranges stop 25 µs inside the measured ends. `painter.urdf` in the MoveIt model carries the same limits; change both together.

## Motion

- **Servos.** Every 20 ms the firmware moves toward the commanded path at up to 25°/s with 12°/s² acceleration, and outputs the average of the last 0.3 s. This removes the jerks of the MG996R at the cost of a short lag.
- **Wrist.** The 28BYJ-48 has no position sensor. **Level wrist** in the launcher sets where level is; the firmware then turns the wrist against the shoulder and the elbow so the airbrush keeps that absolute angle. It steps at most 500 half-steps a second and switches the coils off after 0.5 s without movement, so the motor stays cool; its gearbox holds the airbrush. The confirmed level is stored in flash and restored after a restart. Until Go to zero or a Level wrist action, the wrist does nothing.
- **Turntable.** Full steps, 200 per turn. MS1–MS3 of the A4988 are not wired, so microstepping is not available.

For the original MicroPython installation, clear **micro-ROS (USB)** before turning on the bridge. That firmware has none of the above.
