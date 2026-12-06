# CNCpainter project handoff for Claude

> **Superseded by [Handoff-2026-12-04.md](Handoff-2026-12-04.md).** The calibration dialog, the 30° limits, the wrist joint, GPIO10 and the project root named below are all out of date.

**Snapshot dated 2 December 2026. Project root `D:\GitHub\CNCpainter`.** The goal is to make the physical painting arm follow the same joint movements as MoveIt, using only a cable between the Windows PC and the ESP32-S3. The operator places the arm in its reference pose by hand. Preserve that requirement when changing the launcher, bridge, or firmware.

## First thing to verify

The software path reached a successful hardware execution after the MoveIt timeout change. The remaining commissioning step is to have the operator observe whether the shoulder and elbow actually move during the named 2° test. The ESP32 reports commanded position and has no joint encoders. A successful trajectory or a changing `/joint_states` message confirms what software commanded. Only physical observation confirms travel and direction.

- The latest checked MoveIt log, `%USERPROFILE%\.ros\log\move_group_18896_1796214734089.log`, contains `Completed trajectory execution with status SUCCEEDED` and `Solution was found and executed`. That request took about 5 seconds from goal acceptance to completion. The log excerpt does not identify which named pose was used.
- A later read-only `STATUS` on the live COM9 session returned `OK -0.005525832 -0.003312476 -0.005146228 0.000000000`. The board was referenced and its commanded position was near the startup pose. The small wrist value is also a software estimate. The operator reported that the wrist motor is disconnected.
- The active folder returned `fatal: not a git repository` from `git rev-parse`. Treat this folder as the current source of truth and check for a real checkout before assuming that changes are committed or portable to another machine.

## Operate the arm

1. Open `RobotPainterCNC.exe` from the project root. For simulation, leave **ESP32 bridge** off. For hardware, connect the board's native **USB** port, select **COM9** on this PC, leave **micro-ROS (USB)** selected and turn on **ESP32 bridge**. Verify the COM number if Windows reassigns it. Use one hardware session at a time.
2. Save calibration only when settings need to change. **Servo calibration → Servo settings** pre-fills blank numeric fields with **1500 µs** and **5.56 µs/degree**. These are a shaft-center starting pulse and a trial direct-drive scale from the timing diagram. The actual zero pulse and forward direction depend on mounting and linkage. Check them for each installed servo. The shoulder servos share one joint and must act together. The firmware persists accepted calibration in NVS under `painter/servos_v1`. [MG996R timing diagram](https://www.handsontec.com/dataspecs/motor_fan/MG996R.pdf#page=3)
3. After saving calibration or resetting the board, the operator supports the arm and sets it to the reference pose below. Click **Reference zero** after physical alignment. It records the pose with servo PWM off. A reference request on an already-referenced board resumes its existing estimate. If the arm has been moved by hand after referencing, reset the board and repeat the manual alignment and reference. The rebuilt launcher displays the actual service reply and its calibration warnings.
4. In RViz select group **arm**, choose **arm_small_forward**, then **Plan & Execute**. From the reference it requests 2° forward on each servo joint with the wrist target at zero. **arm_startup** is the named target for returning to the startup coordinates in a controlled test. Watch the physical arm. Keep the 77° endpoint outside this hardware test.

| Joint or motor | Setup and wiring |
| --- | --- |
| Shoulder | Upper arm **21.8° back from vertical**. Two MG996R servos on GPIO10 and GPIO11. Both calibration rows are required. |
| Elbow | Forearm **8.5° forward from vertical**, measured along elbow to wrist with the shoulder at its reference. One MG996R on GPIO12. |
| Wrist | Zero mark. 28BYJ-48 through ULN2003 on GPIO4–7. The operator reported it disconnected. |
| Turntable | Zero mark. A4988 uses DIR GPIO35, STEP GPIO36 and active-low ENABLE GPIO37 in the design. This firmware build leaves these pins untouched. Check the installed ESP32-S3 variant and its PSRAM pin assignments before considering any change. |

Forward means toward the table. Both servo-driven links start at their rear limits. MoveIt represents the elbow as a relative joint rotation, so its angle is different from the forearm's inclination. The SRDF `operator_reference` is the shared source for simulated initial state and hardware bridge offsets. Its values are shoulder `0.88288286539276` rad, elbow `0.14207114098470` rad, wrist `0`, table `0`. The bridge subtracts this reference and converts radians to firmware-relative degrees. Forward motion is negative in the firmware coordinates for shoulder and elbow.

The MoveIt shoulder limit is **77° forward from vertical**. This is **98.8° of travel** from the reference. The flashed firmware currently allows only **30° forward from reference** for either servo joint, so the real shoulder's software ceiling is **8.2° forward from vertical**. MoveIt accepted the corrected startup and 2° test in simulation. At 77°, it reported a forearm–turntable collision with the elbow at reference, and all 28 sampled elbow positions with wrist and table at zero were invalid. Keep collision checking and firmware limits in place during commissioning.

## Source map

The paths below are relative to the project root unless shown as absolute Windows paths.

| Path | What to inspect |
| --- | --- |
| `CNChandiling/WindowsLauncher/Launcher.cs`, `ServoCalibration.cs`, `painter_session.py` | WinForms controls, calibration defaults and saving, ROS session and service calls, and reference result display. `build.ps1` builds the root `RobotPainterCNC.exe` with the Windows .NET Framework C# compiler. |
| `CNChandiling/MoveItVersions/CNC-Painter-Team-Windows-x64/painter-simulation/share/cnc_painter_description/` | Active `painter.urdf`, `painter.srdf`, `painter.launch.py`, `controllers.yaml`, RViz layout and meshes. Both launcher modes use this model. |
| `CNChandiling/MoveIt_to_ESP32_CompatLayer/painter_hardware.launch.py` | Starts the Agent, USB relay, ROS hardware bridge and MoveIt. Applies `agent_loopback.xml` to the Agent. |
| `CNChandiling/MoveIt_to_ESP32_CompatLayer/bridge.py` | `FollowJointTrajectory` action, manual reference and calibration services, relative-degree conversion, firmware checks and `/joint_states` publication. |
| `CNChandiling/MoveIt_to_ESP32_CompatLayer/micro_ros_usb.py` | pyserial relay. It preserves XRCE datagrams in frames with magic bytes, a length and CRC32 over USB, then forwards them to PC loopback UDP port 8888. |
| `CNChandiling/ESP32_micro_ROS/main/` | Native firmware. `main.c` runs the micro-ROS node, `usb_transport.c` implements framing and `painter_motors.c` handles reference, NVS, bounds, staged motion and outputs. |
| `CNChandiling/ESP32_controller/main.py` and `CNChandiling/MoveIt_to_ESP32_CompatLayer/firmware_update.py` | Legacy MicroPython firmware and updater. The native firmware is installed with ESP-IDF/esptool. |
| `CNChandiling/PaintSlicer/README.md`, `slicer.py`, `moveit_link.py` | Separate rotary paint-path workflow. The documented entry point is `PaintSlicer.exe` with the launcher in simulation. The demo previews an off-center cylinder and has no spray output. |
| `electricalcncpainter/`, `ChatGPT/README.md` | KiCad schematic and wiring references, project guide and prior commissioning notes. The older `ChatGPT/Handoff-2026-12-01.md` predates the geometry and timing updates above. |

## Runtime and diagnostic entry points

The stack is Windows ROS 2 Humble and MoveIt, installed with Pixi under `%USERPROFILE%\cnc-painter`. The ROS hardware session uses `ROS_DOMAIN_ID=18` and `ROS_LOCALHOST_ONLY=1`. The board cable connects to the PC pyserial relay. The relay uses `127.0.0.1:8888` to reach the eProsima Micro XRCE-DDS Agent on the same PC. The Agent's Fast DDS profile limits its DDS interface to loopback so MoveIt can discover the board endpoints. Preserve `agent_loopback.xml` and both Agent profile environment variables in the hardware launch. The Agent executable is `D:\CNCpainterTools\agent-242\bin\MicroXRCEAgent.exe` v2.4.2, selected through `CNC_PAINTER_MICROROS_AGENT`.

| Interface | Use |
| --- | --- |
| `/painter_controller/follow_joint_trajectory` | MoveIt's hardware execution action. The bridge reads board status, checks waypoints and then sends motion in acknowledged segments of up to 80 ms. |
| `/painter_esp32_bridge/reference_zero` | `std_srvs/srv/Trigger`. Call through the launcher after the operator has aligned the arm. |
| `/painter_esp32_bridge/servo_calibration` | `rcl_interfaces/srv/SetParameters`. The `servos` string array carries pulse, direction and scale for each of the three outputs. Saving invalidates the reference. |
| `/painter_esp32_motor/request` and `/painter_esp32_motor/reply` | `std_msgs/msg/String`. Use an eight-character lowercase hex request ID and match it in the answer. Read-only examples are `@PAINTER 0123abcd STATUS` and `@PAINTER 0123abce CHECK -2 -2 0 0`. Run diagnostics while the arm is idle. Both examples leave motor outputs alone. |

### Diagnose in this order

1. **`ESP32 micro-ROS topics are missing`.** Verify native USB and the correct COM port. Check that the Agent and relay are running, that there is one hardware session, and that the Agent is using the loopback profile. This error was reproduced with the Agent's default DDS profile and cleared by the checked-in profile. The RViz `/recognize_objects` warning is unrelated to these arm tests.
2. **`not_referenced` or `couldn't receive full current joint state within 1s`.** Read board `STATUS`. The bridge clears its published pose after a calibration save or connection failure. The operator should align and reference again. Treat the MoveIt stale-state warning as a symptom and check the board reply before investigating clock sync.
3. **`servo_zero_unset_gpio10`, `gpio11`, or `gpio12`.** `CHECK` is reaching the board. Save the missing mounted-servo settings, then reference again. GPIO10 and GPIO11 must both pass before shoulder motion. Use `CHECK -2 0 0 0` and `CHECK 0 -2 0 0` to isolate the joints at the reference pose.
4. **`waitForExecution timed out`.** The old MoveIt budget was about 2.5 seconds on the failing test. Twelve read-only checks on COM9 showed an 18.4 ms median and about 1.015 s maximum. The board reported roughly 1.67° of commanded travel on both servo joints after the earlier cancel. The hardware `painter.launch.py` now uses `trajectory_execution.allowed_execution_duration_scaling=8.0` and `allowed_goal_duration_margin=5.0`, with monitoring still enabled. On Humble the live parameters are on `/moveit_simple_controller_manager`. The settings were applied to the live session and a later hardware action succeeded. If delays recur, instrument host publish, USB relay RX/TX, Agent traffic and firmware replies to locate the latency before increasing the timeout again. [MoveIt Humble execution manager](https://raw.githubusercontent.com/moveit/moveit2/humble/moveit_ros/planning/trajectory_execution_manager/src/trajectory_execution_manager.cpp)
5. **`SUCCEEDED` but the arm still stays put.** Have the operator verify servo supply and common ground, then look for 50 Hz PWM on GPIO10, GPIO11 and GPIO12 during a known small move. Compare the pulse widths to the saved settings and verify the mechanical response and directions. A repeated target near the board's last commanded position may have very little remaining travel. Keep the operator in control of physical tests and retain the hand-set reference procedure.

## Installed firmware and recovery

The flashed board identified as **ESP32-S3 rev 0.2**, with **16 MB flash** and **8 MB in-package PSRAM**. The first native flash used the board's **UART** connector through the CH340K on **COM10**. The verified runtime relay uses native USB Serial/JTAG on **COM9**. The flash write verified the bootloader, partition table and application hashes. The 16 MB pre-migration backup is recorded by `D:\CNCpainterTools\backups\last-verified-backup.txt`. Preserve that backup before any flash work.

ESP-IDF **5.4.3** is installed at `D:\CNCpainterTools\esp-idf\v5.4.3\esp-idf`, with tools under `C:\Espressif`. The project firmware manifest targets the Humble micro-ROS ESP-IDF component v22. The native Windows managed build failed because GNU Make received a `/d/...` path for `esp32_toolchain.cmake.in` that it could not resolve. The binary that was flashed came from `D:\CNCpainterTools\fw-prebuilt\build`. That staging project builds the project C sources with ESP-IDF for ESP32-S3 and links the Humble `micro_ros_arduino` v2.0.8 prebuilt library staged at `D:\CNCpainterTools\micro-ros-prebuilt\official-humble\src\esp32\libmicroros.a`. This fallback was verified on the target through the working micro-ROS session. [Humble release archive](https://github.com/micro-ROS/micro_ros_arduino/releases/tag/v2.0.8-humble)

Before a future flash, sync the intended source into a reproducible ESP32-S3 build and inspect the generated images. The verified staging `flash_args` specifies 16 MB, DIO, 80 MHz, and offsets `0x0` bootloader, `0x8000` partition table and `0x10000` application. Use the detected UART port, close any process holding it, remove motor power, and confirm the write and hashes. The MicroPython launcher updater cannot update the installed native firmware.

## Pending work for Claude

- Confirm whether the operator observed shoulder and elbow movement after the successful action. If motion failed, start at the servo supply, ground and PWM outputs before changing calibration, planner settings or firmware.
- If USB replies still stall for about a second, collect timing at each layer and reproduce it with read-only requests. Keep hardware execution monitoring, preflight checks and explicit cancellation.
- Expand travel only after checking the CAD collision against the real mechanism and commissioning the matching mechanical and firmware limits. Keep the disconnected wrist and disabled turntable out of the acceptance test.
- Move the native firmware build into a reproducible project workflow before making further firmware changes. Keep the exact working binary and recovery image accessible until the replacement passes a cable-only test.
