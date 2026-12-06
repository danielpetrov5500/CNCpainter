# RobotPainterCNC project documentation

RobotPainterCNC uses a three-joint arm and a rotating table to move an airbrush around a 3D-printed figurine. The paint slicer turns an STL into a synchronized path for the arm and table. MoveIt previews and runs that path in simulation. A separate ESP32 mode connects MoveIt to the real motors over USB serial for hardware commissioning.

The [original project handoff](CNC-Painter-Astra-Handoff26.11.2026/CNC-Painter-BG.md) records the CAD measurements, design history, and earlier Windows setup. Use this README for the current executables and slicer workflow. The [4 December handoff](Handoff-2026-12-04.md) is the current description of the hardware, firmware, bridge and MoveIt model. The 1 and 2 December handoffs are kept for history only.

> **Changed on 2 to 4 December 2026.** The wrist is no longer a MoveIt joint: the ESP32 keeps the airbrush level. The launcher has **Go to zero**, **Find zero pulse**, **Level wrist**, a turntable button and a **Paint** menu with a cylinder example. Servo calibration is built into the firmware. The paint slicer sections below still describe the three-joint arm and have not been updated: the hardware bridge refuses the slicer's wrist targets.

## Run the cylinder demo

1. Open [RobotPainterCNC.exe](../RobotPainterCNC.exe) from the project root. Keep **ESP32 bridge OFF**. The launcher checks for MoveIt, RViz, and the simulated controllers, then opens RViz. The first setup can take several minutes if it needs to install Pixi and the RoboStack ROS 2 Humble packages.
2. Open [PaintSlicer.exe](../PaintSlicer.exe). Leave **Figurine STL** blank. The demo uses a virtual cylinder whose center is 8 mm away from the table axis, so the arm has to move in and out as it rotates.
3. Click **Preview in RViz**. The slicer attaches the cylinder to the virtual turntable, asks MoveIt to check the poses, and publishes the planned motion for RViz to display.
4. Click **Run in simulation** to execute the pass. MoveIt first plans an approach to the beginning of the spiral, then executes the synchronized arm and table motion on the simulated controller.

The default demo covers one 360° revolution, rises from 85 to 90 mm, and targets a 40 mm nozzle distance. Its default table speed is 3 RPM, or about 20 seconds per revolution if the arm can keep up. The approach adds time. A tested run at 2 RPM took about 30 seconds for the pass itself.

The launcher log shows its **ROS domain**. With one launcher session open, the slicer picks that domain automatically. If several launchers are open, enter the domain of the intended simulation in **ROS domain override**. Keep the bridge off for the entire slicer session.

## Slice your own figurine

### Prepare and place the STL

Export the figurine as an ASCII or binary STL. The slicer interprets the coordinates as **millimeters**. Orient the model as it will stand on the table and align its heading to the physical table's zero mark. The slicer moves the lowest STL vertex to tabletop height, preserves the STL's XY coordinates, and then adds **Part shift X/Y**. Use those shifts to reproduce the position of the printed part. A locating jig or marks on the table can make the placement repeatable.

### Measure the nozzle

The coordinate origin is the center of the tabletop at its top surface. **+X** points from the arm toward the table, **+Z** points up, and **Y** runs along the arm's joint shafts. A positive table angle rotates +X toward +Y when viewed from above.

With the arm in its CAD zero pose, use the center of the airbrush-holder bore **at wrist shaft height** as the reference point. Measure the signed X, Y, and Z displacement from that point to the actual nozzle tip. Enter the three values as **Nozzle offset X/Y/Z**. Measure **Nozzle pitch at zero** from +X, with upward tilt positive and downward tilt negative. The model assumes the spray direction is in the XZ plane.

The original CAD puts the holder bore centerline at **Y = −12.686 mm**. The modeled nozzle plane is that value plus the measured Y offset. Centering the tip closer to the table axis brings narrow features nearer to the spray centerline as they rotate. Use the measured offset after modifying the holder. See the [kinematics notes](CNC-Painter-Astra-Handoff26.11.2026/kinematics/README.md) for the CAD reference geometry.

### Choose the pass settings

| Setting | Meaning |
| --- | --- |
| **Start height / End height** | Where the spray ray crosses the vertical plane at X = 0, in mm above the table. With horizontal spray, these are the actual surface-hit heights. Start with a short band where the figurine is wide enough to be seen through the full rotation. |
| **Rise per turn** | Vertical rise in mm per full revolution. A 10 mm useful spray band with 50% overlap suggests an initial 5 mm rise per turn. Use a physically measured spray footprint when tuning coverage. |
| **Nozzle distance** | Target distance from the tip to the first surface along the spray ray, in mm. |
| **Table speed** | Requested revolutions per minute. The slicer may use a lower constant rate for the pass if the required arm motion is too fast. |
| **Spray pitch** | Desired spray elevation during the pass, between −25° and +25°. This is independent of the measured nozzle pitch at CAD zero. |
| **Part shift X/Y** | Translation from the STL's original XY position to the desired tabletop position. |
| **Nozzle offset X/Y/Z and pitch at zero** | Calibrated tool geometry. These fields are required for a custom STL. The cylinder demo uses a virtual nozzle at the bore. |

Use **Preview in RViz** before running the pass. Read the waypoint count, estimated path duration, table rotation, and worst sampled distance error in the slicer log. Re-running the slicer replaces the previous slicer object in that planning scene.

## How the slicer and MoveIt work together

1. **Sample the rotary spiral.** The slicer advances table angle continuously and raises the spray ray in proportion to rotation. The default angular spacing is up to 3°. The table angle stays unwrapped, so a two-revolution pass ends at 720°.
2. **Find the visible surface.** For each sample, the slicer transforms the spray ray into the mesh's rotating coordinate frame. It finds the nearest forward ray intersection with the triangles. This selects the surface facing the airbrush along that ray.
3. **Calculate the tool pose.** The nozzle tip is placed one standoff distance back from the hit along the spray direction. The existing analytic inverse kinematics finds the shoulder, elbow, and wrist angles. The slicer picks the solution closest to the preceding pose and converts from the geometric zero angles to the URDF joint zero angles.
4. **Assign time and verify standoff.** Each timestamp carries all four joints. The slicer chooses a constant rate that respects its simulation velocity budget and checks the interpolated pose at 25%, 50%, and 75% of every segment. The default accepted worst sampled error is 0.5 mm.
5. **Check collisions in MoveIt.** The STL is attached to the turntable in the planning scene. MoveIt checks the trajectory waypoints and their midpoints. The approach to the start is planned separately when execution is requested.
6. **Display or run.** The preview publishes to the RViz planned-path display. Execution uses MoveIt's trajectory action and the active simulated `painter_controller`.

This version slices a side pass at one pitch. A missed ray, unreachable pose, excessive sampled standoff error, or MoveIt collision stops the pass. A difficult figurine may need separate height bands, a different placement, or another pass at a different pitch. The collision model includes the STL and the robot's modeled links. The full physical airbrush and hose still need collision geometry. The software estimates geometric distance from the mesh and does not measure distance on the physical machine. Spray output and full-surface coverage planning are pending.

## Use RViz directly

- Choose **arm** in **MotionPlanning → Planning** to place a goal for the holder. Choose **table** to plan rotation separately. The **painter** group combines all four joints and is used by the slicer.
- **Plan & Execute** uses the controller selected by the launcher. With the bridge off, motion stays in simulation. With the bridge on, eligible plans can move the physical motors after the board is referenced.
- The current launch uses these limits. Scaling factors multiply the corresponding MoveIt limits before time parameterization.

| Mode | Joint velocity limit | Joint acceleration limit | Initial RViz scaling |
| --- | ---: | ---: | ---: |
| Simulation | 1.0 rad/s, about 57.3°/s | 2.0 rad/s² | 1.00 velocity and acceleration |
| ESP32 hardware | 0.25 rad/s, about 14.3°/s | 0.5 rad/s² | 0.10 velocity and acceleration |

Restart the launcher to pick up changes to the MoveIt launch configuration. The slicer's paint-pass speed is set by its own RPM field and its arm-velocity check.

## ESP32 hardware

The native [KiCad schematic](../electricalcncpainter/electricalcncpainter.kicad_sch) is the electrical reference, except that the left shoulder servo now uses GPIO9 because GPIO10 is damaged on this board.

| Motor in KiCad | Joint | ESP32-S3 signals |
| --- | --- | --- |
| M2 MG996R Left Base | `shoulder` | GPIO9 PWM |
| M3 MG996R Right Base | `shoulder` | GPIO11 PWM |
| M4 MG996R Elbow | `elbow` | GPIO12 PWM |
| M5 28BYJ-48 Wrist | none: levelled by the ESP32 | GPIO4–7 to ULN2003 IN1–IN4 |
| M1 SY35ST26 Turntable | `table_rotation` | A4988 STEP GPIO36, DIR GPIO35, active-low ENABLE GPIO37, full steps |

1. Select the board's COM port in RobotPainterCNC and switch **ESP32 bridge** on.
2. Support the arm and click **Go to zero**. The servos drive to the zero position.
3. Use **Level wrist** until the airbrush is level and click **Confirm wrist level**. The ESP32 then keeps that angle while the arm moves and remembers it across restarts.
4. Click **Start MoveIt**, drag the point on the wrist axis in RViz and use **Plan & Execute**.
5. **Turntable 3 RPM** starts and stops the table. **Paint → Cylinder example** paints the side of a cylinder; **Insert STL** is a placeholder.

The servo zero pulses, scales and limits are measured values built into the firmware; see the [firmware guide](../CNChandiling/ESP32_micro_ROS/README.md). The bridge, its services and the cylinder job are described in the [hardware control guide](../CNChandiling/MoveIt_to_ESP32_CompatLayer/README.md). Board positions are commanded values, not measurements: use Go to zero again if a servo stalls or the arm is moved by hand.

## Troubleshooting

| Symptom | Check |
| --- | --- |
| **Goal accepted, then servo_zero_unset_gpio10** | The firmware rejected the shoulder waypoint during preflight. Recover the individual pulse widths that hold the paired shoulder servos at the operator-set pose. See the [commissioning handoff](Handoff-2026-12-01.md). |
| **No COM ports detected** | Simulation can run with the bridge off. For hardware, plug in the controller, then click **Refresh** and select its console port. |
| **The slicer cannot reach MoveIt** | Check that RobotPainterCNC is in simulation mode and RViz has finished opening. If several launcher windows are open, enter the intended ROS domain from its log. |
| **The STL is off the edge or rotated** | Check the STL orientation at table zero, mm scale, and Part shift X/Y. The slicer applies an automatic Z shift to tabletop height. |
| **No surface hit** | Check the stated height and angle. Try a shorter band or a different mounting position or pitch. A point whose radial distance from the table axis is smaller than the lateral nozzle-plane offset cannot meet the spray centerline. |
| **No reachable nozzle pose** | Check the measured nozzle geometry, distance, pitch, and height range. Preview a smaller portion of the figurine first. |
| **MoveIt rejected the pose** | Read the table angle and reported contact pair in the log. Reposition the mesh or adjust the distance, height, or pitch and preview again. |
| **Standoff error exceeds the limit** | Try a smaller angular step with the command-line slicer or use a smoother pass around the feature. |
| **RViz motion is slow** | For direct MoveIt motion in simulation, check velocity and acceleration scaling. For a slicer pass, check the requested RPM, number of revolutions, and the estimated duration in the slicer output. |

## Source files and rebuilds

| File or folder | Purpose |
| --- | --- |
| [Windows launcher source](../CNChandiling/WindowsLauncher/Launcher.cs) | Windows runtime setup, RViz startup, bridge switch, COM selection, and zero-reference button. |
| [Paint slicer source](../CNChandiling/PaintSlicer/) | WinForms window, STL reader, rotary path generation, and MoveIt integration. |
| [MoveIt configuration](../CNChandiling/MoveItVersions/CNC-Painter-Team-Windows-x64/painter-simulation/share/cnc_painter_description/) | URDF, SRDF, STL meshes, RViz display, controllers, and per-mode launch settings. |
| [Compatibility layer](../CNChandiling/MoveIt_to_ESP32_CompatLayer/) | ROS action server, hardware launch, and USB serial bridge. |
| [ESP32 firmware](../CNChandiling/ESP32_controller/main.py) | MicroPython servo PWM, stepper control, motor reversals, and reference handling. |
| [Analytic kinematics](CNC-Painter-Astra-Handoff26.11.2026/kinematics/model.py) | Forward and inverse kinematics derived from the CAD joint axes. Bundled into PaintSlicer.exe at build time. |

From PowerShell in the project root, close the applicable executable before rebuilding it.

~~~powershell
& .\CNChandiling\WindowsLauncher\build.ps1
& .\CNChandiling\PaintSlicer\build.ps1
~~~

Both scripts build Windows x64 executables in the project root. PaintSlicer.exe bundles the Python slicer and kinematics and uses the existing RoboStack environment. The launcher keeps that environment under `%USERPROFILE%\cnc-painter`. Keep RobotPainterCNC.exe alongside the project folders because it loads the ROS configuration and robot model from the workspace.

For command-line slicing, see the [slicer guide and STL example](../CNChandiling/PaintSlicer/README.md). The script supports `--offline` for geometry checks and `--step-deg` to refine the angular spacing. See the [hardware bridge guide](../CNChandiling/MoveIt_to_ESP32_CompatLayer/README.md) for direct ROS launch commands.

## Verification and open work

| Area | Status |
| --- | --- |
| Windows launcher | Reused the installed MoveIt environment, opened RViz, and activated the simulated controllers. A clean-machine install remains untested. |
| PaintSlicer.exe | Built and tested the cylinder preview from the Windows UI. MoveIt received the path in RViz. Binary and ASCII STL readers were also checked. |
| Synchronized execution | MoveIt completed one full simulated revolution around the off-center demo cylinder. The default 3° geometry sampling gave a worst sampled standoff error of approximately 0.023 mm at a target of 40 mm. A two-revolution path was checked offline. |
| ESP32 bridge and firmware | Physical USB status, passive zero and uncalibrated-target rejection verified on the ESP32. The operator reported GPIO10 bench movement. Assembled-arm trajectory execution is pending verified servo zeros and directions. Nozzle geometry still needs measurement. |
| Paint coverage | Current implementation supports simulated side passes. Real spray control, coverage measurement, and passes for occluded surfaces remain open. |

## micro-ROS over USB

For the native ESP32-S3 firmware and Windows Agent installation, see the [micro-ROS USB guide](../CNChandiling/ESP32_micro_ROS/README.md). Clear **micro-ROS (USB)** in the launcher to use the previous MicroPython firmware.

## Manual launch pose

Support the arm and set the upper arm 21.8 degrees away from the table from vertical. Set the forearm 8.5 degrees toward the table from vertical. Align wrist and table to their zero marks. After a board reset, **Reference zero** records this placement with servo outputs off. Simulation starts at the same pose, named **operator_reference** in the MoveIt **painter** group. The ESP32 counts movement from this manual reference. Measure each servo zero pulse at this pose. Reconnecting to an already referenced board resumes its existing position estimate.
