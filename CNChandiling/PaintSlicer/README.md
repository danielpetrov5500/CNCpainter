# Rotary paint slicer

> **Simulation only, and out of date since 3 December 2026.** The slicer still plans a wrist joint. The current MoveIt model has none (the ESP32 keeps the airbrush level) and the hardware bridge refuses wrist targets, so slicer paths cannot run on the real arm or against the current model until the slicer is reworked. For painting on the real arm use **Paint → Cylinder example** in RobotPainterCNC.

Open **RobotPainterCNC.exe** with the **ESP32 bridge OFF** and wait for RViz.
Open **PaintSlicer.exe** from the project root. Leave the STL field empty for
the off-center cylinder, or use **Browse STL** and enter your measured nozzle
offsets. Click **Preview in RViz** to check the path or **Run in simulation**
to execute it on the simulated controller. PaintSlicer.exe bundles the slicer
and kinematics and uses the launcher’s existing MoveIt installation.

For command-line use, run the cylinder demo from PowerShell in the project root.

~~~powershell
& .\CNChandiling\PaintSlicer\Run-Slicer.ps1
~~~

The slicer attaches an 8 mm off-center virtual cylinder to the table in the
MoveIt planning scene, checks the poses, and publishes an animated trajectory
to RViz. Add `--demo --execute` to have MoveIt first plan an approach to the
start and then run the pass on the simulated controller. `--offline` checks
the geometry without a ROS session.

## Use your own STL

~~~powershell
& .\CNChandiling\PaintSlicer\Run-Slicer.ps1 --stl 'D:\path\figurine.stl' --tool 0 12.686 0 0 --start-mm 85 --end-mm 95 --rise-mm 5 --distance-mm 40 --rpm 3
~~~

- STL coordinates are in millimeters. Orient it the way the print will sit
  on the table. The slicer puts its lowest point at tabletop height and
  preserves its XY coordinates. Use `--xy-mm X Y` to adjust the mounting
  position from the STL origin.
- Replace the four example `--tool` values with the nozzle's measured X/Y/Z
  displacement from the CAD holder bore and spray pitch at the CAD zero pose.
  In the example, `DY=12.686` puts the modeled nozzle on the table center plane.
  The demo uses a virtual nozzle at the bore.
- Start and end heights refer to where the spray ray crosses the table’s
  X=0 plane. With horizontal spray, that is the height hit on the part.
  Rise is millimeters per revolution. Use the measured spray band and desired
  overlap to choose it. `--pitch-deg` can tilt the spray up or down up to 25°.
- Pass `--domain` from the launcher log if you have multiple launcher sessions.
  Re-running the slicer replaces its figurine in the current planning scene.

Each positive table angle has a timestamp and a matching shoulder, elbow and
wrist target. The slicer finds the first mesh surface along the spray ray,
offsets the nozzle by the chosen distance, and checks the distance at three
interpolation points per segment. MoveIt checks mesh collisions at the
waypoints and midpoints. This is a single side pass at one pitch. A missed
surface, unreachable pose, excessive sampled error, or collision stops the
pass with its table angle when available. Coverage under overhangs and physical
airbrush geometry are outside this preview. There is no spray output.
