# CNC painter kinematic model

Distances are millimeters. The origin is the center of the turntable's top face. Axes match the STEP export, with +X from the shoulder toward the table, +Z up and +Y along the arm shafts. The two shoulder servos drive one joint. The table rotates the workpiece independently of the three arm joints.

| Feature in the exported pose | X | Y | Z |
|---|---:|---:|---:|
| Turntable center, top face | 0 | 0 | 0 |
| Shoulder shaft axis | −213.594 | along Y | 26.150 |
| Elbow shaft axis | −153.263 | along Y | 135.957 |
| Wrist output shaft axis | −67.197 | along Y | 172.091 |
| Holder bore center at wrist height | −67.197 | −12.686 | 172.091 |

The shoulder and elbow centers come from the 5.22 mm radius shaft features. The wrist center comes from the 2.5 mm radius geared output shaft, which is eccentric to the wrist motor casing. The table datum comes from the 120 mm radius disk and its top face. The holder bore runs vertically in the exported pose. Its cylindrical surface locates the tool laterally. The supplied solids do not establish the installed nozzle tip or spray direction.

## Using the model

Run `python model.py` for the exported pose. Python 3.8+ suffices. The first joint is the shoulder-to-elbow heading above +X. The second is the elbow bend relative to the upper arm. The third is the holder rotation relative to the forearm, with its indexing chosen to give a total holder angle of zero in the exported pose. Positive arm angles rotate +X toward +Z (about −Y). These geometric angles require calibration to motor commands.

Measure the tip displacement **from the holder bore center at wrist height** along the machine X, Y and Z axes with the arm in the exported pose. Measure the spray elevation in that pose, using +X as 0° and −Z as −90°. Supply those four values to `Tool(dx, dy, dz, pitch_zero)`. A lateral component of spray direction would require a 3D direction-vector extension. The origin of the tool can be checked before mounting the brush with the bore reference used below.

```python
from model import CAD_JOINTS, Tool, forward, inverse, table_to_machine

reference = Tool(0, 0, 0, -90)  # bore origin, illustrative downward axis
point, pitch = forward(CAD_JOINTS, reference)
x, y, z = point
jog_solutions = inverse((x + 10, y, z + 5), pitch, reference)
paint_solutions = inverse(point, 0, reference, pitch_window=(-25, 25))
surface = table_to_machine((10, 20, 30), 90)  # (-20, 10, 30)
```

For a registered figurine, first express each surface point in the table frame at table zero. Rotate it with the table. For standoff d and planar spray elevation p, the target tip is the rotated surface point minus d times (cos p, 0, sin p). Because the nozzle moves in a plane, the rotated target must match the tool's fixed Y. For example, with the tip on the bore centerline, a point less than 12.686 mm from the turntable axis cannot enter the spray plane at any table angle. This concerns the spray centerline, independently of the spray footprint.

Inverse kinematics returns geometric candidates. Before commanding hardware, select a continuous branch that meets measured joint limits (including both shoulder servos), confirm clearances along the move, and calibrate motor zeros, signs, and steps or pulse widths. The STEP snapshot supplies geometry only.
