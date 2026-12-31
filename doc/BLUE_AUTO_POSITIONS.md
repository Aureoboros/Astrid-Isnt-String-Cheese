# Blue auto positions

Current OpMode: **BIOBUZZ: Blue 2 Tips + Park**. Start box: `BLUE_E6_FAR`, right edge aligned while facing into the field.
Coordinates are the robot center in inches from field center `(0, 0)`. +X points
toward the Blue side; +Y points away from the audience. Heading 0° faces +X,
90° faces +Y, 180° faces −X, and −90° faces the audience (−Y).

![Current Blue two-tip autonomous path](media/BLUE_AUTO_POSITIONS.png)

| Position | X (in) | Y (in) | Heading |
| --- | ---: | ---: | ---: |
| Blue start | 33 | 63 | −90° |
| Garden pickup | 57 | 60 | 90° |
| Hive side 1, preloaded batch | 16 | 45 | −90° |
| Hive side 2, garden and flower-2 batches | 16 | −45 | 90° |
| Flower 2 pickup | 24 | −52.93 | −90° |
| Park: near side | 61 | −24 | 0° |

Sequence: start → hive side 1 → garden → hive side 2 → flower 2 → hive side 2
→ park. The dashed route includes approach and retreat
waypoints; do not drive straight between all named destinations.

Garden transit: `(16, 45, −90°)` → `(44, 45, −90°)` → **turn in place**
to `(44, 45, 90°)` → `(44, 52, 90°)` → `(57, 52, 90°)` → `(57, 60, 90°)`.
Garden pickup advances three inches to Y=60 (`GARDEN_PICKUP_STANDOFF_INCHES = 0`).
Intake runs for at most two seconds across final creep and hold, then auto
continues from the actual pose; no four-pollen pickup count is guaranteed.
The initial strafe is 28 inches left relative to the robot at heading −90°.
The garden exit retreats to the outer corridor before crossing to hive side 2.

Start Y = 63 assumes the configured 18-inch robot length: 72-inch half-field
minus 9-inch robot half-length. All destinations are programmed robot-center
poses, not flower, garden or tag centers. The gray hive rectangle is the nominal
frame outline used in the movement simulation; the figure is not field CAD.

Current `DRY_RUN = false`: movement uses Pedro/Pinpoint; intake, gate, shooter and
Limelight are enabled. Flower creeps are 8 in; nominal front-to-wall clearance is
10.07 in from robot front (4.57 in from the deployed 5.5-in arm tip) with the 18-in footprint and zero added intake reach. Source coordinates
are in `HiveAutoRoute`, `PreloadedHiveAutoRoute` and `PreloadedHiveAutoConfig`.

Download the [current Blue path PNG](media/BLUE_AUTO_POSITIONS.png), or view the
[combined Red/Blue path](media/BIOBUZZ_TWO_TIP_PATH.png). The `.svg` file is retained
as an older historical diagram. Regenerate current PNGs with
`python tools/diagrams/two_tip.py` after building TeamCode.
