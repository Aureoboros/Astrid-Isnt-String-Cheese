# Blue auto positions

Current OpMode: **BIOBUZZ: Blue 4 Batches + Park**. Start box: `BLUE_E6_FAR`, right edge aligned while facing into the field.
Coordinates are the robot center in inches from field center `(0, 0)`. +X points
toward the Blue side; +Y points away from the audience. Heading 0° faces +X,
90° faces +Y, 180° faces −X, and −90° faces the audience (−Y).

![Current bumper, pickup and park targets for both alliances](BUMPER_HIVE_POSITIONS.png)

| Position | X (in) | Y (in) | Heading |
| --- | ---: | ---: | ---: |
| Blue start | 33 | 63 | −90° |
| Garden pickup | 57 | 60 | 90° |
| Hive side 1, batches 1 and 2 | 16 | 45 | −90° |
| Flower 1 pickup | 52.93 | 24 | 0° |
| Hive side 2, batches 3 and 4 | 16 | −45 | 90° |
| Flower 2 pickup | 24 | −52.93 | −90° |
| Park | 61 | −48 | 0° |

Sequence: start → hive side 1 → garden → hive side 1 → flower 1 → hive side 2
→ flower 2 → hive side 2 → park. The dashed route includes approach and retreat
waypoints; do not drive straight between all named destinations.

Garden transit: `(16, 45, −90°)` → `(44, 45, −90°)` → **turn in place**
to `(44, 45, 90°)` → `(44, 52, 90°)` → `(57, 52, 90°)` → `(57, 60, 90°)`.
Garden pickup advances three inches to Y=60 (`GARDEN_PICKUP_STANDOFF_INCHES = 0`).
Intake runs for at most two seconds across final creep and hold, then auto
continues from the actual pose; no four-pollen pickup count is guaranteed.
The initial strafe is 28 inches left relative to the robot at heading −90°.
The return also separates strafing and the half turn.

Start Y = 63 assumes the configured 18-inch robot length: 72-inch half-field
minus 9-inch robot half-length. All destinations are programmed robot-center
poses, not flower, garden or tag centers. The gray hive rectangle is the nominal
frame outline used in the movement simulation; the figure is not field CAD.

Current `DRY_RUN = false`: movement uses Pedro/Pinpoint; intake, gate, shooter and
Limelight are enabled. Flower creeps are 8 in; nominal front-to-wall clearance is
10.07 in from robot front (4.57 in from the deployed 5.5-in arm tip) with the 18-in footprint and zero added intake reach. Source coordinates
are in `HiveAutoRoute`, `PreloadedHiveAutoRoute` and `PreloadedHiveAutoConfig`.

Download the [current PNG](BUMPER_HIVE_POSITIONS.png). The older
`media/BLUE_AUTO_POSITIONS.png` / `.svg` files predate this flower geometry change.
