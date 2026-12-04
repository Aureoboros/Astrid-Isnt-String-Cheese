# Blue auto positions

Current OpMode: **BIOBUZZ: Blue 4 Batches + Park**. Start preset: `BLUE_E6_FAR`.
Coordinates are the robot center in inches from field center `(0, 0)`. +X points
toward the Blue side; +Y points away from the audience. Heading 0° faces +X,
90° faces +Y, 180° faces −X, and −90° faces the audience (−Y).

![Blue autonomous programmed positions and heading arrows](media/BLUE_AUTO_POSITIONS.png)

| Position | X (in) | Y (in) | Heading |
| --- | ---: | ---: | ---: |
| Blue start | 36 | 63 | −90° |
| Garden pickup | 60 | 57 | 90° |
| Hive side 1, batches 1 and 2 | 12.75 | 40 | −90° |
| Flower 1 pickup | 54 | 24 | 0° |
| Hive side 2, batches 3 and 4 | 12.75 | −46 | 90° |
| Flower 2 pickup | 24 | −58 | −90° |
| Park | 61 | −48 | 0° |

Sequence: start → hive side 1 → garden → hive side 1 → flower 1 → hive side 2
→ flower 2 → hive side 2 → park. The dashed route includes approach and retreat
waypoints; do not drive straight between all named destinations.

Garden transit: `(12.75, 40, −90°)` → `(44, 40, −90°)` → **turn in place**
to `(44, 40, 90°)` → `(44, 52, 90°)` → `(60, 52, 90°)` → `(60, 57, 90°)`.
The pickup now stops three inches back from the original garden pose to account
for stored nectar depth (`GARDEN_PICKUP_STANDOFF_INCHES = 3`).
The initial strafe is 31.25 inches left relative to the robot at heading −90°.
The return also separates strafing and the half turn.

Start Y = 63 assumes the configured 18-inch robot length: 72-inch half-field
minus 9-inch robot half-length. All destinations are programmed robot-center
poses, not flower, garden or tag centers. The gray hive rectangle is the nominal
frame outline used in the movement simulation; the figure is not field CAD.

Current `DRY_RUN = true`: movement uses Pedro/Pinpoint, shooting and pickups are
simulated, and Limelight is not initialized. Source coordinates are in
`navigation/PreloadedHiveAutoRoute.java`, `navigation/HiveAutoRoute.java`,
`navigation/BiobuzzFieldMap.java`, and `config/PreloadedHiveAutoConfig.java`.

Download the [PNG](media/BLUE_AUTO_POSITIONS.png) or [SVG](media/BLUE_AUTO_POSITIONS.svg).
