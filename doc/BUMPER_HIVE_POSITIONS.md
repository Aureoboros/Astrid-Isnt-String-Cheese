# Bumper, pickup and parking positions

![Blue and Red bumper, pickup and parking targets](BUMPER_HIVE_POSITIONS.png)

Left/right labels follow the alliance players' viewpoint beside their garden:
physical LB uses the former RB route and turret preset, and physical RB uses the former LB.
Both gamepads and both tournament modes use this mapping.

Coordinates are field-center inches and describe the **robot center**. Heading
0° points toward +X; 180° points toward −X. The audience is toward −Y.

| Alliance | Physical left bumper: X, Y, heading | Physical right bumper: X, Y, heading |
| --- | --- | --- |
| Blue | 16, −45, 90° | 16, 45, −90° |
| Red | −16, 45, −90° | −16, −45, 90° |

## Autonomous pickup and park targets

| Target | Red: X, Y, heading | Blue: X, Y, heading |
| --- | --- | --- |
| Garden pickup | −57, −57, −90° | 57, 57, 90° |
| Flower 1 pickup | −52.93, −24, 180° | 52.93, 24, 0° |
| Flower 2 pickup | −24, 52.93, 90° | 24, −52.93, −90° |
| Park | −61, 48, 180° | 61, −48, 0° |

Flower/garden markers show the **programmed robot-center position during pickup**,
including the configured depth/reach/standoff adjustments. They are not measured
flower or garden centers. These targets come from the primary Red/Blue four-batch
autonomous routes. Backup autos share the garden, flower 1 and park targets;
they do not visit flower 2.

Left bumper selects turret 0.16; right bumper selects 0.24 in both tournament modes.
The arrows show final heading. Hive silhouettes now follow the manual: red is
on the left (−X), blue on the right (+X), and each hive has a cell on its +Y and
−Y end. Their individual silhouettes and centers remain schematic. The dashed
frame rectangle uses the manual's nominal 49.46 × 38.95-inch base dimensions. The image
shows final targets rather than the outer-corridor approach waypoints.

Bumper targets come from `HiveAutoRoute.leftHiveApproach()` / `rightHiveApproach()`;
servo presets come from `CameraPanConfig`. Pickup and park targets are evaluated
from `PreloadedHiveAutoRoute` and `PreloadedHiveAutoConfig` by
`tools/diagrams/FieldDiagramData.java`. The Swift renderer uses those actual
compiled endpoints. **Build TeamCode after changing source definitions**, then
regenerate the PNG from the repository root:

```bash
swift tools/diagrams/bumper_positions.swift
```


## Check against the supplied official manual — December 5, 2026

Reviewed [BIOBUZZ Competition Manual TU06](BIOBUZZ_Competition_Manual_TU06.pdf),
whose cover identifies the **2026–2027 FIRST Tech Challenge** season. Page numbers
below are the printed manual pages (also the PDF page numbers). This verifies the
supplied TU06 edition; it does not establish whether a newer Team Update exists.

| Item | Manual evidence | Comparison with our diagram/code |
| --- | --- | --- |
| Field and audience | §9.2 p.64; Figures 9-4/9-5 p.67; §9.5 p.68 | Nominal 144 × 144 in, 24-in tiles, audience at row 1; red on the left. Our field-center origin, +X right and +Y away from the audience agree with this orientation. The numeric origin and heading convention are team choices. |
| Hive placement | Figure 9-2 p.65; §9.6 p.69; Figure 9-17 p.77 | **Previous drawing was wrong:** hives are side by side in X, not one above the other in Y. Red occupies the central C3/C4 area; blue D3/D4. Each hive has two cells along Y. The PNG is corrected. |
| Garden | Figures 9-2/9-3 pp.65–66; §10.3.1 p.83 | Red garden is at A1 / audience-left corner; blue at F6 / far-right corner. Current pickup targets (−57,−57,−90°) and (57,57,90°) approach the corresponding garden. Official garden strip is approximately 23 × 2 in; robot-center stand-off/reach is team-tuned. |
| Flower 1 | Figures 9-2/9-5 pp.65/67 | Red route approaches the left-wall flower at nominal seam Y=−24; blue approaches the right-wall flower at Y=24. Current targets (−52.93,−24,180°) and (52.93,24,0°) line up with those nominal wall anchors. |
| Flower 2 | Figures 9-2/9-5 pp.65/67 | Red route approaches the far-wall flower at nominal seam X=−24; blue the audience-wall flower at X=24. Current targets (−24,52.93,90°) and (24,−52.93,−90°) line up with those nominal wall anchors. |
| Parking | Figures 9-2/9-3 pp.65–66; §10.5.4 p.90 | Red loading zone lies in A5; blue in F2. Approximately 11 in deep into the field and 23 in along the wall. Park (−61,48,180°) / (61,−48,0°) is the nominal inner corner, based on 24-in seams and 11-in depth. PARK requires part of the robot within the zone, not its center at a particular coordinate. |
| Bumper destinations | Current `HiveAutoRoute` | The manual prescribes no shooting robot poses or turret presets. Current ±16 X, ±45 Y endpoints remain team-selected, not officially verified shooting positions. They are not the hive centers. |

The amber diamonds in the updated PNG denote **nominal flower wall/seam anchors**,
not flower centers. Colored tape regions are approximate: the manual says their
width is set by tile seams, and actual tape and field tolerances matter. Pickup
headings point toward the corresponding wall. Matching the nominal axis does not
prove intake reach or successful collection.

The old 6-inch flower correction and cumulative +3/+4-inch reach offsets are
replaced with one shared geometry calculation. With an 18-in robot, the center
stops **19.07 inches from the wall**: half-length 9 + nominal retrieval-opening
depth 3.57 + approach clearance 1 + deployed flower arm 5.5. Both final creeps are 8 inches. The opening
measurement from TU06 pp.72–73 is a **nominal wall-clearance proxy**, not a
certified total flower protrusion; actual intake reach and lower-ring clearance
remain physical tuning measurements. Configured extra reach starts at zero.

For an 18 × 18-in robot at the shown cardinal headings, the bumper endpoints
keep the nominal robot footprint outside the centered frame-base rectangle.
That does not certify collision clearance from cell overhangs or the entire
approach route. At the nominal parking corner, the 18-in footprint overlaps the
loading zone; actual tape placement and final pose still determine PARK.

### Unified Limelight and navigation frame

The supplied source maps used **+X toward the audience and +Y toward Blue**.
They now have separate canonical outputs generated by `tools/field_map/orient_fmap.py`:

- [`BIOBUZZ_OfficialAxes_RaisedBlue.fmap`](../config/limelight/BIOBUZZ_OfficialAxes_RaisedBlue.fmap): use for the current raised Blue-panel test.
- [`BIOBUZZ_OfficialAxes_HiveFlat.fmap`](../config/limelight/BIOBUZZ_OfficialAxes_HiveFlat.fmap): the supplied flat-panel state in the same new axes.

The conversion is a proper clockwise 90° rotation: **new X = old Y, new Y = −old X**.
It rotates tag orientation too, keeping Z, tag size and mutual distances. All
Red IDs 30–37 now lie in −X; Blue IDs 38–45 in +X. Far-side clusters 30–33 and
42–45 have +Y; audience-side clusters 34–37 and 38–41 have −Y (Figure 9-17 p.77).
The previously measured Blue tag 44 (−14,10,49) becomes **(10,14,49) inches**.

After the frame rotation and the player-viewpoint bumper swap, the endpoints are Blue LB **(16,−45,90°)**,
RB **(16,45,−90°)**, with Red mirrored. Turret presets remain LB 0.16 / RB 0.24.
Bumper corridor waypoints use X=±44, Y=±51. Autonomous shooting positions, starts,
gardens and parking were already in the audience-oriented frame and retain their
coordinates; flower pickups now use the shared depth/footprint calculation.

**Deploy the updated Robot Controller app and upload the new `.fmap` to pipeline 0.**
Map files in the repository are not uploaded automatically. `LimelightFieldPose`
continues using raw map X/Y converted from meters to inches; it adds no second
rotation. Standalone TeleTourney must physically face +X before Play. A retains
Pinpoint yaw and resets absolute X/Y. Auto handoff retains actual end pose.

The map conversion fixes coordinate orientation, not hive-state calibration:
other panels retain source geometry, and cells move when tipped. The flat map is
not a map of both live hive positions. Confirm the loaded map matches the viewed
panel's state and verify at known physical poses. Offline tests cover quadrant
placement, proper rotations, preserved distances, mirrored routes, nominal
footprint/frame clearance and full primary/backup simulations; they cannot
validate camera calibration, successful pickup or feeding on the real robot.


For primary and backup autos, flowerServo starts at 0.83, deploys to 0.91 before
each flower approach, and retracts to 0.83 afterward. The 5.5-in extension is
included once in the shown robot-center targets; garden approaches, pickups and retreats use X=±57, three inches farther from the alliance-side wall.

## Shared autonomous and bumper shooting targets

`HiveNavigationConfig.BLUE_BUMPER_X_INCHES=16` and
`BUMPER_SHOOT_Y_INCHES=45` now define both bumper and autonomous shooting poses.
`HiveAutoRoute.firstShootingTarget()` is the right-bumper pose (hive side 1);
`secondShootingTarget()` is the left-bumper pose (side 2). Primary, backup and
legacy hive routes share these targets; the separate `FortyEight` route uses
them too. Backups shoot every batch at side 1. There is no extra auto-only
shooting backoff.

| Alliance | Auto side 1 / right bumper | Auto side 2 / left bumper |
| --- | --- | --- |
| Blue | (16,45,−90°) | (16,−45,90°) |
| Red | (−16,−45,90°) | (−16,45,−90°) |
