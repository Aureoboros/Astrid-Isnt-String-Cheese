# Bumper, pickup and parking positions

![Blue and Red bumper, pickup and parking targets](BUMPER_HIVE_POSITIONS.png)

Coordinates are field-center inches and describe the **robot center**. Heading
0° points toward +X; 180° points toward −X. The audience is toward −Y.

| Alliance | Physical left bumper: X, Y, heading | Physical right bumper: X, Y, heading |
| --- | --- | --- |
| Blue | −45, 16, 0° | 45, 16, 180° |
| Red | 45, −16, 180° | −45, −16, 0° |

## Autonomous pickup and park targets

| Target | Red: X, Y, heading | Blue: X, Y, heading |
| --- | --- | --- |
| Garden pickup | −60, −57, −90° | 60, 57, 90° |
| Flower 1 pickup | −54, −24, 180° | 54, 24, 0° |
| Flower 2 pickup | −24, 58, 90° | 24, −58, −90° |
| Park | −61, 48, 180° | 61, −48, 0° |

Flower/garden markers show the **programmed robot-center position during pickup**,
including the configured depth/reach/standoff adjustments. They are not measured
flower or garden centers. These targets come from the primary Red/Blue four-batch
autonomous routes. Backup autos share the garden, flower 1 and park targets;
they do not visit flower 2.

Left bumper selects turret 0.24; right bumper selects 0.16 in both tournament modes.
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
| Garden | Figures 9-2/9-3 pp.65–66; §10.3.1 p.83 | Red garden is at A1 / audience-left corner; blue at F6 / far-right corner. Current pickup targets (−60,−57,−90°) and (60,57,90°) approach the corresponding garden. Official garden strip is approximately 23 × 2 in; robot-center stand-off/reach is team-tuned. |
| Flower 1 | Figures 9-2/9-5 pp.65/67 | Red route approaches the left-wall flower at nominal seam Y=−24; blue approaches the right-wall flower at Y=24. Current targets (−54,−24,180°) and (54,24,0°) line up with those nominal wall anchors. |
| Flower 2 | Figures 9-2/9-5 pp.65/67 | Red route approaches the far-wall flower at nominal seam X=−24; blue the audience-wall flower at X=24. Current targets (−24,58,90°) and (24,−58,−90°) line up with those nominal wall anchors. |
| Parking | Figures 9-2/9-3 pp.65–66; §10.5.4 p.90 | Red loading zone lies in A5; blue in F2. Approximately 11 in deep into the field and 23 in along the wall. Park (−61,48,180°) / (61,−48,0°) is the nominal inner corner, based on 24-in seams and 11-in depth. PARK requires part of the robot within the zone, not its center at a particular coordinate. |
| Bumper destinations | Current `HiveAutoRoute` | The manual prescribes no shooting robot poses or turret presets. Current ±45 X, ±16 Y endpoints remain team-selected, not officially verified shooting positions. They are not the hive centers. |

The amber diamonds in the updated PNG denote **nominal flower wall/seam anchors**,
not flower centers. Colored tape regions are approximate: the manual says their
width is set by tile seams, and actual tape and field tolerances matter. Pickup
headings point toward the corresponding wall. Matching the nominal axis does not
prove intake reach or successful collection.

The configured **6-inch flower depth correction is our tuning value**. It is not
an official dimension quoted from TU06: §9.7 p.72 / Figure 9-12 p.73 specify a
retrieval opening approximately **3.57 inches deep** and **3.55 inches high**.
Those are opening dimensions, not a substitute robot-center pickup distance.

For an 18 × 18-in robot at the shown cardinal headings, the bumper endpoints
keep the nominal robot footprint outside the centered frame-base rectangle.
That does not certify collision clearance from cell overhangs or the entire
approach route. At the nominal parking corner, the 18-in footprint overlaps the
loading zone; actual tape placement and final pose still determine PARK.

### Limelight map does not yet agree with this audience-oriented frame

Figure 9-17 p.77 places **Blue IDs 42–45** on the far-side cell of the **blue
hive in +X**. Our measured trial
[`BIOBUZZ_RaisedBlue_Measured44_TRIAL.fmap`](../config/limelight/BIOBUZZ_RaisedBlue_Measured44_TRIAL.fmap)
instead puts those IDs at **X=−14 inches**, including measured tag 44 at
(−14,10,49). That is inconsistent with the manual's layout when interpreted in
our declared +X-right coordinate frame. The field may have been measured in a
different orientation; this check does not determine the correct transformation.

`LimelightFieldPose` uses raw centered map X/Y converted from meters to inches;
it does not rotate that frame into the manual's orientation. Consequently, a
successful A reset does **not** establish that the bumper coordinates refer to
the right physical places. The map's axes, tag placements and independent field
heading must agree with the same audience-oriented frame before this can be
certified. No motor commands, route coordinates, bumper assignments, heading
conventions or Limelight maps were changed during this review.
