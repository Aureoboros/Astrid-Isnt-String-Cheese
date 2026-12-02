# Custom BIOBUZZ Limelight field map

## Supplied hive-flat maps

The two files supplied from `~/StudioProjects` are archived unchanged in
[source_maps](../config/limelight/source_maps/). Red contains IDs **30–37**;
Blue contains **38–45**. Both use `apriltag3_36h11_classic`, 82.5 mm black-square
size and 1.075 m (42.32 in) tag-center height. Tag X coordinates are ±0.32 m
(12.60 in); Y coordinates range from -0.4885 to +0.4885 m (-19.23 to +19.23 in)
across the combined map. These are source values, not independently measured data.

[BIOBUZZ_HiveFlat_Combined.fmap](../config/limelight/BIOBUZZ_HiveFlat_Combined.fmap)
contains **all 16 tags** so one pipeline can localize from either hive. The source
files declare 17.5482504 × 8.0519016 m field dimensions (57.57 × 26.42 feet), which
do not match the project's 12 × 12-foot FTC field. The combined file changes only
those dimensions to 3.6576 × 3.6576 m and merges the fiducials; it preserves every
tag transform, family, ID and size exactly. Rebuild it with:

```bash
python3 tools/field_map/combine_fmaps.py --overwrite
```

Use this supplied-map artifact rather than the blank measurement CSV below.
Before using its absolute poses, confirm the source map's origin and axes match
Pedro: field center, +X toward Blue, +Y away from the audience. Changing field
dimensions does **not** correct a mismatched coordinate frame. The supplied tag
rotations are preserved without interpreting or converting their local axes.
Their accuracy and the camera's acceptance of the map require an on-device check.
Confirm this is the appropriate **HiveFlat** state for the physical hive; after
it tips, affected tag transforms will no longer describe that hive.

Upload the **combined** file using pipeline 0's Field Map File control. Its 82.5 mm
size exactly matches `RobotConfig.Localization.APRILTAG_SIZE_MM` (82.5 mm).
Keep the pipeline slider at 82.5 mm; do not use the old 165.1 mm setting. Check known robot placements
before pressing A and enabling bumper navigation. The source maps are not embedded
into the Android app or uploaded to the camera automatically.

## Custom measurements alternative

The generator is [build_fmap.py](../tools/field_map/build_fmap.py). It writes a
Limelight `.fmap` with `fieldlength`, `fieldwidth` and a `fiducials` list. Each
entry contains its ID, `apriltag3_36h11_classic` family, black-square size in millimeters,
and a flattened row-major 4-by-4 tag-to-field transform with translation in meters.
Confirm the Limelight UI accepts the generated map and displays the intended tag
placements before using the A reset for navigation.

## Data still needed

[biobuzz_tag_measurements.csv](../config/limelight/biobuzz_tag_measurements.csv)
starts with **42 and 45**, the IDs actually detected on your camera. Position and
orientation columns are blank because no independent physical measurements have
been supplied for this CSV. The archived maps above are a separate source.
The included size is 82.5 mm expressed in inches (~3.24803), matching the uploaded
map and robot setting; verify your physical black square. The generator does not infer tag coordinates from robot
waypoints or from relative camera ranges when the robot's absolute pose is unknown.

Fill each retained row with measured values, then set `verified` to `true`.
Remove an unmeasured row if you want to generate a map containing only the tags
you measured. Add rows for any other measured tags. IDs must be unique.

| CSV column | Meaning |
| --- | --- |
| `id` | Printed tag ID |
| `x_inches` | Tag center relative to field center; positive toward Blue / column F |
| `y_inches` | Tag center relative to field center; positive away from audience / row 6 |
| `z_inches` | Tag center above the floor |
| `roll_deg`, `pitch_deg`, `yaw_deg` | Tag orientation, **not camera mount angles** |
| `size_inches` | Black-square edge length; excludes surrounding white paper |
| `verified` | `true` after physically verifying the row |

For upright tags, roll and pitch are zero. Yaw describes the outward normal of
the printed face: 0° faces +X, 90° faces +Y, 180° faces -X, 270° faces -Y.
At zero orientation, local +X points outward from the printed face and local +Z
points up. Rotations use `Rz(yaw) * Ry(pitch) * Rx(roll)`; positive pitch tilts the
outward normal downward. A leaning tag needs its actual tilt rather than zero.

The field spans -72 to +72 inches in X/Y. Convert wall measurements explicitly:
X = distance from the Red inside wall - 72; Y = distance from the audience inside
wall - 72. Z and X/Y refer to tag centers, not their corners or the hive frame.

## Hive state matters

Hive tags change position/orientation when a hive tips. Measure and label the
hive state for this map; use its absolute pose only while the physical tags match
those measurements. A staged-hive map can support direct TeleTourney initialization
before tipping. It cannot establish a correct pose from those same tags after they
move. Fixed, accurately surveyed tags are preferable for an absolute reference.
Our five-frame stability check can reject noise, but cannot detect every systematic
error caused by a stale map. Pinpoint remains the positioning source between resets.

## Generate and upload

From the project directory:

```bash
python3 tools/field_map/build_fmap.py
```

The output is `config/limelight/BIOBUZZ_CUSTOM.fmap`. Blank/unverified/nonfinite
measurements produce an error and no map. Existing output is preserved unless
you explicitly use `--overwrite`. Run the offline checks with:

```bash
python3 -m unittest discover -s tools/field_map -p 'test_*.py' -v
```

In Limelight pipeline 0, use **MegaTag Field-Space Localization Setup → Field Map
File** to upload the generated file. Keep ID filters clear and tag size consistent
with your measurements. Check the map's 3D view and visible IDs. While a mapped
tag is visible, `/results` should report `botpose_tagcount > 0` and a robot `botpose`.
Verify X/Y/heading against multiple known robot placements before bumper navigation.
The map should use the same field-center frame as Pedro; do not apply another
alliance mirror or a 72-inch translation to its measurements.

In TeleTourney, press A while stationary and wait for **Field frame known: true**.
The new field-pose and camera diagnostics explain any rejected reset. Upload is
manual; this generator does not change the camera or enable robot movement.
