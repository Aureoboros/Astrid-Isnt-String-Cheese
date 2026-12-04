# Custom BIOBUZZ Limelight field map

## Map aligned to the measured robot positions

Upload [BIOBUZZ_FieldAligned.fmap](../config/limelight/BIOBUZZ_FieldAligned.fmap)
for the next calibration check. It is based on the 30° / 49-inch trial for tags
42–45, translated **-15.4 inches in X and -11.5 inches in Y**. It preserves the
source trial and applies the same translation to every tag, keeping one common
frame for all IDs. Neither Pedro/Pinpoint field coordinates nor bumper targets
have been shifted; field center remains (0, 0).

The calibration reference provided during the test was:

| Actual robot center (inches) | Old reported pose | Expected aligned pose |
| --- | --- | --- |
| (-42, 11) | (-26.6, 22.5) | (-42, 11) |
| (-30, 11), after 12 inches toward +X | (-14.6, 22.5), confirmed by operator | (-30, 11) |

Offset = actual - reported = (-15.4, -11.5) inches, or (-0.39116, -0.2921) meters.
The map transformation is `T_aligned_tag = Translation(offset) * T_trial_tag`.
Only each tag's field X/Y translation changes: yaw, other rotations, height,
size and spacing are identical to the trial. There is no guessed heading
correction, scale change, or additional offset in robot code. Do not apply the
translation a second time to telemetry or Pedro poses.

Rebuild the calibrated artifact from the preserved, unaligned trial:

```bash
python3 tools/field_map/align_fmap.py --x-offset-inches -15.4 --y-offset-inches -11.5 --overwrite
```

Upload this `.fmap` to active pipeline 0's Field Map File control, retain 82.5 mm
tag size, then perform a **new A reset** at the physically measured (-42, 11)
point. Compare the result with actual position, then repeat the +X test and
check another known point displaced in Y. These observations support a fixed
translation over the tested segment; they do not independently verify all tag
faces, every heading, or the tentative 30° geometry. Only tags 42–45 have the
reported 49-inch height/angle adjustment. Other faces retain their original
geometry and require verification in their physical hive state.

OpModes using `AprilTagTracker.getFieldPose()` receive the uploaded map's
aligned field pose through Limelight; Android deployment is not required for this map-only
adjustment. Before bumper navigation, verify a known pose and the selected alliance.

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

## Trial for a tag face 30 degrees above the floor

[BIOBUZZ_BlueFace42_45_30deg_TRIAL.fmap](../config/limelight/BIOBUZZ_BlueFace42_45_30deg_TRIAL.fmap)
is a separate diagnostic candidate based on the reported approximate tag angle.
Only the observed Blue-face cluster **42–45** has changed rotations and tag-center
height (measured **49 inches**, or **1.2446 m**). IDs 30–41, all tag X/Y coordinates,
sizes and field metadata are preserved. Camera pitch remains 45°.
The originals and combined map are not replaced. This is not a verified hive-state
map, and should not be treated as a confirmed localization fix.

The trial assumes the supplied transforms' local **+Z is the printed face normal**.
In the source cluster its normal is horizontal -X. A printed face 30° to the floor
has a normal 60° above horizontal. The trial rotates this cluster about field Y
through each tag center, yielding normal (-0.5, 0, 0.8660254). Verify the orientation
in the Limelight 3D map preview: the printed face must match the physical panel,
including which side faces the robot. The normal-axis convention and geometry are
part of this trial; offline matrix tests alone cannot establish camera correctness.

The selected cluster now uses the reported **49-inch** center height instead of
the source map’s 42.32 inches. X/Y remain source values; a tilted panel may also
change its horizontal position. This script is not a hinge/whole-hive kinematic
model. Verify actual X/Y centers and the approximate panel angle before finalizing.
Do not extrapolate this one panel's measured state to the other hive/faces.

Rebuild after measuring a more accurate face angle (using the original combined
map as input, not a previously tilted output):

```bash
python3 tools/field_map/tilt_fmap.py --face-angle-deg 30 --tag-height-inches 49 --ids 42 43 44 45 --overwrite
```

Upload the trial `.fmap` in pipeline 0's Field Map File control, keep the slider at
82.5 mm, and test while only the measured cluster supplies the mapped pose. At a
physically known robot-center location such as (-41, 13) inches, with neutral drive
and the turret measurement centered, press A and compare the resulting X/Y/heading
with the physical pose. Capture fresh `/results` at that same placement. Compare
multiple locations before bumper navigation; one successful pose does not prove
other faces or hive states are modeled correctly. The prior normal and MegaTag2
estimates disagreed by about 40 inches in X; MegaTag2 is not selected automatically
and requires an independent field-aligned heading before it is usable.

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
