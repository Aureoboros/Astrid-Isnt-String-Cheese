# Custom BIOBUZZ Limelight field map

## Current field frame: Blue hive at +X

Upload [`BIOBUZZ_OfficialAxes_RaisedBlue.fmap`](../config/limelight/BIOBUZZ_OfficialAxes_RaisedBlue.fmap)
to pipeline 0 for the current raised Blue-panel test. The **source** maps use
+X toward the audience and +Y toward Blue. They were rotated clockwise 90°:
**new X = old Y; new Y = −old X**. Both translations and tag orientations rotate;
height, 82.5-mm size and mutual distances are preserved. Blue tag 44 is now
**(10,14,49) inches**, converted from the measured source-frame (−14,10,49).

`BIOBUZZ_OfficialAxes_HiveFlat.fmap` is the supplied flat-state map in the same
axes. Other panels in the raised-Blue output retain their source-state geometry;
this is an axes correction, not validation of every live hive state or measurement.
Do not use flat geometry to claim absolute pose from a tipped/raised panel.

```bash
python3 tools/field_map/orient_fmap.py --overwrite
python3 tools/field_map/orient_fmap.py \
  --input config/limelight/BIOBUZZ_HiveFlat_Combined.fmap \
  --output config/limelight/BIOBUZZ_OfficialAxes_HiveFlat.fmap --overwrite
```

Deploy the updated app with the new bumper coordinates and upload the new fmap
separately. Camera mounting offsets remain robot-relative and are unchanged.
The runtime does not rotate map outputs again. Heading 0° is +X toward Blue;
viewing tag 42 does not establish heading zero. Standalone TeleTourney must
physically face +X before Play. The old artifacts/readings below are historical
source-frame diagnostics, not current upload instructions. Verify current
coordinates at known poses before relying on absolute A-reset navigation.

The symmetry-based Red counterpart is
[`BIOBUZZ_OfficialAxes_RaisedRed.fmap`](../config/limelight/BIOBUZZ_OfficialAxes_RaisedRed.fmap).
It applies the measured raised-Blue panel angle, height and spacing to the
physically observed raised Red IDs 30–33, leaving the Blue hive flat. The Blue
42–45 panel is rotated 180 degrees into Red 30–33, then shifted by the common
X/Y offset measured from a robot at (-12,-48,90°) and all four `t6t_rs`
translations. The Red panel center correction is approximately (-1.50,-1.83)
inches from perfect rotational symmetry. This retains 30-degree/49-inch geometry
while anchoring X/Y to the observed Red frame.

For one upload containing both initially raised, opposite-corner panels, use
[`BIOBUZZ_OfficialAxes_RaisedBoth.fmap`](../config/limelight/BIOBUZZ_OfficialAxes_RaisedBoth.fmap).
It has Blue 42–45 and the physically observed Red 30–33 raised, both at the same
30-degree face angle and 49-inch tag-center height. Blue 38–41 and Red 34–37
remain at the supplied flat-state geometry. This is also symmetry-derived and
must be checked against both physical hives before absolute localization use.


## Historical source-frame raised Blue panel: measured tag 44 and corrected tag axes

The preserved source-frame diagnostic artifact is
[BIOBUZZ_RaisedBlue_Measured44_TRIAL.fmap](../config/limelight/BIOBUZZ_RaisedBlue_Measured44_TRIAL.fmap).
Tag 44's measured center is **(-14, 10, 49) inches** and the panel is **30 degrees
to the floor**, with the hive raised. Size remains 82.5 mm and field center stays
(0, 0). No software pose offset is added and bumper coordinates are unchanged.

The corrected generator uses local **+X as the printed-face normal**. It retains
the downward-facing side of the supplied flat panel: for Blue tags 42-45 the
normal becomes (-0.5, 0, -0.8660254), facing a camera below the panel. This is a
30-degree plane slope. Verify which side faces the camera in the 3D preview.

Tags 42, 43 and 45 use the source panel spacing relative to measured tag 44;
these are inferred centers, not separately measured positions:

| ID | X (in) | Y (in) | Z (in) |
| --- | --- | --- | --- |
| 42 | -14 | 19.252 | 49 |
| 43 | -14 | 15.512 | 49 |
| 44 | -14 | 10 | 49 |
| 45 | -14 | 6.260 | 49 |

The map starts from the supplied combined source, not the old empirical aligned
map. Other faces retain unverified source geometry. The old global -15.4/-11.5
translation is not applied to this measured candidate.

```bash
python3 tools/field_map/tilt_fmap.py \
  --output config/limelight/BIOBUZZ_RaisedBlue_Measured44_TRIAL.fmap \
  --face-angle-deg 30 --tag-height-inches 49 --ids 42 43 44 45 \
  --anchor-id 44 --anchor-x-inches -14 --anchor-y-inches 10 --overwrite
```

**This is not yet a validated localization fix.** The saved, unsnapped tag-44
frame reproduces the old map position (-63.05, 4.14, 2.75) inches. Applying that
same camera-relative pose to the measured candidate instead gives approximately
(-21.23, 15.66, -8.58) inches. That conflicts with the robot at (-39, 7) and on the
floor: a corrected map alone cannot make that observed single-tag orientation
consistent. Do not add another translation to hide the mismatch. Camera pose
ambiguity, mount calibration, physical angle and tag layout remain to check.

For reproduction of the historical diagnostic only, this trial was used in pipeline 0; keep **Snap Robot to
Floor = No**, show several measured-panel tags, center the turret at 0.2, keep
the robot still at a measured pose, and capture fresh `/results`. A may reject
frames with invalid height/tilt; do not bypass those checks. A stable reading on
the floor must match physical X/Y/heading before using bumper navigation.

## Tournament MegaTag2 reset with known Pinpoint heading

TeleTourney now initializes standalone yaw from a physically confirmed **+X / 0°
start before Play**, then sends current Pinpoint field yaw to Limelight on a
background worker. Both tournament modes use MegaTag2 `botpose_orb` translation
with independent Pinpoint heading for A and idle centered-camera corrections.
A keeps yaw instead of replacing it with normal-MegaTag camera yaw. Auto handoff
headings and TeleOpTourney's selected field-start headings are retained.

No pose is accepted until an orientation send succeeds and a newer matching
camera frame arrives. Unknown/stale heading, disconnection and Pinpoint faults
block the pose. Deploy the updated app for this behavior; map upload alone does
not enable it. Ordinary Limelight diagnostic modes retain their normal-MegaTag
source unless they explicitly supply a known field heading.

The last recorded raw normal-MegaTag estimate was approximately (-80.69, -4.85,
26.02) inches, pitch 40.68 degrees; MegaTag2 was (-45.27, 9.40), with its input yaw
0 degrees. The measured robot was (-39, 7). The latter is closer but still about
6.7 inches off. Verify physical accuracy after deployment; this change does not
claim to eliminate map/mount/calibration errors. See
[heading and reset procedure](TOURNAMENT_CONTROLS.md#megatag2-and-the-independent-heading-reference).

## Earlier empirical alignment (superseded diagnostic)

The preserved [BIOBUZZ_FieldAligned.fmap](../config/limelight/BIOBUZZ_FieldAligned.fmap)
was the earlier calibration candidate. It is superseded for the raised Blue
panel by the measured-geometry trial above; do not use its fixed offset to
compensate for tag orientation errors. The earlier reference history follows.
It is based on the 30° / 49-inch trial for tags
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

Historical reproduction only; this recreates the superseded empirical artifact:

```bash
python3 tools/field_map/align_fmap.py --x-offset-inches -15.4 --y-offset-inches -11.5 --overwrite
```

The earlier alignment was supported only along the two reported +X reference
placements. Later readings at other placements disproved it as a general
calibration. Use the measured-geometry diagnostic above, retaining physical
field center, and verify pose accuracy before navigation. No software offset
should be added to compensate for the old map.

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

The old trial incorrectly treated local +Z as the printed-face normal. Limelight's
fmap tag normal is local +X. Its actual normal was (-0.8660254, 0, -0.5), a
60-degree face-to-floor slope, not the intended 30 degrees. Keep this artifact
only for reproducing earlier readings; `tilt_fmap.py` now writes a differently
named corrected trial and does not replace it or the old aligned map.

The selected cluster now uses the reported **49-inch** center height instead of
the source map’s 42.32 inches. X/Y remain source values; a tilted panel may also
change its horizontal position. This script is not a hinge/whole-hive kinematic
model. Verify actual X/Y centers and the approximate panel angle before finalizing.
Do not extrapolate this one panel's measured state to the other hive/faces.

Generate the corrected, unanchored diagnostic from the original combined map
(the measured tag-44 command above is preferred):

```bash
python3 tools/field_map/tilt_fmap.py --face-angle-deg 30 --tag-height-inches 49 --ids 42 43 44 45 --overwrite
```

For a diagnostic, upload the newly generated corrected trial `.fmap` in pipeline 0's Field Map File control, keep the slider at
82.5 mm, and test while only the measured cluster supplies the mapped pose. At a
physically known robot-center location such as (-41, 13) inches, with neutral drive
and the turret measurement centered, press A and compare the resulting X/Y/heading
with the physical pose. Capture fresh `/results` at that same placement. Compare
multiple locations before bumper navigation; one successful pose does not prove
other faces or hive states are modeled correctly. The prior normal and MegaTag2
estimates disagreed by about 40 inches in X. Tournament modes now select MegaTag2
with independent Pinpoint yaw; other modes require an explicit independently
aligned heading before using this source.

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
the printed face: 0° faces +X, 90° faces +Y, 180° faces -X, −90° faces -Y.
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


For calibration in TeleTourney, use `Last applied A pose` at each known physical
position. Live raw `/results` after A can come from a panning camera: those
coordinates are withheld from pose corrections until the centered mount gate is
ready. The telemetry label explicitly marks that state instead of showing an
unusable raw estimate as the current field measurement.
