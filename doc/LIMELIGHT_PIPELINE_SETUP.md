# Limelight AprilTag pipeline

Pipeline 0 was named `Tag_24`, with `fiducial_idfilters: "20,24"`.
That filter excludes tag 35 even when the browser's detection overlay identifies it.
The pipeline name itself is not a filter.

`AprilTagTracker` now switches to pipeline 0 during INIT, reads its current
configuration, clears `fiducial_idfilters` and `fiducial_locfilters` (when exposed)
to empty strings (all IDs for detection and localization), sets
`fiducial_size` to 82.5 mm (approximately 3.25 inches), and
checks the configuration again. This applies to every OpMode using the tracker.
The update preserves all other settings and does not request `flush=1` (persistent
storage). Do not edit/switch pipelines in the browser concurrently with INIT.
Other camera-side rejection filters are preserved. The localization ID filter is
separate from the detection filter: a tag can be visible but excluded from `botpose`.

`RobotConfig.Localization.LIMELIGHT_API_HOST` must match the camera/server address
in the Control Hub's Limelight hardware configuration. It defaults to `172.29.2.1`,
not the Mac/Hub DHCP client address. If the camera is unreachable, uses an unknown
schema, or has the wrong active pipeline, the update reports failure and existing
tag polling continues. Set `ALLOW_ALL_APRILTAG_IDS` to false to leave both camera ID filters
alone; tag size is still set from `RobotConfig.Localization.APRILTAG_SIZE_MM`.

Run **Test: Limelight** after deploying. Its INIT and running telemetry show
`Pipeline switch` and `AprilTag pipeline config`; expect `ALL IDs, size 82.5 mm
(verified)` or the same settings marked `(already configured)`. The status describes the INIT configuration check,
not continuous monitoring of later browser changes. Keep the display LIVE.
With tag 35 visible, `/results` should contain that ID in `Fiducial` and `v:1`.

For a persistent camera-only fix, clear both the AprilTag detection ID filter and
localization ID filter in the browser,
set tag size to 82.5 mm, and save the pipeline. No robot software deployment is
required for that manual fix.

The supplied pipeline's `fiducial_size` was 165.1 mm (6.5 inches); INIT now corrects
it to 82.5 mm to match the uploaded BIOBUZZ hive-flat field map. Confirm the physical
black-square size matches this value. A size mismatch affects pose/distance scale.
Without calibrated pan enabled, the code preserves camera mount/extrinsics.
Calibrated camera pan updates yaw and lens offsets as described in
[Camera pan setup](LIMELIGHT_PAN_SETUP.md); those settings still require physical calibration.

Unit tests check restricted/already-empty filters, preservation of unrelated
settings and the original configuration, size updates when IDs are already allowed,
the opt-out ID filter, and rejection of invalid sizes or an unexpected schema.
Actual camera HTTP behavior still requires the hardware test above.

## Robot-relative coordinates and mounting validation

For `Fiducial.t6t_rs`, the SDK exposes X right, Y down, Z forward without changing
the axes. `AprilTagTracker` converts meters to inches, then uses
`AprilTagObservation.fromLimelightRobotSpaceInches` to map forward = Z, left = -X,
and height = -Y. Mounting offsets/rotation have already been applied by Limelight;
the code does not apply them a second time. This corrects the previous direct
X/Y/Z labeling in telemetry and all downstream tracking consumers. Do not use this
mapping for field-space odometry or `botpose`, which have different semantics.

The recorded Nov 8 tag-35 frame now yields forward 21.2, left 4.9, height 36.2,
and range 42.3 inches. Range does not change with an axis/sign conversion.
Regression tests cover all six axis directions and the recorded frame.

The confirmed lens height is 17 inches (LL Up = 0.4318 m for a floor-level robot
origin), superseding the earlier 14.8-inch measurement. The browser configuration
also shows LL Forward = 0.0254 m, LL Right = -0.09525 m, and pitch = 45 degrees.
These mounting settings are preserved, not automatically replaced by the code.
The 36.2-inch computed height still disagrees with the reported 15-inch tag-center
height if the tag remains in the same place; verify the physical pitch and offsets.
Fixing the axes alone does not resolve a mounting calibration error.

After deploying, run **Test: Limelight** in LIVE mode with a known tag position.
A centered tag 25 inches ahead and 15 inches above a floor-level robot origin
should report approximately forward 25, left 0, height 15, range 29.2 inches.
Any odometry consistency baseline must be captured again after deploying this fix.

## Resetting without tag 40

A does not select a base tag or require a previous anchor. A stable mapped pose
from any tag in the uploaded map can initialize field position and heading. The
combined hive-flat map contains IDs 30–45. A tag outside that map can still be
detected for aiming, but cannot establish an absolute position by itself.

INIT now clears the separate `fiducial_locfilters` field as well as the detection
ID filter when `ALLOW_ALL_APRILTAG_IDS` is true. This removes a localization-only
restriction such as `40` without changing the uploaded map, mount, or other
pipeline settings. A pipeline that does not expose this optional field keeps its
existing schema. With the field exposed, INIT telemetry includes
`localization ALL IDs`; verification checks both filters. These updates are not
persistent flash writes, so save the corresponding browser settings if needed.

If another mapped tag is visible but A still cannot reset, check `/results` with
tag 40 out of view: `botpose_tagcount` must be positive and `botpose` valid. The
`Limelight field pose data`, `A reset`, and `Camera field measurement` telemetry
separate missing mapped poses, rejected geometry, camera readiness, and unstable
samples. Clear both filters, verify the combined map is loaded in active pipeline
0, and ensure physical hive state matches the map. The five-frame stability and
known-camera-mount requirements still apply. Unit tests cover synthetic resets
from each ID 30–45; actual camera output is needed to confirm the hardware cause.
