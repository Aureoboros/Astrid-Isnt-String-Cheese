# Tournament controls and absolute pose reset

Both **TeleTourney** and **TeleOpTourney** use this map on either controller.
Buttons act once per press; overlapping presses on both controllers count once.

| Input | Action |
| --- | --- |
| Left stick Y / X | Forward/back / strafe |
| Left / right trigger | Rotate left / right |
| Y | Intake START/HOLD, retaining the selected direction |
| B | Reverse intake direction, retaining RUN/HOLD |
| X | Gate START/HOLD; HOLD captures and holds the stopped encoder position |
| Back | Shoot1 ON/OFF; starts ON at Play, 3200 RPM reverse |
| D-pad up / down | Shooter + / −50 RPM, bounded to 0–6000 |
| D-pad left / right | Pan turret left / right while held; automatic tracking resumes on release |
| A | Absolute MegaTag2 field X/Y reset; retain independently initialized Pinpoint heading |
| Left bumper | Hive waypoint route: Blue (16, −45, 90°); Red (−16, 45, −90°) |
| Right bumper | Hive waypoint route: Blue (16, 45, −90°); Red (−16, −45, 90°) |

The gate starts in HOLD at Play with 80 RPM reverse selected. Its existing jam
recovery remains active while feeding. Selected speeds survive mechanism toggles. Motors remain unpowered during INIT and stop on Driver Station STOP.
Automatic camera tracking runs alongside driving and mechanism controls. Manual
D-pad panning takes priority while held; opposing left/right inputs hold position.
Travel stays within 0.10–0.30, with 0.005 steps every 0.1 seconds. Tournament
gate feeding is fixed at 80 RPM (`RobotConfig.TeleTourney.GATE_RPM`).

Intake running speed defaults to **435 RPM** in both tournament entries and
**Test: Intake** (`RobotConfig.Mechanisms.INTAKE_TARGET_RPM`). The confirmed
435-RPM goBILDA intake uses **384.5 ticks per output-shaft revolution**, configured
in `RobotConfig.IntakeMotor`. Its cloned motor profile and explicit velocity PIDF
apply to this intake without changing the gate or drive motor profiles. Running
uses `RUN_USING_ENCODER`; reversing requests −435 RPM. Telemetry shows selected,
signed target and measured RPM, plus encoder ticks per revolution. The controller
uses initial PIDF gains that can be tuned under the actual intake load.

Intake HOLD captures the current encoder position once when running stops, then
uses `RUN_TO_POSITION` to resist movement. B changes the direction for the next
start while retaining the held target. It does not continuously recapture the
position. Hold power is **0.25**, with **2 ticks** of position tolerance, configured
in `RobotConfig.Mechanisms.INTAKE_HOLD_POWER` / `INTAKE_HOLD_TOLERANCE_TICKS`.
Telemetry shows intake RUN/HOLD, selected direction and hold target/error ticks.
The intake encoder must be connected to Expansion Hub motor port 0's matching
encoder input. Driver Station STOP releases active holding torque.

**Test: Intake** exercises the same holding behavior independently: **A** START/HOLD,
**Y** forward/reverse. Holding begins after Play. `IntakeSubsystem` enables holding
explicitly for these tournament/test modes; other users retain their existing
inactive behavior.

## Bumper navigation and periodic tag correction

Bumper left/right follows the alliance players' viewpoint beside their garden.
The previous physical bumper destinations and turret presets are swapped together. Left/right bumper follows
the corresponding `HiveAutoRoute.leftHiveApproach()` / `rightHiveApproach()`.
Blue's left/right endpoints are **(16, −45, 90°)** / **(16, 45, −90°)**; Red
mirrors both to **(−16, 45, −90°)** / **(−16, −45, 90°)**. Both tournament modes keep the alliance selected during INIT
for the entire run, including after A resets and driving across field center.
In INIT, D-pad left selects Red and right selects Blue. TeleTourney inherits the
last auto alliance when available; without a handoff its explicit default is Red.
A establishes absolute X/Y using the initialized Pinpoint heading, not alliance; seeing a tag does not select
the team alliance. TeleOpTourney retains its existing start/auto-pose selection. Navigation starts at measured odometry, never forces
the pose to a waypoint, and never overrides the selected autonomous handoff.
From elsewhere, it first reaches the current side’s outer X lane (±44), then
the requested cell’s outer Y lane (±51). It crosses to the selected alliance's
X lane at that outer Y, then approaches X=±16, Y=±45. From the players' viewpoint, LB selects Blue's audience-side
cell / Red's far-side cell; RB selects the other end of the same alliance hive.
At the appropriate outer approach pose it starts the final leg directly. At the
final X/Y with the wrong heading it turns in place without a corridor detour. Release sticks/triggers
before pressing a bumper. Holding a bumper does not restart the route; opposing
bumper inputs are ignored. Any drive input or an A reset cancels the route and
returns manual control in the same loop. Arrival tolerance is **1.5 inches / 5°**, with
an **8-second timeout per segment** specific to bumper navigation. This does not add timeouts
to the Red/Blue autonomous routines. Invalid poses or Pinpoint faults stop navigation.
The route uses straight segments and nominal corridor clearance; it does not
detect obstacles or guarantee clearance from other robots.

Bumpers can be reused after manual driving, a completed move, or a cancelled/
timed-out move. Each new press captures current Pinpoint pose and starts a fresh
route and timeout; neither mode requires returning physically to parking first.
The planned route uses the outer corridor when starting elsewhere,
and each corridor/approach segment gets its own eight-second budget. A trip
can take longer than eight seconds overall while completed segments keep advancing. Release the bumper before pressing again and release the
sticks/triggers to start. A different bumper pressed while a route is active does
not retarget it; cancel with manual input, release, then press the desired bumper.

Controller tests cover both alliance routes from parking, garden, flowers, hive
shooting positions and the outer corridor, plus repeated requests after manual
driving and timeout recovery. These tests use ideal pose feedback rather than
physical movement. Both tournament entries share this implementation.

Navigation requires **Field frame known = true**. TeleOpTourney starts from its
selected alliance/saved field pose. TeleTourney now automatically takes the saved
autonomous end pose and alliance, so bumpers work immediately after Red/Blue auto
without an A reset. INIT reports `Starting pose source: Autonomous end pose` and
the saved actual coordinates. Without a valid handoff, it starts at a local origin
and requires a successful mapped-tag A reset before using field targets. Physically
face **field +X (0°) before Play** for a standalone TeleTourney start; this initializes
the independent Pinpoint heading while X/Y remain unknown. A uses MegaTag2 for
absolute X/Y and retains that IMU heading. With an auto handoff, retain the saved
heading and placement instead of turning to +X. TeleOpTourney retains its existing
selected alliance-start or saved-auto pose: physically match the selected starting
pose and heading before Play. Saved
state is lost on Robot Controller restart/power cycle; it never substitutes a
nominal parking pose when a handoff is absent. Left bumper
now navigates instead of manually re-anchoring the relative tag comparison;
comparison baselines are captured automatically and refreshed after pose corrections.

Periodic tag relocalization is enabled once the field frame is known. While idle,
with a tag visible, the camera briefly centers to collect **five distinct stable
mapped poses**. Driving, bumper navigation, A reset, gate feeding, manual pan,
push recovery, disconnection, or a Pinpoint fault blocks/interrupts this measurement.
Actual odometry motion must also stay below **0.5 in/s** and **5°/s**.

An accepted measurement blends **20%** of the XY error into the current pose.
In tournament modes its heading is the independent current Pinpoint heading, so
vision does not change yaw; the shared corrector retains its legacy heading gain
for other callers. Disagreement beyond **6 inches** or **10°** is
rejected; use A for a deliberate larger reset. Position agreement within **0.5 inch**
requires no XY correction. Pose samples must agree within 2 inches and 5°.
Each attempt lasts at most **2 seconds**, with **5 seconds** between successful
or interrupted attempts and **10 seconds** after an unsuccessful timeout. Tracking
resumes after the measurement; uncalibrated off-center poses remain withheld.

Targets are in `HiveAutoRoute`; tolerance/timeouts are in `RobotConfig.TeleTourney.BUMPER_NAV_*`,
`LEFT_BUMPER_TARGET_*`, `RIGHT_BUMPER_TARGET_*`, and `TAG_RELOCALIZE_*`.
Implementation: `pedroPathing/BumperNavigation.java` and `localization/TagPoseCorrector.java`.

## Heading hold during strafing

Both tournament entries capture Pinpoint heading when strafe input starts with
no rotation command. While strafing continues, a separate heading PID adds a
bounded Pedro counterclockwise turn correction. This includes diagonal movement
with a strafe component. It holds the captured heading; it does not align the
robot to field zero. A start at −5° therefore holds −5°.

Any accepted trigger rotation, including a small squared command, immediately
overrides and clears heading hold. Releasing the triggers while still strafing
captures the new heading. Releasing strafe clears the target, so forward-only
movement and idle do not receive this correction. Existing stopped-position push
recovery remains active after the robot settles. A successful absolute field-pose
reset and a Pinpoint fault also clear the heading target.

Telemetry shows **Strafe heading hold**, **Heading target / error**, and **Heading
correction**. Correction is normalized Pedro CCW turn before the entry's overall
drive power cap. At TeleTourney's 70% cap, a 0.30 heading correction is limited
along with the rest of the drive command.

Tune `RobotConfig.TeleTourney.STRAFE_HEADING_*`: enabled=true, P=0.03, I=0.001,
D=0, maximum turn=0.30, integral limit=20 degree-seconds, deadband=1°. Heading
errors wrap across ±180° using the shortest turn. Integral is bounded and paused
when the previous correction is saturated in the error direction. Invalid or
long (>0.25 s) sample intervals reset integral/derivative history. Gains are initial
values requiring on-robot tuning; they do not change Pedro autonomous PID settings.

Implementation: `control/StrafeHeadingHold.java`, integrated into the existing
manual-drive/push-recovery loop in `pedroPathing/PushTunaFinal.java`.

## What A does

The operator confirmed the Limelight map matches Pedro's field frame: center
(0,0), +X toward Blue, +Y away from the audience. The reset reads the robot's
mapped `botpose` (meters converted to inches, yaw in degrees), rather than the
tag's relative distance or a previously captured odometry baseline. A visible
tag must be included in the uploaded field map (`botpose_tagcount > 0`). An
unmapped tag can still be tracked but cannot supply this absolute reset.

During an A measurement, manual pan is temporarily suppressed so the camera
can stay centered; held D-pad inputs take effect again after the attempt.

A briefly holds the camera at CENTER **0.2**, applies/verifies the known center
mount (forward 1 inch, right −3.75 inches, up 17 inches, pitch 45°, yaw 0°),
and waits for settling plus fresh frames carrying that mount. Release drive
sticks/triggers while the reset collects **5 distinct frames**. It averages
vision-minus-odometry offsets, then applies them to the current Pedro/Pinpoint
pose, accounting for small movement during collection. Push resistance drops
its previous hold target and re-arms at the corrected location.

Samples must agree within **2 inches** and **5°** of their average correction.
Invalid/nonfinite poses, robot height beyond 6 inches, robot roll/pitch beyond
15°, and positions beyond the 144-inch field are rejected. A real mapped pose
at (0,0) is valid; absent or malformed poses are not substituted with zeros.
There is a **4-second** measurement timeout. Missing map data, a failed mount
update, disagreement, or timeout leaves odometry unchanged and reports the
reason under **A: absolute pose reset**. Driving and mechanisms keep updating
without sleeps; active drive input clears the collected samples.

After the attempt, automatic image tracking resumes and robot-space poses are
withheld again before the servo moves, since off-center pan yaw remains
uncalibrated. Pinpoint stays the position source between explicit A resets and the periodic
stationary tag corrections described below.

## Entry differences and quick edits

| Setting | TeleTourney | TeleOpTourney |
| --- | --- | --- |
| Intake at Play | HOLD | RUN (retains imported default) |
| Drive/push recovery cap | 70% | 100% (retains imported manual cap) |
| Initial pose | Saved auto end pose/alliance; otherwise local (0,0,0) | Saved autonomous end pose or selected Red/Blue start |

TeleOpTourney INIT D-pad left/right selects Red/Blue, down uses the alliance
start, and up restores a saved autonomous pose with its matching alliance.
The shared runtime implementation is `opmodes/TeleTourney.java`;
`opmodes/TeleOpTourney.java` supplies these entry-specific defaults.

- Button map/defaults: `control/TeleTourneyMechanismControls.java`;
  `control/TeleOpTourneyControls.java` selects the intake-ON default.
- Reset limits: `config/RobotConfig.java`, `TeleTourney.POSE_RESET_*`.
- Reset math: `localization/AbsolutePoseReset.java`.
- Field-pose parsing/units: `localization/LimelightFieldPose.java` and `AprilTagTracker.java`.
- Center-mount measurement/async configuration: `control/LimelightPanController.java`;
  mounting dimensions and servo bounds: `config/CameraPanConfig.java`.

Rebuild and install the APK to use these source changes on the robot. Hardware
motion, tag-map accuracy and the center mounting measurement need on-robot checking.

## Bumper turret presets

In both TeleTourney and TeleOpTourney, a fresh left bumper press selects turret
position **0.16**, and a fresh right bumper press selects **0.24**. Either gamepad
works. Existing hive navigation also receives the bumper inputs. Opposing bumpers
do not select a preset; release and press again. The turret holds the selected
position after release, with automatic tracking paused. D-pad panning clears the
preset; releasing the D-pad resumes tracking. A absolute field pose reset centers
the camera temporarily, then restores the selected preset. Periodic idle pose
measurements do not interrupt preset holding. Presets remain bounded to 0.10–0.30.

Edit `CameraPanConfig.LEFT_BUMPER_POSITION` and `RIGHT_BUMPER_POSITION` to change
these positions.

## A reset sees tags but field frame remains unknown

Aiming detections are independent of absolute field localization. Check the
following telemetry after pressing A with neutral drive controls:

- **Mapped tags for field pose**: if zero, check the uploaded Limelight field map
  and confirm the visible IDs exist at the correct field locations.
- **Limelight field pose data**: explains missing/malformed map output, rejected
  robot height/tilt, or field coordinates outside +/-72 inches. A valid raw pose
  still must pass the centered-camera gate and stable-frame reset checks.
- **Camera field measurement**: preserves mount configuration failure or the
  centering/settling condition even after the reset ends.
- **A reset frames**: needs five distinct consistent frames; repeating one frame
  does not count. **A: absolute pose reset** preserves the last wait condition
  when the four-second deadline expires.

Field frame becomes known only after the absolute correction is applied. Seeing
three tags does not substitute for valid field coordinates. The diagnostics do
not relax map, camera, position or stability checks.

## Checking bumper targets after an A reset

1. During INIT, choose **D-pad left = Red** or **D-pad right = Blue** and check
   the alliance displayed before Play. During Play these D-pad buttons still pan
   the turret; they do not switch alliance.
2. For standalone TeleTourney, face +X before Play. After Play you may move and turn;
   Pinpoint maintains the independent field heading. Press A while stationary to
   establish field X/Y from MegaTag2.
   Confirm `Field frame known: true`, and verify X/Y/heading at a physically known
   location. The Limelight map and Pedro routes must use the same center and axes.
   An accepted stable vision pose can still be wrong if the map or mount is wrong.
3. Check `Bumper navigation alliance`, `LB final target`, and `RB final target`.
   Targets remain fixed when crossing the field center or resetting with A.
4. Release sticks/triggers and press one bumper. `Bumper hive navigation` shows
   the current segment, position/heading error and remaining segment time. It
   distinguishes cancellation, timeout and arrival. Left/right turret presets
   are 0.16 / 0.24. Release the bumper before requesting another route.

| Selected alliance | Left bumper final pose (inches, degrees) | Right bumper final pose |
| --- | --- | --- |
| Blue | (16, -45, 90) | (16, 45, -90) |
| Red | (-16, 45, -90) | (-16, -45, 90) |

These are the measured bumper shooting targets in `HiveAutoRoute`, separate from the
primary autonomous shooting poses. They are not inferred from tag ID or current
robot position. Choosing Red/Blue changes the target route; it does not mirror or
reset the current measured field pose. Tests cover selected-alliance routes from
both field halves and center, and multi-segment trips exceeding eight seconds.

## Signed heading convention

All field poses, waypoint targets and heading telemetry use **−180°..+180°**.
Heading **0° points toward field +X / the blue half**, +90° away from the
audience, −90° toward the audience, and ±180° toward −X. Heading is independent
of which tag is visible. Blue LB faces the audience-side cell at +90°; Blue RB faces
the far-side cell at −90°. Red mirrors these by 180°. `FieldHeading.java`
owns the degree/radian conversion. A retains the independently initialized
Pinpoint field yaw and replaces X/Y with centered-camera MegaTag2 measurements.

Upload `BIOBUZZ_OfficialAxes_RaisedBlue.fmap` to pipeline 0 and deploy the updated
app together. The old map and bumper targets used a frame rotated 90° from this
one. Camera mounting offsets and robot-relative drive axes are unchanged.

## Arrival status and robot-reference checks

`ARRIVED` records that the measured Pedro/Pinpoint pose reached the bumper target
within 1.5 inches and 5°. Telemetry now rechecks that completed target against the
live pose. If position or heading later changes, including after an A reset or
vision correction, it shows `OFF TARGET: previous move arrived` with current error.
It does not automatically restart driving. `Last bumper arrival pose` and
`Last bumper arrival target` preserve the completion snapshot; `LB/RB current
position / heading error` show each destination's error against current pose.

For Blue left, target (16, −45, 90°) and current pose (16, −39, 90°) mean six inches
of current error. That cannot satisfy the arrival check. A stored completion at
Y=−45 followed by live Y=−39 indicates a later reported-pose change; a different
stored target indicates different route/settings in the running app. These are
separate from the physical discrepancy between robot center and localization.

Coordinates are intended to track robot center. The configured Pinpoint pod
offsets in `RobotConfig.Pinpoint` now include `STRAFE_POD_X_INCHES = -2`: the
18-inch robot’s center is 9 inches from the front, and the pod contact is 11 inches
from the front. `FORWARD_POD_Y_INCHES = -1` records the forward-measuring wheel
contact 1 inch right of center. Left is positive, right negative; forward is
positive, back negative. These measured offsets now feed the shared Pedro/Pinpoint
configuration; off-center pods can
produce rotation-induced position drift when offsets are wrong. The completion
status change does not calibrate the Limelight field geometry.

After deploying the measured pod offsets, perform a fresh A reset at a known
position. Rotate about the robot center and check that X/Y stay approximately
constant, then repeat a bumper move. The field map and bumper coordinates remain
unchanged; compare the arrival snapshot and live error to check any remaining drift.


## MegaTag2 and the independent heading reference

Both tournament modes call `AprilTagTracker.updateFieldHeading()` with the
current Pedro/Pinpoint heading. `LimelightHeadingPublisher` sends it through
`Limelight3A.updateRobotOrientation()` on one background worker, at most once
per 50 ms, with no backlog of old headings. No HTTP call runs in the drive loop.

A and periodic centered-camera corrections use `botpose_orb` (MegaTag2) X/Y;
`botpose` (normal MegaTag) remains the source for other OpModes that do not
provide an independent heading. MegaTag2's yaw/height/tilt constraints are not
independent camera measurements. The code supplies Pinpoint yaw and preserves
it during A. It never initializes that yaw from the unreliable camera solve.

A needs successful heading publication within 250 ms, a camera frame newer than
the publication acknowledgement, a heading within 2 degrees of the published
value, READY Pinpoint, a centered/settled mount, neutral controls, and five
stable distinct field poses. A heading fault, failed HTTP update, or stale frame
blocks reset; there is no fallback to a bad normal-MegaTag pose. STOP closes the
worker. Image aiming and servo tracking continue independently.

`RobotConfig.TeleTourney.STANDALONE_FIELD_HEADING_DEGREES` is 0.0. Before a
standalone TeleTourney Play, physically face field +X; Blue/Red selects bumper
destinations and does not change this heading. After a valid autonomous handoff,
keep the actual auto-end heading. TeleOpTourney still uses its selected
alliance-start or auto-end heading, so place it consistently with INIT telemetry.

Telemetry reports `Field pose source`, `Limelight heading input`, and
`Limelight field pose data`. Use `BIOBUZZ_OfficialAxes_RaisedBlue.fmap`, not the preserved source-frame trial. Check physical X/Y at several locations before bumper driving:
the historical source-frame MegaTag2 example (-45.27, 9.40) versus physical (-39, 7) had
about 6.7 inches of error. Independent yaw stabilizes the solve; it does not
prove map/mount calibration or remove that residual error.


### Comparing camera coordinates with the applied field pose

`Limelight field pose data` only displays coordinates when the mount/settling
gate is ready. After A, automatic tracking can resume and pan the camera;
uncalibrated pan yaw makes a raw MegaTag2 estimate unusable even if its numbers
look plausible. The label now says `Field pose withheld` in that state.

`Last applied A pose` preserves the exact correction applied by A, its heading,
and age for this run. Compare that snapshot with current Field X/Y immediately
after reset. Later Field X/Y continues to change with odometry and accepted idle
corrections; the snapshot stays fixed until another successful A reset. Failed A
attempts do not replace it. For the 12-inch calibration test, record the last
applied A snapshot at each physically measured point, rather than a live raw
camera value after tracking resumes. Raw `/results` is only a useful comparison
when the turret is physically fixed at the configured mount orientation.

## Flower servo during tournament teleop

Both **TeleTourney** and **TeleOpTourney** command `flowerServo` to **0.83**
at Play and keep PWM enabled to hold that position throughout teleop. Controller
buttons do not move this servo; D-pad panning controls the turret servo. INIT
does not command flower-arm movement. STOP disables its PWM. Live telemetry
shows `Flower servo: HOLD / 0.830`. Shared code is in `TeleTourney.java`, using
`FlowerServoSubsystem.stow()` and `FlowerServoConfig.START_POSITION`.

## TeleTourneyDouble

Driver Station **TeleTourneyDouble** inherits TeleTourney's full implementation.
Gate speed defaults to **80 RPM reverse** (`TeleTourneyDouble.INITIAL_GATE_RPM`)
and is adjustable before Play. During INIT, D-pad left/right
decreases/increases gate RPM by **10 per press**, from either gamepad; holding
a button does not repeat, and opposing directions cancel. Selection is bounded
from 0 to the motor rating of 435 RPM and shown in INIT telemetry.

In this mode, **INIT left/right bumper selects Red/Blue** because D-pad is
used for gate tuning. A saved autonomous pose still supplies its alliance.
At Play, gate speed freezes at the selected value. D-pad left/right resumes
turret panning and bumpers resume shooting-position navigation. X toggles
gate START/STOP at the selected speed. STOP removes motor power without holding
the encoder position; passive BRAKE remains enabled. Drive stays at 70%, shooter
starts at 3200 RPM reverse, and flowerServo holds 0.83. Controls, bumper
navigation, Limelight tracking, telemetry and jam recovery remain
shared. TeleTourney, TeleOpTourney and auto keep the shared 80-RPM gate default and START/HOLD behavior.

`opmodes/TeleTourneyDouble.java` supplies its INIT controls and telemetry, then
freezes the chosen RPM at Play. `GateRpmSelection.java` handles press edges and
bounds. The mode overrides `awaitStartingPose()` and `getGateRpm()` in its own
controls, so the controls created before INIT receive the selected speed.
`TeleTourney.java` defaults to HOLD; only Double overrides `gateHoldsWhenIdle()`
to select STOP. Live gate
target/actual telemetry shows the selected speed. Default TeleTourney and
TeleOpTourney INIT mappings remain unchanged.
