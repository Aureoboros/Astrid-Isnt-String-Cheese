# Blue and Red: preloaded hive autonomous

For the three-batch route that shoots only at hive 1, select **AutoBBackup** or
**AutoRBackup**; see [backup autos](BIOBUZZ_BACKUP_AUTO.md).

Select **2TipB** or **2TipR** on
the Driver Station. Their alliance is locked by the selected OpMode. Place the robot
at the displayed start; pressing **Play confirms placement and starts the route**.
No A-button confirmation is required, and A has no effect during INIT in these entries.
There are no controller commands after Play; Driver Station STOP aborts.

During INIT, mapped AprilTag localization retries until it accepts the first stable
absolute pose. It then latches that field anchor, stops consuming Limelight pose updates,
holds the camera, and displays `ABSOLUTE POSE FINALIZED` while waiting for Play.
Pinpoint odometry continues updating during this wait, so an externally moved robot
retains that displacement relative to the finalized field anchor. Play uses this live
vision-anchored Pinpoint pose. If vision never finalizes, Play falls back to the configured
Red/Blue start. Changing alliance in a selectable OpMode clears the latch and reacquires.
The accepted autonomous INIT MegaTag pose applies the measured translation correction
`X + 0`, `Y + 6 inches` from `RobotConfig.Autonomous`; this converts the observed
`(-33,-69)` camera result to the measured `(-33,-63)` robot-center start. This offset
is auto-INIT-only and does not alter route coordinates or teleop pose resets.

![Red and Blue two-tip autonomous paths](media/BIOBUZZ_TWO_TIP_PATH.png)

Separate views: [Red path PNG](media/RED_AUTO_POSITIONS.png) and
[Blue path PNG](media/BLUE_AUTO_POSITIONS.png). Regenerate all three after building
TeamCode with `python tools/diagrams/two_tip.py`.

**Current setting: live autonomous at 70% route drive power.**
`PreloadedHiveAutoConfig.DRY_RUN = false` enables intake, gate, Shoot1 and Limelight;
`MECHANISMS_ENABLED` derives from it. Shoot1 runs at **3200 RPM reverse**, with
**80 RPM reverse** gate feeding. In the primary two-tip autos, Shoot1 starts at Play
and remains at target RPM through travel, pickups, shooting phases, and parking.
All shooting phases use continuous feeding; tag/tip observations are telemetry only.
Both routes use `HiveAutoConfig.MAX_DRIVE_POWER = 0.70` for normal travel and
garden pickup. The final straight 8-inch Flower 1/2 collection pass uses
`PreloadedHiveAutoConfig.FLOWER_PICKUP_DRIVE_POWER = 0.35`; transit to its creep
start remains at 70%. Movement budgets remain unlimited and existing
positioning, jam recovery and action-failure handling remain active.
Set `PreloadedHiveAutoConfig.DRY_RUN = true` to return these modes and the backup
modes to simulated mechanisms. `HiveAutoConfig.DRY_RUN` applies only to the older
dual-shooter modes, which remain driving-only. The installed single-shooter/gate
route checks its own settings independently of legacy commissioning flags.

The current route tips side 1 with its **four preloaded nectars**, then supplies
**eight nectars to side 2** in two batches of four. It collects two refills: first
from the alliance garden and then from flower 2.

1. Approach side 1, shoot four preloads, and require a confirmed tip.
2. Visit the alliance garden and pick up four.
3. Travel around the outer corridor to side 2 and shoot four. No tip is required yet.
4. Visit flower 2 and pick up four. The next stage turns in place at the pickup
   pose, then moves directly to **the same side-2 shooting pose**, with no intermediate field waypoint.
5. Shoot four more and require its confirmed high-to-low transition
   (eight delivered to side 2), then retreat to the parking corner.

The flower-2 entry also turns in place before translation and uses the single
calculated creep-start pose. The former pair of approach points only 0.07 inches
apart has been removed.

The side-2 detector is retained across its two batches. Expected inventory never
exceeds four; the total feed estimate is **12** on an uninterrupted run. An interrupted feed/pickup makes
inventory unknown. With `CONTINUE_AFTER_STAGE_ERRORS = true` (current setting),
the remaining pickups and shooting batches are still attempted; inventory stays
unknown and those actions are not added to the known feed estimate. No Shoot2 motor is needed. Nectar counts remain timed/
encoder-based estimates without a counting sensor.

## Continue after action errors

Both Red and Blue currently attempt the next stage after shooting failure, lost
tag/connection, unconfirmed or unexpected tip, gate feed/jam failure, or pickup
dwell drift. Mechanisms stop between stages, and gate jam recovery is retained.
A disconnected Limelight at Play no longer blocks driving: shooting can fail and
the route continues. This attempts the full route; it does not guarantee delivery
of nectar or tipping. `Failed actions / last failure` telemetry preserves errors.
Set `PreloadedHiveAutoConfig.CONTINUE_AFTER_STAGE_ERRORS` to `false` to restore
stopping scoring and attempting parking on the first action failure.

Driver Station STOP, invalid/nonfinite pose, and Pinpoint not READY still stop
driving. Missing hardware, invalid configuration, and out-of-field route footprints
remain startup blockers. Movement arrival tolerances remain 3 inches / 5 degrees,
or 1 inch / 5 degrees for pickup. Movement deadlines remain disabled: an unreachable
waypoint can keep correcting while making progress; five seconds without progress skips the stage. Feed/batch fault deadlines still end
the affected action before continuing to the next stage.

Two-tip stuck-step policy: translation, rotation or shooting with no meaningful
progress for **5 seconds** ends only the current stage. Movement progress means
closing position error by at least 0.1 inch or heading error by at least 1 degree.
Gate encoder advance, continuous-feed progress and improving shooter speed renew
the shooting deadline. Stage errors are logged, mechanisms return to HOLD/OFF,
and the next stage is attempted. Recovery goes through the outer corridor from
the actual robot pose, rather than assuming the skipped target was reached.
Driver Station STOP and unusable Pinpoint pose still halt movement.

If a strafe freezes X/Y, run **Test: Odometry Wheels**, then move the robot by hand
sideways or rotate the lateral pod manually. Check **Strafe Pod Ticks**, physical
wheel contact/rotation and pod cable connections. If raw counts change but pose
does not, investigate Pinpoint status/device data/configuration; if counts stay
fixed, inspect the pod/encoder/cabling. Pedro's localizer already calls
`pinpoint.update()` during every `follower.update()`, including dry run.

```mermaid
flowchart LR
    P["Side 1: shoot 4 preloads, tip"] --> G["Garden: pick 4"]
    G --> S2["Side 2: shoot 4"]
    S2 --> F2["Flower 2: pick 4"]
    F2 --> T2["Side 2: shoot 4, tip"]
    T2 --> Park["Park"]
```

## Starts and endpoints

Coordinates are robot-center inches in the existing field-center map. Blue is Red
rotated 180 degrees. With an 18-inch starting length:

| Location | Red (X, Y, heading) | Blue (X, Y, heading) |
| --- | --- | --- |
| Start | (-33, -63, 90°), RED_B1_AUDIENCE right edge | (33, 63, −90°), BLUE_E6_FAR right edge |
| Preloaded batch, side 1 | (-16, -45, 90°) | (16, 45, −90°) |
| Garden pickup | (-57, -60, −90°) | (57, 60, 90°) |
| Garden and flower-2 batches, side 2 | (-16, 45, −90°) | (16, -45, 90°) |
| Flower 2 pickup | (-24, 52.93, 90°) | (24, -52.93, −90°) |
| Park center: near side | (-61, 24, 180°) | (61, -24, 0°) |

Garden approach ends at Red (−57, −52, −90°), mirrored for Blue. It uses an
8-inch intake creep to the garden pickup and reverses back to the approach before
turning in the outer corridor. This new garden leg needs physical reach/clearance
verification.

Garden transit now separates the initial strafe from the 180° turn. Blue goes
from the first shot `(16, 45, −90°)` to `(44, 45, −90°)`, turns in place to
`(44, 45, 90°)`, then travels to `(44, 52, 90°)`, `(57, 52, 90°)` and the garden
pickup `(57, 60, 90°)`. `GARDEN_PICKUP_STANDOFF_INCHES = 0` advances the pickup three inches
from its previous Y=±57 target to Y=±60. Final creep plus hold is capped at
`GARDEN_PICKUP_MAX_SECONDS = 2`, starting when intake turns on; auto continues
from its actual pose even if the creep finishes short. Collected count is unknown.
After pickup, travel retreats to the corridor and crosses directly to side 2.
Red mirrors each pose by 180°. Shooting endpoints retain their existing field-frame coordinates. `GARDEN_STRAFE_BACKOFF_INCHES = 3` shortens the lateral garden approach from X=±60 to X=±57, including the pickup and retreat; garden Y standoff is now zero.
`Approach waypoint` and `Move signed field error X / Y` telemetry identify which
leg is active and whether the position error is decreasing. Pinpoint pod offsets remain −2 inches back and −1 inch right in `RobotConfig.Pinpoint`.

Pickup poses are robot-center positions, not flower centers. Both flowers now
use the same nominal wall-distance calculation: **robot half-length + 3.57-in
retrieval depth + 1-in clearance + 5.5-in deployed flower arm − configured intake reach**. For an
18-in robot with zero added reach, the center is 19.07 in from the wall, yielding
Flower 1 at Red (−52.93,−24) / Blue (52.93,24), and Flower 2 at Red (−24,52.93) /
Blue (24,−52.93). Both final intake approaches are **8 inches** at normal 70% drive power.

The previous 6-in depth, 3-in extra reach and additional 4-in flower-2 reach are
removed. The nominal depth comes from TU06 Figure 9-12's retrieval opening; it is
not a certified measurement of the flower's total wall protrusion or intake reach.
Tune the shared clearance/reach after checking the physical lower ring and intake.
Pickup arrival still requires one-inch position error. Shooting targets now exactly match the bumper presets; there is no additional
autonomous-only opposite-side backoff. Settings live in `PreloadedHiveAutoConfig`; all
primary/backup/legacy flower routes share `HiveAutoRoute`'s geometry calculation.

The park center is at the nearest inner corner of the existing nominal loading-zone
map: Red X=-61, Y=24; Blue X=61, Y=-24 (`RED_PRIMARY_PARK_NEAR_X/Y`, mirrored for Blue).
Measure the actual taped zone and adjust those coordinates if needed. Wall-side
corners were not used, because placing the robot center on the wall would put half
the robot outside the field.

Verify real intake/flower clearance and reach slowly; ideal pose checks do not
account for overshoot or extended mechanisms. The three-inch
tolerance does not guarantee wall clearance or that the park center lands exactly
on the taped corner.

## Live mechanism operation

Primary Red/Blue and backup shooting phases use continuous feed. Each phase starts
fresh, resets the previous gate jam fault via HOLD, and commands Shoot1 at
**3200 RPM reverse**. Gate starts at **80 RPM reverse** after measured shooter
speed is within 150 RPM of target and the shooting pose is ready for 0.25 seconds.
Intake runs forward at **435 RPM**, including spin-up. Once feeding starts, gate
and intake run continuously; there are no programmed pulse gaps and an RPM dip
does not restart spin-up. Intake pauses while gate jam recovery stops/reverses the
gate, then resumes when the gate returns to RUNNING.

`PreloadedHiveAutoConfig.CONTINUOUS_SHOOT_FEED_SECONDS = 2` sets the feed duration.
This is credited from forward gate encoder travel at the configured speed;
reverse recovery travel must be regained and stopped travel does not count.
This timing does not prove that four nectars were fired. Inventory becomes UNKNOWN
and the enabled continuation policy allows the next pickup/shooting phase anyway.
Gate/shot timing and retry state are fresh for each phase. Missing tags, an already
latched tip, unknown inventory, or an earlier failed shot do not block later shots.
Each phase still needs a reached shooting pose and working drivetrain/localization.

The camera holds center 0.20. Tag observations and newly observed tip transitions
are telemetry only for continuous shots; they do not stop feeding or suppress a
later phase. No tag visibility is required to run a timed batch. The route still
attempts parking after its stages. STOP/unusable Pinpoint halts movement.
Five seconds without shooting progress skips the phase; persistent gate fault or
the 20-second overall shot timeout also ends that phase. In primary two-tip autos,
stage cleanup leaves Shoot1 running and returns only intake/gate to HOLD. STOP,
fault, or final OpMode cleanup stops Shoot1. Backup and one-tip modes retain their
per-phase shooter behavior.

## Files for quick changes

- `opmodes/BluePreloadedHiveAuto.java` and `RedPreloadedHiveAuto.java`: locked alliance,
  Play placement confirmation, live-mechanism and single-shooter selection.
- `config/PreloadedHiveAutoConfig.java`: mechanism enable, Shoot1 RPM/direction,
  gate RPM/direction, route reach/backoff and arrival tolerances.
- `opmodes/BiobuzzHiveAuto.java`: shared executor, centered camera setup,
  pickup/feed coordination and cleanup.
- `control/ContinuousAutoShot.java`: fresh continuous-feed phase and RPM startup gate.
- `control/GateFeedProgress.java`: encoder-based feed progress and reverse repayment.
- `subsystems/GateMotorSubsystem.java` and `control/GateJamRecoveryController.java`:
  gate motor commands and nonblocking jam recovery.
- `config/HiveAutoConfig.java`: legacy feed settings, pickup dwell durations and
  tag height bands. Its `DRY_RUN = true` still applies to the older entries;
  Red/Blue use their separate mechanism-enable setting.
- `navigation/PreloadedHiveAutoRoute.java`: mirrored route and stage sequence.

## Untimed field testing

The existing `UNLIMITED_DRIVING_TEST = true` setting retains its legacy name but
now keeps these live Red/Blue routes untimed as requested. There is no overall
budget, parking-reserve cutoff, movement-leg timer or Pedro path-end correction
timer. Set it false to restore the shared 28-second budget, seven-second parking
reserve and five-second movement-leg timer. Mechanism enable is independent.

General arrival remains **3 inches / 5 degrees**, settled for 0.1 second; garden/flower
pickup arrival and dwell use **1 inch / 5 degrees**. Flower reach and corner parking adjustments are shared by Red and Blue.
All shooting endpoints use the shared bumper coordinates and headings. STOP and finite/READY Pinpoint checks remain active.

Disable the Driver Station AUTO timer for an untimed field test; the app cannot
override a Driver Station stop. Use timed operation for matches.

Build and deploy the app to run these changes. The offline movement simulation
checks mirrored geometry and illustrative timing; controller unit tests check
gated batches and jam behavior. These do not reproduce physical nectar flow.

## Intake and gate coordination

At Play, intake and gate capture their current positions and HOLD while Shoot1 starts
at 3200 RPM reverse. Shoot1 remains running throughout the primary two-tip route.
Before each shooting approach, intake starts forward while the gate holds.
At the shooting pose, continuous feeding follows the RPM startup gate described
above. Jam recovery remains nonblocking and pauses intake until gate motion resumes.
After each phase, intake/gate return to HOLD while Shoot1 remains running.
STOP/fault/final cleanup releases holding torque and stops the mechanisms. Pickups use the same forward
435-RPM intake target as teleop. Gate speed/direction use the shared teleop settings.

## Flower servo deployment

At Play, `flowerServo` on Control Hub servo port 1 moves to **0.83**. Before
each flower approach it moves to **0.91** and remains deployed throughout the
pickup. Stage cleanup retracts it to **0.83** before continuing. Garden pickup
keeps it stowed. STOP/fault disables PWM; dry run commands no servo. The shared
5.5-in extension correction shifts both flower targets back once. See
[Flower servo setup](FLOWER_SERVO_SETUP.md) for presets and tests.

## Shooter and gate parity with teleop

Primary Red/Blue and backup autos use the same defaults as TeleTourney and
TeleOpTourney: Shoot1 **3200 RPM, reverse**; gateMotor **80 RPM, reverse**.
`PreloadedHiveAutoConfig` references the shared `RobotConfig` defaults directly.
Both modes use `SingleShooterSubsystem` and `GateMotorSubsystem`, so RPM
conversion, gate velocity PIDF, 0.25 maximum gate holding power and jam recovery
are identical. Running motors use encoder velocity control, so applied power
varies with load rather than being a fixed percentage.

`HiveAutoConfig.FEED_POWER=0.5` belongs to the legacy direct intake feeder and
is not the power applied to gateMotor or Shoot1 in these autos. Auto retains
its batch timing and shooter-readiness gate. Changing RPM using teleop buttons
does not persist to the next autonomous run; auto uses the shared defaults.
A regression in `PreloadedHiveAutoStartTest` compares auto with both teleop
control defaults.

Garden pickups in the primary and backup routes now run intake for a maximum
of **2 seconds total**, including the final 8-inch creep and any remaining
hold. Every flower pickup starts the 435-RPM intake before its final straight
8-inch approach and counts exactly **four encoder-counted physical picker contacts**
across that movement. The installed picker presents eight contacts per output-shaft
revolution, so four approaches require one-half revolution; any contacts still missing at arrival are completed while
holding the target. If contact four occurs during the drive, the intake enters HOLD
immediately while the robot completes the single approach. A two-second
timeout prevents a stalled intake from trapping the route. On garden budget
expiry, intake returns to HOLD and auto proceeds to the next shooting stage
from its actual pose, even without reaching the garden target. Inventory remains
UNKNOWN after this uncounted pickup; the enabled best-effort policy permits
the following batch attempt. The four-cycle flower limit applies to the primary
Red/Blue two-tip autos and both flower pickups in the three-tip autos; other routes retain their existing pickup timing.
Driver Station STOP and localization/drive faults still abort.

Parking is attempted after all five stages. A stalled intermediate parking
waypoint is skipped after five seconds and the next parking waypoint is attempted.
A stalled final parking leg stops after five seconds; telemetry does not claim
arrival. Failed/partial stages leave the pollen count UNKNOWN.

## Right-edge starting alignment

Two-tip, 1Tip and Backup Red/Blue autos use the same right-aligned B1/E6
start box, with the robot facing into the field and its rear touching the wall.
With an 18 × 18-inch starting footprint, Red center is **(−33, −63, 90°)**
and Blue center is **(33, 63, −90°)**. Red's right side aligns to X=−24;
Blue's right side aligns to X=+24. This tile-edge alignment is our placement
convention within the manual's G304 permitted regions, not a mandatory official slot.

`BiobuzzFieldMap.rightAlignedHiveStartPose()` uses half the configured robot
width and length to calculate the robot center. `PreloadedHiveAutoRoute` supplies
this pose, and `OneTipAutoRoute` / `BackupHiveAutoRoute` delegate to it. INIT and
Play both use the pose. Shooting, pickup and parking coordinates remain unchanged.
