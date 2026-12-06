# Blue and Red: preloaded hive autonomous

For the three-batch route that shoots only at hive 1, select **AutoBBackup** or
**AutoRBackup**; see [backup autos](BIOBUZZ_BACKUP_AUTO.md).

Select **BIOBUZZ: Blue 4 Batches + Park** or **BIOBUZZ: Red 4 Batches + Park** on
the Driver Station. Their alliance is locked by the selected OpMode. Place the robot
at the displayed start; pressing **Play confirms placement and starts the route**.
No A-button confirmation is required, and A has no effect during INIT in these entries.
There are no controller commands after Play; Driver Station STOP aborts.

**Current setting: live autonomous at 70% route drive power.**
`PreloadedHiveAutoConfig.DRY_RUN = false` enables intake, gate, Shoot1 and Limelight;
`MECHANISMS_ENABLED` derives from it. Shoot1 runs at **3200 RPM reverse**, with
**40 RPM reverse** gate feeding. Primary shooting retains high-tag and tip checks.
Both routes use `HiveAutoConfig.MAX_DRIVE_POWER = 0.70` for travel and final
pickup approaches. The former **0.15** slow-creep power is removed from these modes. Movement budgets remain unlimited and existing
positioning, jam recovery and action-failure handling remain active.
Set `PreloadedHiveAutoConfig.DRY_RUN = true` to return these modes and the backup
modes to simulated mechanisms. `HiveAutoConfig.DRY_RUN` applies only to the older
dual-shooter modes, which remain driving-only. The installed single-shooter/gate
route checks its own settings independently of legacy commissioning flags.

The current route supplies **eight nectars to each hive side**, in two batches
of four. The robot starts with four preloads and collects three refills: first
from the alliance garden, then from the two alliance flowers.

1. Approach side 1 and shoot four preloads. This batch does **not** require a tip.
2. Visit the alliance garden and pick up four.
3. Return to **the same side 1**, shoot four more, and require a confirmed
   tag high-to-low transition (eight delivered to side 1).
4. Visit flower 1 to the robot's left and pick up four.
5. Travel around the outer corridor to side 2 and shoot four. No tip is required yet.
6. Visit flower 2, pick up four, and return to **the same side 2**.
7. Shoot four more and require its confirmed high-to-low transition
   (eight delivered to side 2), then retreat to the parking corner.

The same side-1 detector is retained across batches 1/2 and the same side-2
detector across batches 3/4. Expected inventory never exceeds four; the total
feed estimate is **16** on an uninterrupted run. An interrupted feed/pickup makes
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

Driver Station STOP still aborts. Invalid/nonfinite pose and Pinpoint not READY
stop driving immediately, then trigger the bounded recovery described below. Missing hardware, invalid configuration, and out-of-field route footprints
remain startup blockers. Movement arrival tolerances remain 3 inches / 5 degrees,
or 1 inch / 5 degrees for pickup. Movement deadlines remain disabled: an unreachable
waypoint can keep correcting while making progress; five seconds without progress skips the stage. Feed/batch fault deadlines still end
the affected action before continuing to the next stage.

Four-batch stuck-step policy: translation, rotation or shooting with no meaningful
progress for **5 seconds** ends only the current stage. Movement progress means
closing position error by at least 0.1 inch or heading error by at least 1 degree.
Gate encoder advance, shot-state/pulse progress and improving shooter speed renew
the shooting deadline. Stage errors are logged, mechanisms return to HOLD/OFF,
and the next stage is attempted. Recovery goes through the outer corridor from
the actual robot pose, rather than assuming the skipped target was reached.
Driver Station STOP halts movement. Unusable Pinpoint pose triggers stationary
retries; only a verified recovery permits driving directly to park.

If a strafe freezes X/Y, run **Test: Odometry Wheels**, then move the robot by hand
sideways or rotate the lateral pod manually. Check **Strafe Pod Ticks**, physical
wheel contact/rotation and pod cable connections. If raw counts change but pose
does not, investigate Pinpoint status/device data/configuration; if counts stay
fixed, inspect the pod/encoder/cabling. Pedro's localizer already calls
`pinpoint.update()` during every `follower.update()`, including dry run.

```mermaid
flowchart LR
    P["Side 1: shoot 4 preloads"] --> G["Garden: pick 4"]
    G --> S1["Side 1: shoot 4, tip"]
    S1 --> F1["Flower 1: pick 4"]
    F1 --> S2["Side 2: shoot 4"]
    S2 --> F2["Flower 2: pick 4"]
    F2 --> T2["Side 2: shoot 4, tip"]
    T2 --> Park["Park"]
```

## Starts and endpoints

Coordinates are robot-center inches in the existing field-center map. Blue is Red
rotated 180 degrees. With an 18-inch starting length:

| Location | Red (X, Y, heading) | Blue (X, Y, heading) |
| --- | --- | --- |
| Start | (-36, -63, 90°), RED_B1_AUDIENCE | (36, 63, −90°), BLUE_E6_FAR |
| Batches 1 and 2, side 1 | (-16, -45, 90°) | (16, 45, −90°) |
| Garden pickup | (-57, -60, −90°) | (57, 60, 90°) |
| Flower 1 pickup | (-52.93, -24, 180°) | (52.93, 24, 0°) |
| Batches 3 and 4, side 2 | (-16, 45, −90°) | (16, -45, 90°) |
| Flower 2 pickup | (-24, 52.93, 90°) | (24, -52.93, −90°) |
| Park center: nearest inner corner | (-61, 48, 180°) | (61, -48, 0°) |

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
Return travel also strafes to the corridor before turning
in place. Red mirrors each pose by 180°. Shooting endpoints retain their existing field-frame coordinates. `GARDEN_STRAFE_BACKOFF_INCHES = 3` shortens the lateral garden approach from X=±60 to X=±57, including the pickup and retreat; garden Y standoff is now zero.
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
map: Red X=-61, Y=48; Blue X=61, Y=-48 (`RED_PARK_CORNER_X/Y`, mirrored for Blue).
Measure the actual taped zone and adjust those coordinates if needed. Wall-side
corners were not used, because placing the robot center on the wall would put half
the robot outside the field.

Verify real intake/flower clearance and reach slowly; ideal pose checks do not
account for overshoot or extended mechanisms. The three-inch
tolerance does not guarantee wall clearance or that the park center lands exactly
on the taped corner.

## Live mechanism operation

The following behavior applies when `PreloadedHiveAutoConfig.DRY_RUN = false`.
Both Driver Station entries then enable real intake pickups, Shoot1 and gateMotor.
Shoot1 is set to **3200 RPM, reverse**; gateMotor uses **40 RPM, reverse**.
TeleTourney and the older autonomous entries retain their existing defaults.

The intake runs at the shared pickup power during each final garden/flower approach and
the 1.5-second pickup dwell. At the hive, the gate and intake feed only during the
four-pulse batch. The intake pauses while the gate is stopped, reversing, or below
its movement threshold. Feeding resumes after jam recovery. A persistent gate fault
aborts the batch, stops the mechanisms and invalidates expected inventory. With
continuation enabled, the robot attempts the next stage; in strict mode it attempts
parking if the drivetrain is healthy and blocks further pickups with unknown inventory.

Each 0.15-second feed pulse is credited from encoder travel at the selected gate
speed, rather than elapsed wall time during a jam. Reverse travel must be regained
before additional feed progress is credited. Four feeds/four picked-up nectars remain
**estimates**, without a counting sensor. STOP stops the mechanisms; none spin in INIT.

The camera servo holds **center 0.20** during these autos. The known center mount
is configured on pipeline 0 in INIT; fresh matching frames after servo settling
are required before robot-space observations are published. This avoids the
uncalibrated moving-pan mode, which withholds tag-height measurements. Live shots
still require visible high-tag evidence, a settled robot pose and Shoot1 RPM readiness.
Low-tag evidence stops feeding immediately. Batches 2 and 4 require a confirmed
high-to-low transition; batches 1 and 3 do not.

The shot controller allows 20 seconds of batch-control time for visibility and
flywheel spin-up. Gate stalls/reversal do not advance a feed pulse. An individual
feed with no sufficient progress aborts after 10 seconds of real time; jam recovery
also retains its three-retry limit. These are mechanism fault guards, separate from
the disabled movement deadlines.

## Files for quick changes

- `opmodes/BluePreloadedHiveAuto.java` and `RedPreloadedHiveAuto.java`: locked alliance,
  Play placement confirmation, live-mechanism and single-shooter selection.
- `config/PreloadedHiveAutoConfig.java`: mechanism enable, Shoot1 RPM/direction,
  gate RPM/direction, route reach/backoff and arrival tolerances.
- `opmodes/BiobuzzHiveAuto.java`: shared executor, centered camera setup,
  pickup/feed coordination and cleanup.
- `control/GateFeedProgress.java`: encoder-based pulse progress and reverse repayment.
- `subsystems/GateMotorSubsystem.java` and `control/GateJamRecoveryController.java`:
  gate motor commands and nonblocking jam recovery.
- `config/HiveAutoConfig.java`: shared feed/pickup power, pulse/dwell durations and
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

Primary Red/Blue and backup autos initialize the intake encoder controller without
running it during INIT. At Play, intake and gate capture their current positions
and HOLD; they keep holding through route travel and between batches. Intake
uses the shared 435-RPM motor profile and forward target.

Before driving toward each shooting position, Shoot1 starts at 3200 RPM reverse
and intake starts forward while the gate holds. Shoot1 stays spinning throughout
the shooting batch, including tag waits and gaps between feed pulses.
The gate stays in position HOLD until the existing RPM/pose/tag checks permit
each feed pulse, then runs at 40 RPM in reverse. During a feed pulse, intake holds if gate
feedback is too slow or jam recovery is stopping/reversing/restarting; it resumes
when gate motion is healthy. Between pulses, intake and gate hold while Shoot1 keeps spinning. After the
batch, Shoot1 stops and intake/gate hold again. Gate progress counting and recovery remain active.

Pickups run the same intake subsystem forward at 435 RPM, then return it to HOLD.
Hold captures the encoder target once per transition; repeated commands do not
follow an external push. Intake telemetry shows RUN/HOLD, commanded/measured RPM
and hold target/error. STOP, positioning faults and final OpMode cleanup release
holding torque and stop all mechanisms. Dry run still initializes no mechanisms.

Gate speed and direction follow the validated TeleTourney settings through
`RobotConfig.TeleTourney.GATE_RPM` (40) and `RobotConfig.GateMotor.START_REVERSED`
(true). Auto feed-progress counting treats negative encoder travel as feeding;
jam recovery travels in the opposite direction and must regain that travel
before crediting feed progress.

Gate feeding starts only at the shooting pose, after measured Shoot1 RPM is
within 150 RPM of the signed 3200-RPM target for 0.25 seconds and applicable tag
checks pass. Spin-up starts on every shooting approach, including refills and
backup batches. Pickups and parking keep Shoot1 off. Movement, gate recovery
and telemetry updates remain nonblocking during spin-up.


## Flower servo deployment

At Play, `flowerServo` on Control Hub servo port 1 moves to **0.83**. Before
each flower approach it moves to **0.90** and remains deployed throughout the
pickup. Stage cleanup retracts it to **0.83** before continuing. Garden pickup
keeps it stowed. STOP/fault disables PWM; dry run commands no servo. The shared
5.5-in extension correction shifts both flower targets back once. See
[Flower servo setup](FLOWER_SERVO_SETUP.md) for presets and tests.

## Shooter and gate parity with teleop

Primary Red/Blue and backup autos use the same defaults as TeleTourney and
TeleOpTourney: Shoot1 **3200 RPM, reverse**; gateMotor **40 RPM, reverse**.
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
hold. They do not add the flower pickup's separate 1.5-second dwell. On budget
expiry, intake returns to HOLD and auto proceeds to the next shooting stage
from its actual pose, even without reaching the garden target. Inventory remains
UNKNOWN after this uncounted pickup; the enabled best-effort policy permits
the following batch attempt. Flowers retain their existing arrival and dwell
logic. Driver Station STOP and localization/drive faults still abort.

Parking is attempted after all seven stages. A stalled intermediate parking
waypoint is skipped after five seconds and the next parking waypoint is attempted.
A stalled final parking leg stops after five seconds; telemetry does not claim
arrival. Failed/partial stages leave the pollen count UNKNOWN.

## Pinpoint recovery and parking

Primary Red/Blue four-batch autos and AutoRBackup/AutoBBackup now stop driving and
stop all mechanisms on a mid-run Pinpoint status, pose/velocity or I2C read fault.
They abandon the remaining scoring stages and retry the existing Pinpoint driver.
There are **three retry windows of up to two seconds**, shared across the entire
run, with reads spaced at least 0.1 seconds apart. SDK I2C transaction time can
extend the wall-clock wait; a late read cannot authorize parking.

Each window checks the device identity/firmware and restores the configured pod
offsets, encoder resolution and directions without resetting pose or recalibrating
the IMU. Four consecutive READY readings spanning at least 0.3 seconds must have
finite pose/velocity, a positive device loop time, correct offset readback and a
robot footprint inside the field. The pose must remain within six inches and
15 degrees of the last trusted field pose, and within one inch/three degrees
during stability verification. A large discontinuity, including an origin reset
far from the last pose, is rejected. These checks establish continuity, not an
independent absolute field measurement. No stale pose or Limelight fallback is used.

On success Pedro is synchronized to the recovered reading, the flower servo
retracts, and the parking corridor is rebuilt from that actual pose. Shooter,
intake and gate stay off. Another Pinpoint failure during parking uses only the
remaining retry windows. STOP/time-budget expiry always cancels recovery, and
unresolved failures invalidate the pose handoff to teleop. Permanent cable/pod
faults, a reboot that loses the field frame, and drive-hub/motor failures can still
prevent parking. This recovery does not apply to legacy autos or park-only `8`.

Telemetry shows `Pinpoint recovery`, retries used/limit, stable recovery samples
and `Recovery parking only`. Tune `PINPOINT_RECOVERY_*` in
[PreloadedHiveAutoConfig.java](../TeamCode/src/main/java/org/firstinspires/ftc/teamcode/config/PreloadedHiveAutoConfig.java).
