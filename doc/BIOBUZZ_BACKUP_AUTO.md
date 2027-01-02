# AutoBBackup and AutoRBackup

Select **AutoBBackup** (Blue) or **AutoRBackup** (Red) on the Driver Station.
The alliance is locked. Place the robot at the displayed start; Play confirms
placement and starts the route.

1. Shoot four preloads at hive 1.
2. Pick up four from the alliance garden.
3. Shoot those four at the same hive-1 position.
4. Pick up four from flower 1.
5. Shoot those four at the same hive-1 position, then park.

This is **three batches / 12 estimated nectars at hive 1**, with two pickups.
It does not visit flower 2 or shoot at hive 2.

| Robot-center pose | Blue (X, Y, heading) | Red (X, Y, heading) |
| --- | --- | --- |
| Start | (33, 63, −90°) | (−33, −63, 90°) |
| Hive 1, all three batches | (16, 45, −90°) | (−16, −45, 90°) |
| Garden pickup, 2-second attempt | (57, 60, 90°) | (−57, −60, −90°) |
| Flower 1 pickup | (52.93, 24, 0°) | (−52.93, −24, 180°) |
| Park | (61, −48, 0°) | (−61, 48, 180°) |

Coordinates are inches from field center; headings follow the existing field
map. Approaches use the existing outer corridor, separated garden strafe/turn,
eight-inch garden creep, flower-1 depth adjustment and corner parking. The final
flower return backs out, turns in the corridor and returns to hive 1.

**Current mode is live:** `PreloadedHiveAutoConfig.DRY_RUN = false`.
Intake, gate, Shoot1 and camera operate. Both backup entries use the same auto
route drive power (**70%**), final 8-inch flower pickup pass (**35%**), PID/localizer tuning,
tolerances, unlimited movement budget, action-error continuation and
STOP checks. Backup routes retain their previous frozen-position fault behavior;
the new five-second skip-on-stall policy applies to the primary two-tip modes.

Backup shots use the same continuous feed as primary Red/Blue: **3200-RPM reverse
Shoot1 / 80-RPM reverse gate / 435-RPM forward intake**. Each reached shooting phase
runs a fresh two-second encoder-credited feed after RPM/pose readiness. Missing tags,
an already tipped hive or a previous batch failure do not suppress the next phase.
Counts remain UNKNOWN, without a nectar sensor. See
[continuous live operation](BIOBUZZ_PRELOADED_HIVE_AUTO.md#live-mechanism-operation).

The existing autonomous end-pose/alliance handoff is retained, so TeleTourney or
TeleOpTourney can continue bumper navigation from the actual parked pose.

Quick edits:

- `opmodes/AutoBBackup.java`, `AutoRBackup.java`: Driver Station names/alliance.
- `opmodes/BackupHiveAutoBase.java`: shared backup runtime settings.
- `navigation/BackupHiveAutoRoute.java`: sequence and flower-to-hive-1 return.
- `navigation/PreloadedHiveAutoRoute.java`: shared garden/flower/park geometry.
- `config/PreloadedHiveAutoConfig.java`: dry run, motor RPM, offsets and tolerances.

Validation covers registration, exact stage order, all three shots at hive 1,
continuous feeding and unknown-inventory continuation, mirrored route/field clearance simulations in
dry and synthetic-live modes, and continuous-feed RPM/pose startup guards. These are offline
checks; real pickup/feeding behavior and field clearance still need robot testing.

## Intake and gate coordination

Primary Red/Blue and backup autos initialize the intake encoder controller without
running it during INIT. At Play, intake and gate capture their current positions
and HOLD; they keep holding through route travel and between batches. Intake
uses the shared 435-RPM motor profile and forward target.

Before each shooting approach, Shoot1 spins up and intake starts forward while the
gate holds. Each reached shooting phase then feeds continuously at the shared settings,
with intake pausing only during gate jam recovery. Stage cleanup restores HOLD/OFF.

Pickups run the same intake subsystem forward at 435 RPM. Flower 1 starts intake
before the final straight 8-inch collection approach, then returns it to HOLD.
Hold captures the encoder target once per transition; repeated commands do not
follow an external push. Intake telemetry shows RUN/HOLD, commanded/measured RPM
and hold target/error. STOP, positioning faults and final OpMode cleanup release
holding torque and stop all mechanisms. Dry run still initializes no mechanisms.

Gate speed and direction follow the validated TeleTourney settings through
`RobotConfig.TeleTourney.GATE_RPM` (80) and `RobotConfig.GateMotor.START_REVERSED`
(true). Auto feed-progress counting treats negative encoder travel as feeding;
jam recovery travels in the opposite direction and must regain that travel
before crediting feed progress.

Gate feeding starts only at the shooting pose, after measured Shoot1 RPM is
within 150 RPM of the signed 3200-RPM target for 0.25 seconds. Tags are telemetry only for continuous shooting. Spin-up starts on every shooting approach, including refills and
backup batches. Pickups and parking keep Shoot1 off. Movement, gate recovery
and telemetry updates remain nonblocking during spin-up.


Flower 1 approach uses `flowerServo` **0.91** and a **5.5-in shorter approach**;
Play and post-pickup commands are **0.83**. Garden remains stowed. Shared flower
pickup geometry and servo deployment match the primary autos.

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
