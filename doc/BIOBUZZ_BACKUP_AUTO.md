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
| Start | (36, 63, −90°) | (−36, −63, 90°) |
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
route drive power (**70%**), final pickup approach (**70%**), PID/localizer tuning,
tolerances, unlimited movement budget, action-error continuation and
STOP checks. Backup routes retain their previous frozen-position fault behavior;
the new five-second skip-on-stall policy applies to the primary four-batch modes.

Backup shots use fixed four-feed batches at the
existing **3200-RPM reverse Shoot1 / 40-RPM reverse gate** settings. They wait
for shooter RPM and robot pose, retain gate jam/feed fault checks, and credit
feed pulses from gate encoder movement. They do not require a visible high tag
or end a batch on a high-to-low tip. This lets the third batch be attempted even
if the first two tipped the hive; it does not claim a tip or guarantee nectar
delivery from that unchanged shooting pose. The primary four-batch autos retain
their high-tag and tip-confirmation behavior.

The existing autonomous end-pose/alliance handoff is retained, so TeleTourney or
TeleOpTourney can continue bumper navigation from the actual parked pose.

Quick edits:

- `opmodes/AutoBBackup.java`, `AutoRBackup.java`: Driver Station names/alliance.
- `opmodes/BackupHiveAutoBase.java`: shared backup runtime settings.
- `navigation/BackupHiveAutoRoute.java`: sequence and flower-to-hive-1 return.
- `navigation/PreloadedHiveAutoRoute.java`: shared garden/flower/park geometry.
- `config/PreloadedHiveAutoConfig.java`: dry run, motor RPM, offsets and tolerances.

Validation covers registration, exact stage order, all three shots at hive 1,
12-feed inventory accounting, mirrored route/field clearance simulations in
dry and synthetic-live modes, and fixed-batch RPM/pose guards. These are offline
checks; real pickup/feeding behavior and field clearance still need robot testing.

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


Flower 1 approach uses `flowerServo` **0.90** and a **5.5-in shorter approach**;
Play and post-pickup commands are **0.83**. Garden remains stowed. Shared flower
pickup geometry and servo deployment match the primary autos.

## Pinpoint recovery

Both backup entries use the same bounded stationary Pinpoint retry and parking-only
recovery as the primary Red/Blue autos. See
[Pinpoint recovery and parking](BIOBUZZ_PRELOADED_HIVE_AUTO.md#pinpoint-recovery-and-parking).
The older frozen-position watchdog still aborts a backup when READY pose stops
changing; recovery here handles invalid status/data or I2C read faults.
