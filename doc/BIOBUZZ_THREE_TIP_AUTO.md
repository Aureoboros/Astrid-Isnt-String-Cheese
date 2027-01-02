# Blue / Red 3 Tips + Park

![Red and Blue three-tip path with numbered pickups, shots and final parking](media/BIOBUZZ_THREE_TIP_PATH.png)

The PNG comes from compiled production waypoints, including the final parking leg
after the third tip attempt. Regenerate after building TeamCode with
`python tools/diagrams/three_tip.py` (requires Pillow and Android Studio's Java).

Enabled Driver Station entries: **3TipB** and **3TipR**. Alliance is locked; Play confirms the displayed
right-aligned B1/E6 start. The existing 1-tip, two-tip and backup routes are unchanged.

| Order | Action | Planned result |
| --- | --- | --- |
| 1 | Shoot four preloads at hive side 1 | First tip attempt |
| 2 | Pick up four from the alliance garden | Refill |
| 3 | Shoot four at hive side 2 | First batch on side 2 |
| 4 | Pick up four from flower 2 | Refill |
| 5 | Shoot four again at hive side 2 | Second tip attempt |
| 6 | Pick up four loose pollen at the side-wall midpoint | Refill |
| 7 | Shoot four at hive side 1 | First batch of the new side-1 cycle |
| 8 | Pick up four from flower 1 | Refill |
| 9 | Shoot four again at hive side 1 | Third tip attempt |
| 10 | Return through the outer corridor to park | Stop and brake |

After flower-2 pickup, stage 5 turns in place at the pickup pose and then drives
directly to the hive-side-2 shooting pose. The former retreat and intermediate
field waypoint remain removed; rotation is no longer blended with translation.

Both flower pickups use the intake encoder rather than a fixed dwell. Intake starts
before the final straight 8-inch approach and counts four physical picker contacts
across that movement. With eight contacts per output-shaft revolution, that is one-half
output-shaft revolution;
if fewer than four contacts occur during the approach, intake continues at the target
for only the remainder. If contact four occurs during the approach, intake enters HOLD
immediately while the robot completes that one drive. A
two-second timeout prevents a stalled intake from trapping the route. Garden and
side-wall field pickups retain their existing timing.

Both flower entries now turn once before translation and end at one calculated
creep-start pose before making one straight 8-inch pickup pass. Flower 2 needs one
translation. Flower 1 retains one additional clearance translation along Y=±45 because
the direct shot-to-creep-start line crosses the hive footprint; its old zero-distance
turn waypoint is removed and the executor does not retry the flower approach.

These are five planned four-pollen batches, not measured counts. Each shot now uses
the same two-second continuous feed as the 2-tip autos after RPM/pose readiness. Shooter is 3200 RPM
reverse, gate 80 RPM reverse, intake 435 RPM forward, and drive power 70%.
The final 8-inch Flower 1 and Flower 2 pickup passes use 35%; their transit remains 70%.
Shoot1 starts at Play and remains at target RPM through every travel, pickup,
shooting, and parking stage; STOP, a hardware fault, or final OpMode cleanup stops it.
Gate jam recovery remains active and intake pauses while the gate recovers.

| Robot-center pose (inches, degrees) | Red | Blue |
| --- | --- | --- |
| Start | (−33, −63, 90°) | (33, 63, −90°) |
| Hive side 1: shots 1, 4, 5 | (−27, −46, 90°) | (27, 46, −90°) |
| Hive side 2: shots 2, 3 | (−27, 46, −90°) | (27, −46, 90°) |
| Garden pickup | (−57, −60, −90°) | (57, 60, 90°) |
| Flower 2 pickup | (−24, 52.93, 90°) | (24, −52.93, −90°) |
| Field pickup at wall midpoint | (−60, 0, 180°) | (60, 0, 0°) |
| Flower 1 pickup | (−52.93, −24, 180°) | (52.93, 24, 0°) |
| Park: near side | (−61, 24, 180°) | (61, −24, 0°) |

The field-pickup target is at Y=0, halfway along each alliance side wall. Intake
starts at the existing X=±44 aligned position and remains on for one straight
16-inch pass toward the wall at **35% drive power**. The robot-center target is
X=±60, leaving the front edge of the configured 18-inch robot 3 inches from the
wall. Tune `FIELD_PICKUP_WALL_CLEARANCE_INCHES` if the measured chassis/intake
geometry requires it. The two preceding route points are fast safety transit around
the hive, not separate pickup attempts. The single pass has no
stationary pickup dwell or repeated picker cycle afterward. Garden intake retains its two-second
total approach/dwell budget. FlowerServo stows at 0.83, deploys to 0.91 only for
flower 2 and flower 1, and stows again afterward; field pickup uses 0.83.

The route targets three tips under the requested staged-hive assumption. Timed
feeding does not prove that four pollen were shot or that a hive tipped. Limelight
high-to-low observations are telemetry, not a shot gate. When returning to hive
side 1 after the field pickup, the prior tip detector is replaced; fresh high-to-low evidence
is required to count another tip rather than reuse the first tip's latched state.
This preserves detector state during the two batches of that new cycle.

Every shooting phase starts fresh even if an earlier phase failed. Five seconds
without progress skips a stage and attempts the next one. STOP, invalid Pinpoint
or drive faults still stop movement; this does not include TestRecovery-branch code.
Parking uses the actual current pose and saves the final Red/Blue pose for teleop.

The existing untimed practice setting applies. Kinematic simulations of the full
route at 70% power completed both alliances with about 674.58 inches of travel:
31.34 seconds for the illustrative 100-in/s, 360-deg/s full-power profile, and
83.88 seconds for 20-in/s, 72-deg/s. These are not measured robot timings or
Pedro PID simulations; the current route is longer than the 30-second match AUTO.
Injected individual-stage failures and five failed shooting phases still attempt
later stages and park when simulated localization/drive remains healthy.

Files: `BluePreloaded3tipHiveAuto.java` / `RedPreloaded3tipHiveAuto.java` enable
the entries. `Preloaded3tipHiveAuto.java` supplies live settings;
`Preloaded3tipHiveAutoRoute.java` owns sequence and corridor geometry;
`Preloaded3tipHiveAutoConfig.java` owns feed time and the field-pickup tuning point.
Shared motion, shooting, pickup and shutdown remain in `BiobuzzHiveAuto.java`.
