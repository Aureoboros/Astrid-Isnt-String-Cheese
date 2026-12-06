# Red / Blue autonomous simulation — December 6, 2026

Primary and backup final pickup approaches now use **70%** drive power, the same
as normal travel. The former 15% slow-creep power is removed. Tuned endpoint
coordinates and approach spacing are unchanged: Blue garden (57,60), flowers
(52.93,24) / (24,−52.93); Red mirrors them. Shooting targets match bumpers.

Primary four-batch modes skip a stage after **5 seconds without meaningful
progress**, stop its mechanisms, and attempt the next stage through the outer
corridor from the actual pose. All seven stages are attempted before parking.
Stalled intermediate parking waypoints are skipped; a stalled final leg stops
without claiming arrival. STOP or an unusable Pinpoint pose still stops driving.

The build and all **478 tests passed**. Simulations inject a movement stall into
each primary stage for both alliances, plus failed tag waits at all four shooting
stages. Every such run attempts all seven stages and parks. Sampled recovery
paths pass nominal hive-frame/field-clearance checks. Progress-timer tests also
cover long successful moves, stalled turns and flickering tags.

## Illustrative timing

The faster profile assumes full-power 100 in/s and 360°/s; the slower profile
assumes 20 in/s and 72°/s. At 70% these become 70 / 14 in/s and 252 / 50.4°/s.
This is ideal kinematics with exact-target settling and synthetic vision/RPM.
It does not model Pedro dynamics, friction, acceleration, actual feeding, servo
transit or camera latency. Actual robot times require measured speed/load data.

Garden final approach and hold share a **2-second intake budget**. Flowers retain
their 1.5-second pickup hold. The simulator assumes four available per pickup
for synthetic shot testing; real garden count remains UNKNOWN. Twenty-ms model
steps can make a 1.5-second hold appear as 1.52 seconds.

| Pickup | Faster travel to approach | Final approach | Hold | Total | Slower travel to approach | Final approach | Hold | Total |
| --- | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| Garden | 1.94 s | 0.24 s | 1.78 s | **3.96 s** | 7.54 s | 0.70 s | 1.32 s | **9.56 s** |
| Flower 1 | 1.12 s | 0.24 s | 1.52 s | **2.88 s** | 3.88 s | 0.68 s | 1.50 s | **6.06 s** |
| Flower 2 | 0.98 s | 0.24 s | 1.52 s | **2.74 s** | 3.80 s | 0.68 s | 1.50 s | **5.98 s** |

Both alliances have the same modeled timing. Pickup total includes travel from
the previous shot and ends before retreat. Final approach is at normal speed.

| Stage complete (cumulative from Play) | Faster | Slower |
| --- | ---: | ---: |
| Preload shot | 5.94 s | 8.10 s |
| Garden pickup | 9.90 s | 17.66 s |
| Garden batch shot | 16.76 s | 30.58 s |
| Flower 1 pickup | 19.64 s | 36.64 s |
| Flower 1 batch shot | 26.82 s | 50.96 s |
| Flower 2 pickup | 29.56 s | 56.94 s |
| Flower 2 batch shot | 35.48 s | 66.62 s |
| Park | **36.80 s** | **72.02 s** |

These are unlimited-practice scenarios, not proof of meeting a 30-second match
deadline. Current backup modes also use full-speed pickups but retain their
previous frozen-position abort policy.

## Run again

```sh
./gradlew -Dorg.gradle.java.home='/Applications/Android Studio.app/Contents/jbr/Contents/Home' :TeamCode:testDebugUnitTest --tests '*HiveRouteMovementSimulationTest' --tests '*BackupHiveAutoRouteTest' --tests '*AutoStepProgressTest' --no-daemon
```

Detailed timestamps are in `TeamCode/build/test-results/testDebugUnitTest/` XML
output. `HiveRouteMovementSimulator` is test-only and never commands hardware.
Production progress policy is in `AutoStepProgress` and `BiobuzzHiveAuto`.
