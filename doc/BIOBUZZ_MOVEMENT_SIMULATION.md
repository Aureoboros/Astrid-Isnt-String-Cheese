# Red / Blue autonomous simulation — December 6, 2026

Primary and backup normal transit uses **70%** drive power. The final straight
8-inch Flower 1/2 pickup pass uses **35%** to reduce Pedro overshoot/reapproach;
transit to its creep start remains at 70%. Tuned endpoint
coordinates and approach spacing are unchanged: Blue garden (57,60), flowers
(52.93,24) / (24,−52.93); Red mirrors them. Shooting targets match bumpers.

Primary two-tip modes skip a stage after **5 seconds without meaningful
progress**, stop its mechanisms, and attempt the next stage through the outer
corridor from the actual pose. All five stages are attempted before parking.
Stalled intermediate parking waypoints are skipped; a stalled final leg stops
without claiming arrival. STOP or an unusable Pinpoint pose still stops driving.

The build and all **536 tests passed**. Simulations inject a movement stall into
each primary stage for both alliances, plus failed shooting waits at all three shooting
stages. Every such run attempts all five stages and parks. Sampled recovery
paths pass nominal hive-frame/field-clearance checks. Progress-timer tests also
cover long successful moves, stalled turns and flickering tags.

## Illustrative timing

The faster profile assumes full-power 100 in/s and 360°/s; the slower profile
assumes 20 in/s and 72°/s. At 70% these become 70 / 14 in/s and 252 / 50.4°/s.
This is ideal kinematics with exact-target settling and synthetic vision/RPM.
It does not model Pedro dynamics, friction, acceleration, actual feeding, servo
transit or camera latency. Actual robot times require measured speed/load data.

Garden final approach and hold share a **2-second intake budget**. The primary
two-tip flower-2 pickup models four physical picker contacts—one-half intake output-shaft
revolution at 435 RPM—after arrival;
other routes retain their 1.5-second pickup hold. Live simulations use the production continuous-shot controller, ideal RPM/gate
feedback, and a two-second feed duration. Nectar counts and tip outcomes remain
UNKNOWN; the explicit driving-only simulator still uses hypothetical four-count inventory. Twenty-ms model
steps can round the encoder-cycle duration upward slightly.

| Pickup | Faster travel to approach | Final approach | Hold | Total | Slower travel to approach | Final approach | Hold | Total |
| --- | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| Garden | 1.90 s | 0.24 s | 1.78 s | **3.92 s** | 7.54 s | 0.70 s | 1.32 s | **9.56 s** |
| Flower 2 | 1.08 s | 0.24 s | 0.14 s / 4 contacts | **1.46 s** | 4.38 s | 0.68 s | 0.14 s / 4 contacts | **5.20 s** |

Both alliances have the same modeled timing. Pickup total includes travel from
the previous shot and ends before retreat. Final approach is at normal speed.

| Stage complete (cumulative from Play) | Faster | Slower |
| --- | ---: | ---: |
| Preload shot | 3.32 s | 5.50 s |
| Garden pickup | 7.24 s | 15.06 s |
| Garden batch at side 2 | 12.14 s | 28.30 s |
| Flower 2 pickup | 13.60 s | 33.50 s |
| Flower 2 batch / side-2 tip | 17.02 s | 40.38 s |
| Park | **18.42 s** | **45.70 s** |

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
