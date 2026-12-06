# Red / Blue autonomous movement simulation

Simulation rerun December 5, 2026 with the current production waypoints: Blue
hive at +X, garden (57,57) with the shortened lateral approach, and flowers
(52.93,24) / (24,−52.93) with the 5.5-inch flowerServo reach correction. Red is
mirrored by 180°. Shooting targets now match bumper poses: Blue side 1 (16,45,−90°),
side 2 (16,−45,90°); Red mirrors them. Travel power is 70%; final pickup creep power is 15%.

Both primary four-batch routes completed all seven stages, estimated 16 feeds,
two synthetic hive tips, and parking. Both backups completed their five stages,
estimated 12 feeds, and parking. All 10 route/simulation tests passed, including
mirroring, nominal footprint clearance and modeled abort scenarios.

## Timing assumptions

These are ideal kinematic simulations, not measured robot times. The faster
profile assumes full-power speed of 100 in/s and 360°/s; the slower profile
assumes 20 in/s and 72°/s. At 70% power these become 70 / 14 in/s and 252 / 50.4°/s.
Pickup speeds are 15 / 3 in/s. Speed scales linearly with commanded power in the
model. Acceleration, Pedro PID behavior, friction, obstacles, servo transit time,
vision correction latency, shooter spin-up and actual gate feeding/jams are not
modeled. Synthetic shooting uses the production shot controller with ideal RPM
and tag inputs, not a complete simulation of the gated OpMode executor.

Each movement settles at its exact target for at least 0.1 s. Each live pickup
then holds intake for the configured 1.5 s. The simulation uses 20-ms steps, so a
hold may appear as 1.52 s. Real movement may finish earlier within tolerance or
later due to settling; real feeding can also take longer.

## Pickup breakdown: primary Red and Blue

Approach includes travel from the preceding shooting position and intervening
turns/waypoint settling. Creep is the final 5-inch garden or 8-inch flower move,
including settling. Total ends when pickup completes, before retreat.

| Pickup | Faster approach | Creep | Intake hold | Total | Slower approach | Creep | Intake hold | Total |
| --- | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| Garden | 1.94 s | 0.46 s | 1.52 s | **3.92 s** | 7.54 s | 1.80 s | 1.52 s | **10.86 s** |
| Flower 1 | 1.12 s | 0.66 s | 1.52 s | **3.30 s** | 3.88 s | 2.78 s | 1.50 s | **8.16 s** |
| Flower 2 | 0.98 s | 0.66 s | 1.52 s | **3.16 s** | 3.80 s | 2.78 s | 1.50 s | **8.08 s** |

Both alliances have identical modeled times. Backup garden and flower-1 pickup
durations match these values; backups do not visit flower 2.

## Full primary route timeline

Times below are cumulative from Play, including ideal synthetic shooting.

| Stage completed | Faster profile | Slower profile |
| --- | ---: | ---: |
| Shoot 4 preloads, hive side 1 | 5.94 s | 8.10 s |
| Garden pickup | 9.86 s | 18.96 s |
| Shoot garden batch, hive side 1 | 16.68 s | 31.66 s |
| Flower 1 pickup | 19.98 s | 39.82 s |
| Shoot flower-1 batch, hive side 2 | 27.16 s | 54.14 s |
| Flower 2 pickup | 30.32 s | 62.22 s |
| Shoot flower-2 batch, hive side 2 | 36.24 s | 71.98 s |
| Park | **37.56 s** | **77.38 s** |

Primary modeled route length is 388.00 inches. Backup modeled route length is
397.86 inches; its total with synthetic shooting is **28.44 s / 60.62 s** under
the faster/slower assumptions. Backup pickup completion timestamps are garden
9.58 / 18.68 s and flower 1 19.68 / 39.52 s.

These runs use the current unlimited practice movement deadlines. They do not
establish completion within a 30-second autonomous period; Driver Station STOP
still ends the real OpMode. Timed baseline and synthetic STOP tests separately
exercise interruptions without changing deployed settings.

## Run again

From the project root:

```sh
./gradlew -Dorg.gradle.java.home='/Applications/Android Studio.app/Contents/jbr/Contents/Home' :TeamCode:testDebugUnitTest --tests '*HiveRouteMovementSimulationTest' --tests '*BackupHiveAutoRouteTest' --no-daemon
```

`HiveRouteMovementSimulator.java` now records approach, creep, hold and cumulative
completion times for each pickup. Output is in the simulation and backup test
XML files under `TeamCode/build/test-results/testDebugUnitTest/`; the HTML report
is `TeamCode/build/reports/tests/testDebugUnitTest/index.html`.

To obtain robot-specific estimates, replace the illustrative full-power linear
and angular rates in the tests with measured rates. Offline profile changes do
not affect drivetrain configuration. No robot hardware is commanded by these tests.
