# Current simulation geometry

Primary and backup simulations now use the corrected +X-Blue frame and shared
flower targets (including the 5.5-inch deployed arm): Red (−52.93,−24) / (−24,52.93), Blue (52.93,24) / (24,−52.93). Garden pickup is now Red (−57,−57), Blue (57,57): its lateral approach is three inches shorter.
Both flower creeps are 8 inches. Bumpers use X=±16, Y=±45 and nominal 44/51-in
corridors. The numerical timing examples below predate this geometry update;
current Java tests execute the new routes. These tests model ideal motion,
not Pedro dynamics, real field clearance, actual pickup or motor performance.

# Red / Blue movement simulation

`HiveRouteMovementSimulationTest` runs the current Blue/Red four-batch garden-first plan using
the production route coordinates, configuration, inventory model, and shot state
machine. The test-only `HiveRouteMovementSimulator` supplies idealized movement
and synthetic vision/RPM. No robot hardware is commanded and no runtime settings
are modified.

This is **not** a simulation of the Android OpMode, Pedro PID/follower dynamics,
motor directions, Pinpoint, floor friction, acceleration, camera calibration, or
real nectar counts. Speed/power scaling is assumed linear, not measured. Position
and heading interpolate concurrently; each leg settles at its exact endpoint for
at least 0.1 seconds. This is slightly more conservative than the executor's
current 3-inch/5-degree route tolerance (1 inch at pickups).
The default unmeasured tag map skips the
position correction, just as the executor does. A measured-map correction and its
latency are not modeled.

## Current four-batch garden-first Red/Blue configuration

Ran the current route with live-mechanism dwell/shot timing and the actual
`PreloadedHiveAutoConfig` unlimited movement deadlines. Both alliances completed
all seven stages, four simulated four-nectar batches, a garden pickup, two flower
pickups and two
synthetic tip confirmations, then parked. Sampled paths were 180° mirrors and
passed field/own-half footprint and nominal hive-frame clearance checks.

| Assumed full-power translation / rotation | Red | Blue | Modeled elapsed |
| --- | --- | --- | --- |
| 100 in/s / 360°/s | Parked (−61, 48) | Parked (61, −48) | 46.60 s each |
| 20 in/s / 72°/s | Parked (−61, 48) | Parked (61, −48) | 124.48 s each |

The current 35% drive cap scales those illustrative translation rates to 35 and
7 in/s. These are assumed rates, not measured speeds or predictions of actual
robot duration. The runs use the current unlimited practice timing and do not
establish completion within a 30-second match.

| Stage completed, both alliances | Nominal profile | Slow profile |
| --- | --- | --- |
| Preloaded batch of 4, side 1 | 6.70 s | 12.06 s |
| Garden pickup | 11.50 s | 27.92 s |
| Garden batch of 4, first-side tip | 19.60 s | 47.44 s |
| Flower 1 pickup | 23.74 s | 59.96 s |
| First batch of 4 on opposite side | 32.92 s | 84.00 s |
| Flower 2 pickup | 37.26 s | 98.50 s |
| Second batch of 4, opposite-side tip | 44.18 s | 113.62 s |
| Parking | 46.60 s | 124.48 s |

Separately, `GatedAutoBatchTest` passed normal four-batch feeding (tip confirmation after batches 2/4), temporary-jam
recovery without crediting stalled travel, persistent-jam shutdown and blocking
feed when the shooter is not ready. Start-policy/config/registration tests confirm
both current entries remain enabled with live mechanisms, 2900-RPM reverse
Shoot1, 60-RPM forward gate, Play confirmation, and unlimited movement timing.
The new TeleOp bumper navigation, periodic tag correction and strafe heading hold
are not used by these autonomous entries. The production route now visits the garden between the two side-1 batches,
then uses flower 1 and flower 2 for the two side-2 batches. Driver Station names
are **BIOBUZZ: Red/Blue 4 Batches + Park**. The current simulator uses the
production 20-second batch timeout and live/unlimited settings; 16 feeds and
eight per tag cluster are verified by the route/inventory tests.

## Historical three-batch results under illustrative assumptions


The nominal profile assumes 100 in/s translation and 360 deg/s rotation at full
power: 35 in/s and 126 deg/s at the configured 0.35 drive-power cap. Pickup creeps
use the configured 0.15 power. The slower profile halves both assumed full-power
rates. These are example rates, **not estimates of this robot's actual speed**.

| Scenario (both alliances) | Modeled elapsed time | Result |
| --- | --- | --- |
| Nominal driving-only, timed baseline | 16.38 s | All five stages complete; 319.5-inch route; parked |
| Slower driving-only, timed baseline | 24.96 s | Three stages complete; scoring interrupted; parked |
| Stalled translation, timed baseline | 5.02 s | Leg timeout; no blind parking attempt |
| Nominal motion plus synthetic live timing, timed baseline | 23.06 s | Three stages complete; interrupted approaching flower 2; parked |
| Very slow driving-only, current unlimited practice | 71.42 s | All five stages complete; 319.5-inch route; parked |

The unlimited-practice scenario uses illustrative full-power rates of 20 in/s and
72 deg/s, no overall deadline, and no movement-leg timeout. Separate tests confirm
an individual leg can exceed 30 seconds and the full route still completes, and
a stalled simulation waits past the old deadline until a synthetic Driver Station
STOP at 40 seconds. The simulator's synthetic STOP is not a runtime time limit.

The historical three-batch results include six-inch flower depth with three inches of extra reach for
both flowers and another four inches for flower 2,
the earlier flower-2 heading turn, six-inch opposite-shot
backoff, and corner parking. Red ends at **(-61, 48)** and Blue at **(61, -48)**.
Sampled trajectories are
180-degree mirrors. Tests check the starting-size footprint stays inside the
field/own half and outside the nominal hive frame. Flower openings, hive cell
sweep, obstacles, teammates, and actual intake reach are not represented.
The pickup approaches stop six inches short of the original approach; targets
stop three inches short of the original pickup position for flower 1 and at the
Historical runs used 11-inch/15-inch creeps. Current shared geometry uses 8-inch creeps for both flowers, 3.57-in nominal retrieval depth and 1-in clearance, with no extra reach offsets.
Pickup arrival uses a one-inch tolerance in the OpMode; simulation still settles
at exact endpoints. Exact-endpoint simulation does not
validate intake reach, clearance with real tracking error, or overshoot. Test the
pickup approaches cautiously on the physical field.

The synthetic live scenario calls `HiveShotController` with ideal RPM readiness,
high-tag stability after 0.3 seconds, and a required tip 0.4 seconds after pulse
four completes. It includes the configured 1.5-second pickup dwells. Actual delays
may differ substantially; the scenario does not bypass live commissioning gates.

The historical timed baseline uses the legacy 28-second budget with seven
seconds reserved for parking. Current Red/Blue four-batch entries use unlimited
practice timing even with live mechanisms enabled. Driver Station STOP and
hardware/vision/feed faults remain active; the app cannot override the Driver
Station timer. Actual intake reach, nectar counts, real tag detection and Pedro
tracking under floor friction require robot testing.

## Build and test status

The Android debug build and all **379 unit tests passed**, including all eight
movement simulation tests and the four gate/batch simulation tests.

## Run again

From the project root:

```sh
./gradlew -Dorg.gradle.java.home='/Applications/Android Studio.app/Contents/jbr/Contents/Home' :TeamCode:testDebugUnitTest --tests '*HiveRouteMovementSimulationTest' --tests '*GatedAutoBatchTest' --no-daemon
```

Detailed stage timestamps are in the simulation test's standard output in
`TeamCode/build/test-results/testDebugUnitTest/TEST-org.firstinspires.ftc.teamcode.navigation.HiveRouteMovementSimulationTest.xml`.
The HTML test report is `TeamCode/build/reports/tests/testDebugUnitTest/index.html`.
Change the illustrative profiles in the test to match measured on-robot rates;
these changes affect only offline simulation, not drivetrain configuration.
