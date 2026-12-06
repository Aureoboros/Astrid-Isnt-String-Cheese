# Park-only autonomous: 8

Choose **8** on Driver Station. During INIT, D-pad left selects Red and D-pad
right selects Blue, on either controller. Place the robot at the displayed start
pose. Play confirms placement and immediately starts one straight path to park.
Default alliance is Red.

| Alliance | Start (inches, heading) | Park (inches, heading) |
| --- | --- | --- |
| Red | (−36,−63,90°) | (−61,48,180°) |
| Blue | (36,63,−90°) | (61,−48,0°) |

Movement uses the shared Pedro follower and Pinpoint localization at 70% maximum
power, with the current 3-inch / 5-degree settled arrival criteria. It uses the
current practice movement deadlines and stops on Driver Station STOP or a drive/
localization fault. Actual end pose and alliance are handed off to tournament
teleop. Start coordinates assume the robot is physically placed as shown.

No hive approach, pickup, shot or tag detection runs. Shooter, intake, gate,
turret and flowerServo are not initialized by this mode. Hardware requirements
are the four drive motors and Pinpoint.

`opmodes/Eight.java` registers **8** and disables mechanisms.
`navigation/ParkOnlyAutoRoute.java` supplies the single parking destination,
shared with `PreloadedHiveAutoConfig` and mirrored for Blue. The shared
`BiobuzzHiveAuto` executor performs the actual movement and pose handoff.

The old **8** entry was `FortyEight.java` and ran three batches with two flowers.
That routine now appears as **BIOBUZZ: 3 Batches + Park (Legacy)**. The separate
`EightJustEight.java` still appears as **BIOBUZZ: Preload Only + Park**.

The debug build and all 469 unit tests passed. Park-only simulations cover Red
and Blue at faster/slower assumed speeds, a single direct leg, no scoring,
parking completion, and nominal field/own-half/hive-frame footprint clearance.
These are geometric simulations; real Pedro tracking and obstacle clearance
still depend on the field and robot.
