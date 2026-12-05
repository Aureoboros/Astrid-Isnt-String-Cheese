# TeamCode guide

The robot code is organized by responsibility so OpModes stay small and hardware or control logic
can be reused between TeleOp and Autonomous.

For file locations and settings to edit, see the [quick-change reference](../doc/QUICK_CHANGES.md).

## How the code fits together

| Package | Responsibility |
| --- | --- |
| `config` | Hardware-map names and tunable robot-wide values |
| `control` | Generic feedback controllers |
| `drive` | Hardware-independent drivetrain values and mecanum math |
| `localization` | Pinpoint odometry, Limelight AprilTag ranging, and pose models |
| `navigation` | Waypoints and field-to-robot pose control |
| `subsystems` | Classes that own and command physical robot hardware |
| `telemetry` | Driver Station and Dashboard presentation |
| `opmodes` | Match lifecycle and coordination of the other modules |
| `pedroPathing` | Pedro follower configuration, chassis adapter, and tuning suite |

`LimelightTeleOp` reads the gamepad and passes movement commands to `MecanumDrive`.
`LimelightAutoNav` passes each `Waypoint` and the current `PoseEstimate` to
`HolonomicPoseController`, then sends the resulting drive command to `MecanumDrive`.
`RobotLocalization` updates two independent components. `PinpointOdometryLocalizer` reads fused
translation and heading from the Pinpoint odometry computer; it is the only source of the
field pose used for navigation. `AprilTagTracker` uses Limelight only to measure each visible tag
relative to the robot; tag observations never modify the odometry pose.
`LocalizationTelemetry` displays both sets of data without coupling them to Driver Station or
Dashboard code.

`TeleTourney` and `Pedro Auto Nav` use Pedro's follower and `PinpointLocalizer` directly. Their
translation and heading come from `pinpoint`, with two pods and its onboard IMU. `Limelight TeleOp` and
`Limelight Auto Nav` retain the custom stack described above as separate OpModes.

## Robot configuration names

For the 2026–27 BIOBUZZ field coordinate matrix, red/blue wall-aligned start presets, and INIT
selection in `BIOBUZZ: Field Location Auto`, see [BIOBUZZ field locations](../doc/BIOBUZZ_FIELD_LOCATIONS.md).
This new OpMode uses absolute field coordinates; existing local-origin diagnostics are unchanged.

For the Driver Station-listed two-tip-and-park autonomous draft, its plotted red/blue routes, shooting interlocks
and required physical commissioning, see [BIOBUZZ hive autonomous](../doc/BIOBUZZ_HIVE_AUTO.md).

These names are case-sensitive and must exactly match the devices configured on the Robot
Controller. Change them in `RobotConfig.Hardware` if the configuration uses different names.

| Configured name | Type | Physical location and purpose | Software direction |
| --- | --- | --- | --- |
| `frontLeft` | Motor | Front-left mecanum drive wheel | Forward |
| `frontRight` | Motor | Front-right mecanum drive wheel | Reversed |
| `backLeft` | Motor | Rear-left mecanum drive wheel | Forward |
| `backRight` | Motor | Rear-right mecanum drive wheel | Reversed |
| `pinpoint` | goBILDA Pinpoint Odometry Computer | Control Hub I²C bus 1; forward pod on X, strafe pod on Y | Directions in `RobotConfig.Pinpoint` |
| `limelight` | Limelight 3A | Measures visible AprilTag range and relative height | Not applicable |
| `imu` | Control/Expansion Hub IMU | Used only by the standalone hub IMU test | Not applicable |
| `intake` | Motor | Intake mechanism | Controlled by A and Y |
| `gateMotor` | 1500 RPM motor | Expansion Hub motor port 1; nectar separator upstream of Shoot1 | Test: Gate Motor only; A direction, B start/stop |
| `Shoot1` | 6000 RPM motor with encoder | First shooter wheel | Controlled by X |
| `Shoot2` | 6000 RPM motor with encoder | Second shooter wheel | Controlled by X |
| `servoMotor` | Full-range positional servo | Control Hub servo port 0; Limelight left/right pan mount | Automatic pan or isolated manual position test, after calibration |

Confirmed mechanism wiring: **Expansion Hub motor port 0 = `intake`**, and
**Expansion Hub motor port 2 = `Shoot1`** (motor and encoder). `Shoot2` is not
installed yet. `Test: Shooter` supports this single-motor setup; the dual-shooter
RPM test and other OpModes using `ShooterSubsystem` still require both shooters.
The corresponding entries in `.run/RobotConfig.xml` have been corrected, and the
obsolete `intakeMotor` entry on port 3 removed. The older
odometry/servo entries have now also been removed; Pinpoint on Control Hub I²C bus 1
and the Limelight server address 172.29.2.1 are included.
Configure and activate the confirmed names/ports on the actual Robot Controller;
editing the repository XML does not deploy hardware configuration to the hub.

Added **Expansion Hub motor port 1 = `gateMotor`**, rated **1500 RPM**, for separating
nectar before it enters Shoot1. This replaces the obsolete `yOdo` entry on port 1;
the odometry pods still connect to Pinpoint, not motor ports. `RobotConfig.GateMotor`
records the port/rating. The XML uses the unspecified `Motor` profile until the
exact motor model/gearing/encoder resolution is confirmed; select the matching
profile in the active RC configuration before using encoder-based speed control.
`Test: Gate Motor` initializes only the gate: A swaps direction, B toggles start/stop
on either controller, initially OFF/FORWARD. It uses `GateMotor.TEST_POWER` (20%
open-loop), not encoder RPM control. No automatic feed timing or integration into
TeleTourney/autonomous has been added. See [Gate setup](../doc/GATE_MOTOR_SETUP.md).

Shoot1 uses the confirmed **6000-RPM, 1:1, 28-tick/revolution** goBILDA motor profile.
`GoBilda6000RpmMotor` registers a dedicated configuration entry and corrects only
Shoot1's SDK metadata at runtime (including when the generic series remains selected).
This fixes RPM conversion without changing drive/intake profiles or Shoot2.
See [Shooter setup](../doc/SHOOTER_SETUP.md) for configuration and telemetry checks.

Confirmed servo wiring: **Control Hub servo port 0 = `servoMotor`**, configured as
a **Full Range Servo** (`ServoFullRange` in XML). Servo port 0 is separate from
Control Hub motor port 0. Camera control now uses `Servo` positions, not `CRServo`
power. Automatic image-only pan uses AprilTag horizontal image offset with verified
feedback sign -1 (increasing position turns left), within 0.05–0.35, starting at 0.2.
`ImagePanTracker` handles bounded corrections, settling, target lock and loss.
Robot-space tag measurements are withheld until yaw/geometry calibration. The
optional calibrated mode updates mounting yaw and off-pivot lens offsets on a
background worker; it remains disabled in `CameraPanConfig`. The camera servo
is no longer available as an autonomous pollen feeder. See
[Camera pan setup](../doc/LIMELIGHT_PAN_SETUP.md) for commissioning and controls.

The two right-side motors are reversed in `MecanumDrive`, allowing the same positive drive command
to move all four wheels forward. If a wheel spins the wrong way, first verify the physical motor
position and wiring before changing that direction rule.

The current installed drivetrain swaps and reverses the standard mecanum forward and strafe motor
patterns. `RobotConfig.Drive.SWAP_FORWARD_AND_STRAFE` compensates for that layout, so joystick up is
physical forward, joystick down is backward, joystick left strafes left, and joystick right strafes
right. Set it to `false` if the motor wiring or hub configuration is later changed to the standard
layout.

`RobotConfig.Drive.REVERSE_ROTATION` corrects the installed drivetrain's reversed turn direction.
The two trigger values are subtracted and passed through a signed-square response curve. This keeps
full-trigger rotation at full power while making partial-trigger rotation slower and smoother.

Both odometry pods now plug into the Pinpoint, freeing the two hub motor encoder ports. Configure
the Pinpoint as `pinpoint` on **Control Hub I²C bus 1**, device slot 0. Java hardware-map lookup does
not choose a bus; `RobotConfig.Hardware.PINPOINT_I2C_BUS` documents the required wiring. See
[Pinpoint setup](../doc/PINPOINT_SETUP.md) for wiring and the XML configuration entry.

Set the shared pod resolution, pod directions, and center offsets in `RobotConfig.Pinpoint`.
`FORWARD_POD_Y_INCHES` is positive left of center; `STRAFE_POD_X_INCHES` is positive ahead of
center. The strafe pod is configured at -2 inches (18-inch robot, contact 11 inches
behind the front). The forward-measuring pod is configured at -1 inch: its wheel
contact is 1 inch right of center. At heading 0°,
positive X is forward and positive Y is left. The autonomous route currently resets its starting
pose to `(0, 0, 0°)`.

Limelight reports tag poses in meters; `AprilTagTracker` converts them to inches. For every visible
tag, it provides forward and left offset, horizontal distance, straight-line 3D range, and signed
height relative to the robot origin. Accurate height values require the Limelight's position and
orientation to be configured correctly in the Limelight web interface.

The SDK preserves Limelight's target-in-robot-space axes: X right, Y down, Z forward.
`AprilTagObservation.fromLimelightRobotSpaceInches` maps these to forward = Z,
left = -X, height/up = -Y. This conversion is used by every `AprilTagTracker` consumer,
including telemetry, odometry consistency checks, and hive height detection.
Range is unchanged by this axis conversion; horizontal distance uses forward/left only.

During INIT, the tracker clears pipeline 0's AprilTag ID filter to allow all IDs,
sets tag size to 82.5 mm (approximately 3.25 inches), clears the localization ID filter
when exposed and allow-all is enabled, and preserves the other pipeline settings.
`Test: Limelight` displays the update status.
See [Limelight pipeline setup](../doc/LIMELIGHT_PIPELINE_SETUP.md) for the camera IP,
failure behavior, persistent browser configuration, and tag-size calibration.

## Driver controls

Both gamepads use the same robot-centric driving map:

| Input | Action |
| --- | --- |
| Left stick Y | Drive forward/backward |
| Left stick X | Strafe left/right |
| Left trigger | Rotate left |
| Right trigger | Rotate right |
| Right stick | Unassigned |
| A | Toggle intake motor on/off |
| Y | Toggle intake direction forward/reverse |
| X | Run both shooter motors at their configured target RPM while held |
| B | Toggle camera tracking request in legacy `Limelight TeleOp` |

Gamepad 1 has priority whenever it has active drive input. When gamepad 1 is idle, gamepad 2 can
drive with the same controls. Inputs from the two controllers are never added together, and a 0.05
deadband removes small joystick drift. Telemetry identifies the controller currently in command.

In `Limelight TeleOp`, `TeleOpControlThreads` runs two independent 10 ms control loops. The drive
thread only reads movement inputs and writes drivetrain power. The mechanism thread separately
handles the intake, shooter, and servo buttons. A wait or timed sequence added to the mechanism
thread therefore does not pause drivetrain updates. The main OpMode thread continues localization
and telemetry. Stopping the OpMode—or an exception in either worker—signals both workers to stop
and stops controlled motors. The positional camera servo holds its last angle.

The mechanism buttons above apply to `Limelight TeleOp` on either gamepad. In `TeleTourney`, A
re-anchors the Pedro/Limelight consistency check and B clears it. Its separate mechanism map is
**Y cycles intake FORWARD → STOP → REVERSE → STOP → FORWARD**, **X Shoot1 ON/OFF**,
and **D-pad up/down ±50 RPM** per fresh press on either gamepad, bounded to 0–6000 RPM.
Both motors start OFF; the first Y press starts intake FORWARD. Intake always has a
separate STOP press between directions (allow it to coast down before the next press).
Shoot1 runs REVERSE when enabled (`RobotConfig.TeleTourney.SHOOTER_REVERSED = true`).
Both stop on OpMode exit. Selected shooter speed starts at
`RobotConfig.TeleTourney.SHOOTER_INITIAL_RPM` (4800), can be changed while OFF or ON,
and persists across toggles until the OpMode restarts. The signed running target is
−4800 RPM initially. Separate Shooter Test defaults are unchanged.
Holding a button does not repeat; overlapping controller presses count once until both release.
Simultaneous fresh up/down presses cancel. `TeleTourneyMechanismControls` owns this map.
TeleTourney initializes only `intake` (Expansion motor 0) and `Shoot1` (Expansion motor 2),
not Shoot2. Telemetry shows motor ON/OFF, selected speed, commanded/actual RPM and error.
X/Y no longer control the camera; image-only pan is enabled, with robot-space measurements withheld.
Mechanism updates add no waits or sleeps to the drive loop. The
`Test: Odo vs AprilTag` diagnostic does not operate the mechanisms; in that OpMode, A captures a
baseline and B clears it. Pedro Pathing's generated `Tuning` OpMode retains its own controls and
does not use this shared mapping.

`TeleTourney` is the movement, odometry, and AprilTag-tracking competition OpMode. It uses the same
dual-gamepad drive mapping at full power and reports field X/Y, Pinpoint heading, active controller,
drive commands, and both odometry encoder counts on Driver Station. It also starts the Limelight
AprilTag pipeline and reports connection status, visible-tag count, and the nearest tag's ID,
robot-relative forward/left offset, horizontal/3D distance, and height. Its drive commands and pose
now come from Pedro's follower. Odometry and the IMU remain
the only source of the robot pose; Limelight measurements do not overwrite field X/Y or heading.

### Hold Position TeleOp

`TeleOp: Hold Position` drives exactly like `TeleTourney`, but resists being pushed. When every
drive input on both gamepads is released, the robot brakes until it has nearly stopped (below
`RobotConfig.PositionHold` speed limits, or after the settle timeout). That pose becomes the
hold target, and Pedro's `holdPoint` drives the robot back to it with the follower's
translational and heading controllers whenever it is pushed or turned from any direction. Any
stick or trigger input immediately cancels the hold and returns full control to the driver; the
next release locks a new pose. `PositionHoldControls` contains the hardware-independent state
machine and is covered by desktop unit tests. How firmly the robot holds depends on the Pedro
translational and heading PID values, which must be tuned before relying on this behavior.

Mechanism power values are configured in `RobotConfig.Mechanisms`. Camera-servo
positions, yaw calibration, travel limits, and proportional pan gain are configured
in `CameraPanConfig`. `Test: Limelight` uses X to toggle camera
tracking and Y to request center. TeleTourney tracks automatically and reserves
X/Y for shooter/intake. A/B retain their existing meanings in those modes.
The BIOBUZZ live hive auto optionally pans within the active cell's tag-ID cluster;
it holds the mount during pickup and after entering shooter spin-up/feeding states.

## Localization validation

Both `TeleTourney` and `Test: Odo vs AprilTag` compare **Pedro's Pinpoint** pose with
Limelight using `PedroAprilTagValidation`. `TeleTourney` automatically anchors the check to the
first connected, valid, non-stale visible tag. On either gamepad, A re-anchors to the nearest
visible tag and B clears the baseline and disables automatic capture until A is pressed again.
The baseline is retained when its tag leaves view; a different tag does not replace it. Missing
or disconnected data reports NO DATA/DISCONNECTED, never PASS.

Run the Driver Station OpMode `Test: Odo vs AprilTag` with a tag in view. This diagnostic uses
Pedro drive at 35% maximum power and requires manual baseline capture. Press A to capture that
tag as a fixed reference, then drive and rotate slowly while keeping it visible. The test converts
the baseline Limelight observation into field coordinates, uses subsequent odometry poses to
predict where the tag should appear relative to the robot, and compares that prediction with the
new Limelight observation. Telemetry reports distance error, planar position error, height drift,
and a live PASS/FAIL result. It also shows LL-inferred X/Y computed from the fixed baseline tag
position and current odometry/IMU heading. Press B to clear the baseline.

This is a relative drift check. The tag's baseline field position is inferred from the initial
Pedro pose, so an initial pose error is shared by both estimates. LL-inferred X/Y also depends on
IMU heading and camera calibration. The check does not reset, fuse, or correct Pedro's pose.
Absolute field re-localization would require known field tag coordinates and a calibrated camera
transform. Delayed camera frames can cause temporary disagreement while driving quickly.

The default pass limits are 3 inches of planar position error and 2 inches of height drift. Adjust
the `VALIDATION_*_TOLERANCE_INCHES` constants only after measuring the physical system's normal
noise. This is a relative-motion consistency test; an accurate absolute field pose still depends on
proper odometry calibration and a correct Limelight camera transform.

Desktop geometry tests can be run with:

```shell
./gradlew :TeamCode:testDebugUnitTest
```

## Component diagnostics

The Driver Station's `Diagnostics` group contains isolated hardware tests. Each test initializes
only the listed hardware so another unconfigured mechanism does not prevent it from starting.

| OpMode | Hardware loaded | Controls |
| --- | --- | --- |
| `Test: Drive Motors` | Four drivetrain motors | D-pad selects one motor; left-stick Y runs it at up to 35% power |
| `Test: Odometry Wheels` | Pinpoint on I²C bus 1 and its two pods | Move robot by hand; A zeros displayed pose/counts; telemetry shows status |
| `Test: Odo 12-inch Movement` | Four drive motors and Pinpoint | Each fresh Y press: forward, left, backward, right 12 in; B aborts |
| `Test: IMU` | Hub IMU | Rotate the robot by hand; A resets yaw |
| `Test: Limelight` | Limelight and camera servo for image-only pan; robot poses withheld until calibration | A freezes display; X toggles tracking; Y centers |
| `Test: Tag Servo Tracking` | Limelight and camera servo only (`LimelightServoTrackingTeleOp.java`, `ServoTrackingTestControls.java`) | Auto alignment starts ON; hold D-pad left/right or A/B to pan manually, release to resume; X pause/resume; Y center/pause |
| `Test: Intake` | Intake motor only | A toggles power; Y reverses direction |
| `Test: Shooter` | `Shoot1` only, Expansion Hub motor port 2 | X toggles ON/OFF; Y toggles FORWARD/REVERSE; D-pad up/down adjusts by 50 RPM (0–6000); selected RPM, signed target/actual/error and direction telemetry |
| `Test: Dual Shooter RPM` | `Shoot1` and `Shoot2` only | X/A raise/lower Shoot1; Y/B raise/lower Shoot2 by 50 RPM |
| `Test: Servo Motor` | Positional camera servo only | B enables manual positioning/holds; D-pad left/right steps; A centers; verified safe limits required |
| `Test: Odo vs AprilTag` | Pedro drive, Pinpoint, Limelight | A captures a reference; B clears it |

Both gamepads work in every diagnostic. Lift the drive wheels off the floor before using the motor
test, verify the selected motor name in telemetry, and keep clear of all mechanisms. Every powered
diagnostic stops motors in a `finally` block when the OpMode ends; the positional
servo holds its last position rather than receiving a blind endpoint command.

`Test: Shooter` starts OFF and FORWARD. X toggles running; releasing X leaves it
running until the next press. Y changes direction without changing the ON/OFF state,
so direction can be selected while stopped. Each toggle requires a fresh press;
holding a button does not repeat, and overlapping presses on both controllers count
as one combined press until both release that button. Selected speed starts at
`RobotConfig.Mechanisms.SHOOTER_TARGET_RPM` (6000 RPM). D-pad up/down adjusts the
magnitude by 50 RPM per fresh press, bounded to 0–6000; simultaneous fresh up/down
presses cancel. Adjustments work while stopped or running on either controller.
Forward commands the positive selected RPM, reverse the negative, and OFF commands
zero without losing the selected speed. Telemetry shows selected speed even when OFF.
Y applies the new direction
immediately if running: stop with X and allow the mechanism to coast down before
reversing a fast-spinning shooter. These controls affect only this single-shooter test,
not the separate dual-shooter diagnostics or competition OpModes.

The dual-shooter RPM test begins at a 6000 RPM target for each motor after Play and shows both target
and encoder-measured RPM. Button changes are edge-triggered, so holding a button changes its target
only once; release and press again for another 50 RPM step. Targets cannot be reduced below zero.
The motor controller must have the correct encoder-equipped motor type selected in the Robot
Controller configuration for velocity measurements and control to be accurate.

## Dependency direction

OpModes compose subsystems and services. Hardware-independent math does not import OpModes, and
subsystems do not read gamepads or write telemetry. Keep new mechanisms behind a subsystem class,
put reusable control math in `control` or `navigation`, and expose hardware names/tuning through
`RobotConfig`.

## Pedro Pathing setup and tuning

`pedroPathing.Constants.createFollower()` supplies a drivetrain and `PinpointLocalizer` to
Pedro 2.1.2. The device name comes from `RobotConfig.Hardware.PINPOINT`; encoder directions,
resolution (ticks per inch), and pod offsets come from `RobotConfig.Pinpoint`. Heading comes from
the Pinpoint's onboard gyro, not the hub IMU. Keep the robot stationary during initialization:
Pedro resets the Pinpoint and calibrates its gyro, taking approximately 300 ms. Do not
initialize a second localizer alongside the follower in the same OpMode.

`RobotMecanum` uses Pedro's vector allocation, motor caching, and configured motor directions.
It refreshes the wheel vectors when the measured forward/lateral velocities change, including
runtime tuning edits.
`PedroDriveLayout` converts its LF/LR/RF/RR outputs through the same axis/rotation corrections used
by `MecanumDrive`. Pedro commands and poses use inches, radians, positive Y left, and positive
heading counterclockwise. `TeleTourney` converts the shared controller's right-strafe/clockwise
commands to those conventions.

The follower PID values and drivetrain velocities in `pedroPathing.Constants` are library defaults,
not calibrated robot values. The measured pod offsets in `RobotConfig.Pinpoint` are
forward pod Y=-1 inch (right) and strafe pod X=-2 inches (back). Verify rotation
compensation and distance calibration on the physical robot. Before using autonomous:

1. Use `Tuning` → Localization → Localization Test to verify forward increases X, left increases
   Y, and counterclockwise rotation increases heading. Translation should stay nearly constant
   while rotating in place once pod offsets are correct.
2. Measure offsets and confirm the pod specification. Enter them in `RobotConfig.Pinpoint`.
   The Pinpoint receives **ticks per inch**, not inches per tick. Its two pods must use the same
   resolution. The generic Forward/Lateral/Turn multiplier tuners are hidden from the menu because
   Pedro's Pinpoint localizer exposes raw counts rather than scale factors. The Offsets tuner may
   be used with both configured offsets initially zero; enter the resulting measurements in source.
3. Run forward/lateral velocity and zero-power acceleration tuning. Persist velocity values in
   `Constants.mecanumConstants` and follower acceleration/PID values in `Constants.followerConstants`.
   Panels edits are runtime settings; save the measured values in source before rebuilding.
4. Tune translational, heading, and drive controllers, then run the Line/Triangle/Circle tests.
5. Select `Pedro Auto Nav` to run the 24-inch square at 35% maximum power. Each segment times out
   after 10 seconds and aborts the remaining route. This is a demonstration route, not a match route.

Limelight continues providing independent tag measurements in `TeleTourney`; it never changes the
Pedro pose. `Pedro Auto Nav` loads only the four drive motors and Pinpoint.


### Tournament field reset with MegaTag2

`TeleTourney` (and its `TeleOpTourney` subclass) supplies independent Pedro/Pinpoint
field yaw to `AprilTagTracker.updateFieldHeading`. `LimelightHeadingPublisher`
sends `updateRobotOrientation` on a background worker, with stale-input,
acknowledgement and new-frame gates; drive updates never wait for this HTTP call.
`LimelightFieldPose.fromMegaTag2Frame` reads centered `botpose_orb` X/Y and retains
the supplied Pinpoint yaw. A resets absolute X/Y after the existing five-frame
stability checks; idle corrections use the same source and preserve yaw.

Standalone TeleTourney requires the robot physically facing field +X before
Play (0 degrees, configured in `RobotConfig.TeleTourney`). Saved autonomous
heading is retained after a handoff. TeleOpTourney retains its selected
alliance-start or auto-end pose and heading. The initial field X/Y remains unknown
in standalone TeleTourney until A succeeds. Other tracker callers retain normal
`botpose` unless they explicitly provide independently initialized field yaw.
