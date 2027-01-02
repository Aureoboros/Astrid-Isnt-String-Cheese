# Quick code-change reference

Java file links below open the current sources. Settings apply only to the OpModes
that use them; controller buttons are not one universal map.

Voltage/current diagnostics: `telemetry/PowerTelemetry.java` samples hub voltage,
hub current and individual motor amps every 0.5 seconds in tournament teleops
and the shared autos. It retains the minimum voltage and nearby load/state.
See [power diagnostics](POWER_DIAGNOSTICS.md) for isolating battery sag and loads.

Park tests: **ParkB** starts at Blue park (61,−48,180°), drives forward 24 inches and
returns; **ParkR** mirrors it from (−61,48,0°). `ParkReturnAutoRoute.java` sets
the distance; `ParkReturnAutoBase.java` sets the one-inch arrival tolerance.
Both stow flowerServo at 0.83 at Play. See [park test details](PARK_RETURN_AUTO.md).

**1TipR / 1TipB**: shoot preloads → garden pickup → shoot at the same hive side →
park, using five-second continuous feeding for each shot.
`OneTipAutoRoute.SHOOT_FEED_SECONDS` controls their duration; other autos keep
the shared two-second duration. See [one-tip auto details](ONE_TIP_AUTO.md).

## Hardware, movement, and tuning

| Change | File and setting |
| --- | --- |
| Hardware names | [RobotConfig.java](../TeamCode/src/main/java/org/firstinspires/ftc/teamcode/config/RobotConfig.java): `Hardware`. Drive names are `frontLeftMotor`, `frontRightMotor`, `backLeftMotor`, `backRightMotor`; mechanisms are `intake`, `gateMotor`, `Shoot1`, `Shoot2`, `servoMotor`, `flowerServo`. |
| Hub ports / device types | Activate the configuration on the Robot Controller. [.run/RobotConfig.xml](../.run/RobotConfig.xml) is the updated wiring reference; verify hub/module identifiers before importing it. Expansion motor 0 = intake, motor 1 = gateMotor (configured 435 RPM), motor 2 = Shoot1; Control servo 0 = servoMotor, servo 1 = flowerServo (positional); Control I²C bus 1 = Pinpoint. Shoot2 is not installed. `.run/TeamCode.run.xml` is an Android Studio launch configuration, not hub wiring. |
| Drive motor directions — Pedro | [Constants.java](../TeamCode/src/main/java/org/firstinspires/ftc/teamcode/pedroPathing/Constants.java): `mecanumConstants`, the four `...MotorDirection(...)` calls. Used by TeleTourney and Pedro-based autonomous/tuning. Currently left motors REVERSE, right motors FORWARD. |
| Drive motor directions — legacy / isolated motor test | [MecanumDrive.java](../TeamCode/src/main/java/org/firstinspires/ftc/teamcode/subsystems/MecanumDrive.java): constructor `setDirection(...)`. Currently left motors explicitly REVERSE; right motors have no explicit direction assignment. Keep this consistent with Pedro when changing wiring. |
| Swap forward/strafe or reverse rotation | [RobotConfig.java](../TeamCode/src/main/java/org/firstinspires/ftc/teamcode/config/RobotConfig.java): `Drive.SWAP_FORWARD_AND_STRAFE`, `REVERSE_ROTATION` (both currently false). Shared chassis compensation, separate from individual motor directions. |
| Wheel mixing / final motor powers | [MecanumKinematics.java](../TeamCode/src/main/java/org/firstinspires/ftc/teamcode/drive/MecanumKinematics.java) and `MecanumDrive.setPower(...)` for legacy drive; [RobotMecanum.java](../TeamCode/src/main/java/org/firstinspires/ftc/teamcode/pedroPathing/RobotMecanum.java) and [PedroDriveLayout.java](../TeamCode/src/main/java/org/firstinspires/ftc/teamcode/pedroPathing/PedroDriveLayout.java) for Pedro's chassis adapter. |
| Odometry coefficient / pod offsets / signs | [RobotConfig.java](../TeamCode/src/main/java/org/firstinspires/ftc/teamcode/config/RobotConfig.java): `Pinpoint.TICKS_PER_INCH`, derived `INCHES_PER_TICK`, `FORWARD_POD_Y_INCHES` (-1 inch, right of center; positive left), `STRAFE_POD_X_INCHES` (-2 inches: 18-inch robot, pod 11 inches behind front; positive forward), and both encoder directions. Used by Pedro and the custom localizer. |
| Pedro PID / motion tuning | [Constants.java](../TeamCode/src/main/java/org/firstinspires/ftc/teamcode/pedroPathing/Constants.java): `followerConstants`, `mecanumConstants`, `pathConstraints`. [Tuning.java](../TeamCode/src/main/java/org/firstinspires/ftc/teamcode/pedroPathing/Tuning.java) exposes Translational, Heading, Drive, velocity and other tuners. Copy tuned values into source for redeploy/restart persistence. |
| Legacy autonomous PID / speed / tolerances | [RobotConfig.java](../TeamCode/src/main/java/org/firstinspires/ftc/teamcode/config/RobotConfig.java): `Autonomous.TRANSLATION_*`, `HEADING_*`, drive/turn limits and waypoint timeout. [HolonomicPoseController.java](../TeamCode/src/main/java/org/firstinspires/ftc/teamcode/navigation/HolonomicPoseController.java) consumes them; these are not Pedro's PID gains. |
| Intake power / hold / shooter RPM | [RobotConfig.java](../TeamCode/src/main/java/org/firstinspires/ftc/teamcode/config/RobotConfig.java): `Mechanisms.INTAKE_TARGET_RPM` (435, tournament/intake test), `INTAKE_POWER` (legacy power), `INTAKE_HOLD_POWER` (0.25), `INTAKE_HOLD_TOLERANCE_TICKS` (2), `SHOOTER_TARGET_RPM`; `Diagnostics` holds diagnostic power/RPM settings. `RobotConfig.IntakeMotor` defines the confirmed 435-RPM/384.5-tick profile and initial velocity PIDF. [IntakeSubsystem.java](../TeamCode/src/main/java/org/firstinspires/ftc/teamcode/subsystems/IntakeSubsystem.java) applies intake velocity, direction and HOLD; [SingleShooterSubsystem.java](../TeamCode/src/main/java/org/firstinspires/ftc/teamcode/subsystems/SingleShooterSubsystem.java) controls Shoot1 in the single-shooter test. |

Gate motor: `RobotConfig.Hardware.GATE_MOTOR` and `RobotConfig.GateMotor` define
`gateMotor`, Expansion Hub port 1, configured 435 RPM and 384.5 ticks/revolution.
`TEST_INITIAL_RPM` (60), `TEST_RPM_STEP` (10), and `MOTOR_DIRECTION` (FORWARD)
set the current diagnostic defaults. Automatic indexed feeding remains disabled
until calibrated. See [Gate setup](GATE_MOTOR_SETUP.md).

Gate jam detection/retry: [GateJamRecoveryController.java](../TeamCode/src/main/java/org/firstinspires/ftc/teamcode/control/GateJamRecoveryController.java),
called every loop by `GateMotorSubsystem`. Edit `RobotConfig.GateMotor.JAM_*` for
startup grace (0.4 s), stall window (0.5 s), minimum speed/progress fraction (0.2),
stop/reverse/restart pauses (0.1/0.15/0.1 s), reverse cap (60 RPM), and retry limit (3).
Enabled in **Test: Gate Motor**, **TeleTourney**, and Red/Blue two-tip autos; X HOLD then START in tournament modes clears
a persistent-jam fault in the test. A gate fault aborts the batch; primary two-tip auto then attempts the next stage and parks after its pass.
No sleep/thread is used, and the selected RPM/direction remain unchanged during recovery.

## Controller assignments

Shoot1 motor/encoder metadata: `RobotConfig.ShooterMotor` and
[GoBilda6000RpmMotor.java](../TeamCode/src/main/java/org/firstinspires/ftc/teamcode/config/GoBilda6000RpmMotor.java)
define **28 ticks/revolution, 1:1, 6000 RPM**. Applied only to Shoot1 at runtime;
the custom XML profile keeps Expansion motor port 2. See [Shooter setup](SHOOTER_SETUP.md).

| Controls / OpMode | Where to edit |
| --- | --- |
| Autonomous INIT Limelight pose offset | `RobotConfig.Autonomous.INIT_LIMELIGHT_X_OFFSET_INCHES = 0` and `INIT_LIMELIGHT_Y_OFFSET_INCHES = 6` correct the stable mapped pose before it anchors Pinpoint. This applies to autonomous INIT localization only; configured route points and teleop A resets are unchanged. |
| Tournament entries | Both share the [current tournament controls](TOURNAMENT_CONTROLS.md). TeleOpTourney retains alliance/auto-end pose selection and intake ON at Play; TeleTourney starts intake in HOLD. TeleTourney, TeleTourneyDouble and TeleOpTourney all use an 80% drive cap. |
| Shared driving: left stick Y forward/back, X strafe, triggers rotate | [DualGamepadDriveControls.java](../TeamCode/src/main/java/org/firstinspires/ftc/teamcode/control/DualGamepadDriveControls.java): `read(...)`, `fromInputs(...)`, deadband and rotation shaping. Gamepad 1 takes priority while active. TeleTourney converts right/CW commands to Pedro's left/CCW convention. |
| TeleTourney drive power limit | `RobotConfig.TeleTourney.MAX_DRIVE_POWER = 0.80` caps drive/strafe/rotation and push recovery at 80% in TeleTourney, TeleTourneyDouble and TeleOpTourney (`RobotConfig.TeleOpTourney.MAX_DRIVE_POWER` aliases the shared cap). `TeleTourney` applies it through Pedro's `setMaxPower(...)`; telemetry shows the limit. Set to `1.0` to restore full power. |
| Camera tracking response while driving | `CameraPanConfig.imageTracker()` shares tuning across TeleTourney and image-only tests: interval 0.1 s, gain 0.0005 per degree outside the 2-degree deadband, max step 0.005. Hold within 2 degrees; resume beyond 4 degrees after two fresh frames. Reversing correction also needs two fresh frames. Travel remains 0.10–0.30. Driving/tracking run every loop; telemetry at 10 Hz. Calibrated pose settling uses separate settings. |
| Tournament bumper turret presets | `CameraPanConfig.LEFT_BUMPER_POSITION = 0.16`, `RIGHT_BUMPER_POSITION = 0.24`. Fresh bumper presses also retain hive navigation; turret holds after release. D-pad clears the preset and resumes tracking on release. A centers temporarily, then restores the preset. |
| Tournament camera pan | D-pad left/right pans the turret left/right while held; release resumes automatic tracking. `LimelightPanController.update(left, right)` runs every loop. Opposing inputs hold position; A pose reset temporarily takes priority. Bounds 0.10–0.30, manual step 0.005 every 0.1 s. |
| Tournament strafe heading hold | `RobotConfig.TeleTourney.STRAFE_HEADING_*`: P=0.03, I=0.001, D=0, turn cap=0.30, deadband=1°. [StrafeHeadingHold.java](../TeamCode/src/main/java/org/firstinspires/ftc/teamcode/control/StrafeHeadingHold.java) captures heading at strafe start and adds wrapped/bounded feedback through `PushTunaFinal`. Triggers override immediately; strafe release, A pose reset and Pinpoint fault clear the target. Existing stopped-position push recovery remains available. See [controls/tuning](TOURNAMENT_CONTROLS.md). |
| TeleTourney bump recovery | [PushTunaFinal.java](../TeamCode/src/main/java/org/firstinspires/ftc/teamcode/pedroPathing/PushTunaFinal.java): arms after 350 ms of stillness with neutral drive controls; a 1.5-inch or 8-degree bump triggers Pedro pose holding. Driver input overrides recovery immediately; recovery stops after 2 seconds or a Pinpoint fault. It preserves Pedro's tuned PID enable flags. Telemetry shows the recovery state. |
| Tournament buttons and absolute pose reset | Y intake START/HOLD; B intake reverse; X gate START/HOLD at 80 RPM reverse (`RobotConfig.TeleTourney.GATE_RPM`); Back shooter ON/OFF (starts ON, 3200 RPM reverse); A absolute MegaTag2 field X/Y reset with independent Pinpoint heading retained; D-pad L/R turret left/right, U/D shooter ±50 RPM; left/right bumper field navigation: Blue (27,−46,90°)/(27,46,−90°), Red (−27,46,−90°)/(−27,−46,90°), requiring known field pose. `HiveNavigationConfig` owns the 27/46-in offsets and 44/51-in corridor values; `HiveAutoRoute.leftHiveApproach()` / `rightHiveApproach()` own these targets and the outer approach waypoints. [TeleTourneyMechanismControls.java](../TeamCode/src/main/java/org/firstinspires/ftc/teamcode/control/TeleTourneyMechanismControls.java) owns buttons. `TeleTourney.java` handles A reset and idle tag corrections using centered-camera MegaTag2 measurements; standalone starts must physically face +X before Play (`RobotConfig.TeleTourney.STANDALONE_FIELD_HEADING_DEGREES = 0`). `LimelightHeadingPublisher.java` sends independent Pinpoint yaw off the drive loop and gates fresh acknowledged frames; `BumperNavigation.java` manages immediate cancellation, live arrival rechecks and completion snapshots, 1.5-inch arrival tolerance and an 8-second timeout per segment. Both tournament modes select alliance in INIT with D-pad left/right and retain it across A resets and field crossings. See [controls and reset details](TOURNAMENT_CONTROLS.md). |
| Test: Intake — A START/HOLD, Y reverse | [IntakeTestTeleOp.java](../TeamCode/src/main/java/org/firstinspires/ftc/teamcode/opmodes/IntakeTestTeleOp.java) enables encoder holding through `IntakeSubsystem(hardwareMap, true)`. Holds the captured position after Play with 25% power and a 2-tick tolerance; STOP releases torque. Connect the intake encoder. |
| Legacy mechanisms: A intake on/off, Y intake reverse, X shoot while held, B camera tracking toggle | [MechanismControls.java](../TeamCode/src/main/java/org/firstinspires/ftc/teamcode/control/MechanismControls.java): `read(...)` / `readButtons(...)`; [GameMechanisms.java](../TeamCode/src/main/java/org/firstinspires/ftc/teamcode/subsystems/GameMechanisms.java) applies actions. B's historical servo action now requests camera tracking, not feeder power. |
| Test: Shooter — X on/off, Y reverse, D-pad up/down ±50 RPM | [ShooterTestControls.java](../TeamCode/src/main/java/org/firstinspires/ftc/teamcode/control/ShooterTestControls.java); [ShooterTestTeleOp.java](../TeamCode/src/main/java/org/firstinspires/ftc/teamcode/opmodes/ShooterTestTeleOp.java) coordinates Shoot1 and telemetry. Both controllers work; speed is bounded to 0–6000 RPM and starts at `RobotConfig.Mechanisms.SHOOTER_TARGET_RPM`. Step size is `RobotConfig.Diagnostics.SHOOTER_RPM_STEP`. Stop/coast before reversing physically. |
| Test: Gate Polarity — hold B positive / A negative | [GatePolarityTestTeleOp.java](../TeamCode/src/main/java/org/firstinspires/ftc/teamcode/opmodes/GatePolarityTestTeleOp.java) powers only gateMotor at 10% in RUN_WITHOUT_ENCODER, with 1-second pulses and release required before retrying. Displays pulse direction, encoder travel and signed speed. Bypass PID/position hold to check motor/encoder pairing and relative polarity. |
| Test: Gate Encoder Only — B START/HOLD, A direction, D-pad left/right ±10 gate RPM | [GateEncoderTestTeleOp.java](../TeamCode/src/main/java/org/firstinspires/ftc/teamcode/opmodes/GateEncoderTestTeleOp.java) initializes only gateMotor. Displays selected/applied/measured RPM, commanded/raw ticks/s, position-derived RPM, hub mode, and PIDF. Velocity gains are `RobotConfig.GateMotor.VELOCITY_*`; both gate power/encoder cables use Expansion Hub port 1. |
| Test: Gate Motor — A direction, B start/hold | [GateMotorTestControls.java](../TeamCode/src/main/java/org/firstinspires/ftc/teamcode/control/GateMotorTestControls.java), [GateMotorTestTeleOp.java](../TeamCode/src/main/java/org/firstinspires/ftc/teamcode/opmodes/GateMotorTestTeleOp.java), and [GateMotorSubsystem.java](../TeamCode/src/main/java/org/firstinspires/ftc/teamcode/subsystems/GateMotorSubsystem.java). Gate starts unpowered and holds at Play, with REVERSE/190 RPM selected; D-pad left/right adjusts by 10. Closed-loop goBILDA 435-RPM profile, 384.5 ticks/revolution. Intake runs continuously and Shoot1 starts ON at Play; X toggles shooter, D-pad up/down adjusts shooter by 50 RPM. |
| Test: Servo Motor — B enable/hold, A center, D-pad position steps | [ServoMotorTestTeleOp.java](../TeamCode/src/main/java/org/firstinspires/ftc/teamcode/opmodes/ServoMotorTestTeleOp.java). Manual test enabled; no movement at INIT. |
| Test: Flower Servo — B enable/disable, D-pad/bumpers position steps, A/X/Y/Back record min/center/max/start | [FlowerServoTestTeleOp.java](../TeamCode/src/main/java/org/firstinspires/ftc/teamcode/opmodes/FlowerServoTestTeleOp.java) initializes only `flowerServo`, Control Hub servo port 1. Hold left trigger with step buttons to explore beyond the window. See [range measurement](FLOWER_SERVO_SETUP.md). |
| Test: Limelight — X tracking, Y center, A display freeze | [LimelightTestTeleOp.java](../TeamCode/src/main/java/org/firstinspires/ftc/teamcode/opmodes/LimelightTestTeleOp.java). |
| Spin Spin Test — B tag 35, X tag 20, Y center/pause | [SpinSpinServoPositions.java](../TeamCode/src/main/java/org/firstinspires/ftc/teamcode/localization/SpinSpinServoPositions.java). Either controller; B/X toggle selected-tag tracking. Uses `servoMotor`, shared limits/start/gain/direction, and the shared all-ID pipeline. Positional travel is clamped; fresh-frame and settling checks prevent repeated stale corrections. |

## Servo and Limelight geometry

Measured field alignment: [BIOBUZZ_FieldAligned.fmap](../config/limelight/BIOBUZZ_FieldAligned.fmap)
adds X=-15.4 / Y=-11.5 inches to every tag in the preserved 30°/49-inch trial.
Rebuild with `python3 tools/field_map/align_fmap.py --overwrite`, upload the `.fmap`
and perform a new A reset. Bumper targets and robot field origin remain unchanged.
See [calibration reference and verification](LIMELIGHT_CUSTOM_FIELD_MAP.md).

Supplied BIOBUZZ hive-flat map:
[BIOBUZZ_HiveFlat_Combined.fmap](../config/limelight/BIOBUZZ_HiveFlat_Combined.fmap)
merges Red IDs 30–37 and Blue IDs 38–45, preserving all source tag transforms and
correcting field dimensions to 12 × 12 feet. Rebuild with
`python3 tools/field_map/combine_fmaps.py --overwrite`; confirm the source coordinate
frame and physical hive state before using A to reset position.

Tag-panel tilt trial: [tilt_fmap.py](../tools/field_map/tilt_fmap.py) creates a separate
30° panel-to-floor candidate for IDs 42–45 with measured tag-center height 49 inches
(`--tag-height-inches 49`). It preserves tag X/Y; verify
physical geometry and camera map orientation before treating it as a localization fix.

Custom Limelight AprilTag map: enter verified tag-center positions/orientations in
[biobuzz_tag_measurements.csv](../config/limelight/biobuzz_tag_measurements.csv), then run
`python3 tools/field_map/build_fmap.py`. It generates `config/limelight/BIOBUZZ_CUSTOM.fmap`
only after all retained measurements are valid; upload it manually in pipeline 0.
See [custom map setup and hive-state limits](LIMELIGHT_CUSTOM_FIELD_MAP.md).

| Change | File and setting |
| --- | --- |
| Flower servo min / center / max / start | [FlowerServoConfig.java](../TeamCode/src/main/java/org/firstinspires/ftc/teamcode/config/FlowerServoConfig.java): provisional min/center/max = 0.45/0.50/0.55, start = 0.50. Independent of the turret; measure mounted travel in **Test: Flower Servo**, then copy candidate values into this file. |
| Turret servo min / center / max / start | [CameraPanConfig.java](../TeamCode/src/main/java/org/firstinspires/ftc/teamcode/config/CameraPanConfig.java): `MIN_POSITION = 0.10`, `CENTER_POSITION = 0.2`, `MAX_POSITION = 0.30`, `START_POSITION = 0.2`; manual step `MANUAL_POSITION_STEP = 0.005`. Initial enable after Play uses start; A centers at 0.2. These are normalized servo positions, not degrees. |
| Servo yaw mapping / direction / tracking gain | Same file: `YAW_AT_MIN/CENTER/MAX_DEGREES`, `TX_TO_POSITION_SIGN`, `UI_YAW_TO_CCW_SIGN`, `RESULT_YAW_SIGN`, gain, deadband, maximum step and settling time. `TRAVEL_VERIFIED` is true for manual testing; automatic `ENABLED` and `GEOMETRY_VERIFIED` remain false pending calibration. |
| Camera mounting position and orientation | Same file: `PIVOT_FORWARD/RIGHT/UP_METERS`, `LENS_*_FROM_PIVOT_METERS`, `FIXED_PITCH_DEGREES`, `FIXED_ROLL_DEGREES`. Defaults are 1 inch forward, 3.75 inches left, 17 inches up, pitch 45°. Measure pivot/lens offsets and verify pitch; these are not all commissioned values. |
| Limelight browser mount fields | LL Forward/Right/Up = `rsf`/`rss`/`rsu` in meters; roll/pitch/yaw = `rsroll`/`rspitch`/`rsyaw` in degrees. [CameraMountPose.java](../TeamCode/src/main/java/org/firstinspires/ftc/teamcode/localization/CameraMountPose.java) maps these fields. Automatic pan updates them through [LimelightPipelineConfiguration.java](../TeamCode/src/main/java/org/firstinspires/ftc/teamcode/localization/LimelightPipelineConfiguration.java); with automatic pan disabled, configure the stationary mount in the browser yourself. |
| Pipeline / camera IP / tag size / accepted IDs | [RobotConfig.java](../TeamCode/src/main/java/org/firstinspires/ftc/teamcode/config/RobotConfig.java): `Localization.APRILTAG_PIPELINE`, `LIMELIGHT_API_HOST`, `APRILTAG_SIZE_MM` (82.5 mm), `ALLOW_ALL_APRILTAG_IDS` (detection and localization filters), poll rate and staleness. [AprilTagTracker.java](../TeamCode/src/main/java/org/firstinspires/ftc/teamcode/localization/AprilTagTracker.java) applies pipeline size/filter during INIT; these HTTP changes do not request persistent flash writes. |
| Tag axes / distance calculations | [AprilTagObservation.java](../TeamCode/src/main/java/org/firstinspires/ftc/teamcode/localization/AprilTagObservation.java): raw robot-space X right, Y down, Z forward becomes forward = Z, left = −X, height = −Y. Tracker converts meters to inches. Range is 3D distance from the configured robot origin to tag center, not lens distance. |
| Odo vs. tag validation tolerances | `RobotConfig.Localization.VALIDATION_*`; [PedroAprilTagValidation.java](../TeamCode/src/main/java/org/firstinspires/ftc/teamcode/pedroPathing/PedroAprilTagValidation.java) implements Pedro checks. Pinpoint remains the positioning source; tag checks do not overwrite its pose. |

## Autonomous and telemetry

- Field/start locations: [BiobuzzFieldMap.java](../TeamCode/src/main/java/org/firstinspires/ftc/teamcode/navigation/BiobuzzFieldMap.java); route points: [BiobuzzAutoRoutes.java](../TeamCode/src/main/java/org/firstinspires/ftc/teamcode/navigation/BiobuzzAutoRoutes.java).
- Red/Blue 2 Tips + Park: [PreloadedHiveAutoRoute.java](../TeamCode/src/main/java/org/firstinspires/ftc/teamcode/navigation/PreloadedHiveAutoRoute.java), [PreloadedHiveAutoConfig.java](../TeamCode/src/main/java/org/firstinspires/ftc/teamcode/config/PreloadedHiveAutoConfig.java). Route waypoints take inches. [GridField.java](../TeamCode/src/main/java/org/firstinspires/ftc/teamcode/navigation/GridField.java) separately uses a centered -6..6 grid, 12 inches/unit, with configured anchor tag 36 at (1, -2). Convert grid coordinates explicitly before passing them to a waypoint.
- Red/Blue primary and backup live mechanisms: `PreloadedHiveAutoConfig.DRY_RUN = false`, `MECHANISMS_ENABLED = !DRY_RUN` (true), `HiveAutoConfig.MAX_DRIVE_POWER = 0.70`, `FLOWER_PICKUP_DRIVE_POWER = 0.35` for only the final 8-inch flower pass, `SHOOT_RPM = RobotConfig.TeleTourney.SHOOTER_INITIAL_RPM` (3200, reverse), `GATE_RPM = RobotConfig.TeleTourney.GATE_RPM` (80), `GATE_REVERSED = RobotConfig.GateMotor.START_REVERSED` (true). Shared `HiveAutoConfig` holds intake power and feed/pickup durations. Camera stays at center 0.20 for tag-height confirmation; feed progress uses gate encoder travel. Untimed movement and 3-inch general / 1-inch pickup tolerances remain active. Details: [Live Red/Blue auto](BIOBUZZ_PRELOADED_HIVE_AUTO.md).
- The pulled `EightJustEight` draft has the distinct Driver Station name **BIOBUZZ: Preload Only + Park**; it is separate from park-only **8** (`Eight.java`), **BIOBUZZ: 3 Batches + Park (Legacy)** (`FortyEight.java`) and the Red/Blue two-tip autos.
- Hive shooting/pickup times, RPM, height bands and safety gates: [HiveAutoConfig.java](../TeamCode/src/main/java/org/firstinspires/ftc/teamcode/config/HiveAutoConfig.java). Square-test geometry/completion: [SquareTestRoutes.java](../TeamCode/src/main/java/org/firstinspires/ftc/teamcode/pedroPathing/SquareTestRoutes.java) / [SquareTestCompletion.java](../TeamCode/src/main/java/org/firstinspires/ftc/teamcode/pedroPathing/SquareTestCompletion.java).
- Shared coefficient print: [OdometryTelemetry.java](../TeamCode/src/main/java/org/firstinspires/ftc/teamcode/telemetry/OdometryTelemetry.java); camera pan display: [CameraPanTelemetry.java](../TeamCode/src/main/java/org/firstinspires/ftc/teamcode/telemetry/CameraPanTelemetry.java). Other displayed fields are often in the selected OpMode's `telemetry.addData(...)` calls.

After source edits, rebuild and deploy. Source edits alone do not update the hub's
active hardware configuration. Test drive directions with wheels raised and servo
travel slowly before full-power operation. Detailed setup: [Pinpoint](PINPOINT_SETUP.md),
[Limelight pipeline](LIMELIGHT_PIPELINE_SETUP.md), [camera pan](LIMELIGHT_PAN_SETUP.md).

Autonomous intake HOLD / shooting coordination: `BiobuzzHiveAuto` uses
`IntakeSubsystem(hardwareMap, true)` for the installed gate-fed primary and
backup routes. `HiveShotController.intakeOn(...)` starts intake with shooter
spin-up and pauses intake during blocked/recovering gate feeds. Intake uses
`RobotConfig.Mechanisms.INTAKE_TARGET_RPM` (435) for shooting and pickups.
`holdMechanisms()` retains position between actions; `stopMechanisms()` releases
torque on STOP/fault/final cleanup.

## Field heading convention

[FieldHeading.java](../TeamCode/src/main/java/org/firstinspires/ftc/teamcode/localization/FieldHeading.java)
normalizes degree/radian headings to −180°..+180°. Zero is the fixed +X direction
verified at the tag-42 reference; left/CCW is positive, right/CW negative.
`Waypoint` and `PoseEstimate` apply this to all route targets and measured poses.
Former 270° targets are −90°; physical destinations and turn directions are preserved.


## Official audience-oriented field frame

Blue hive is +X; Red hive is −X; +Y points away from the audience. Heading zero
points +X. `config/HiveNavigationConfig.java` owns the bumper offsets; both
Tournament modes use the same mirrored routes and retain the selected alliance.

Flower tuning is shared by primary, backup and legacy routes in
`HiveAutoRoute`: `PreloadedHiveAutoConfig.FLOWER_PICKUP_DEPTH_INCHES=3.57`,
`FLOWER_PICKUP_CLEARANCE_INCHES=1`, `FLOWER_CREEP_INCHES=8`, and both extra-reach
values are zero. Target wall distance also includes half of
`RobotConfig.Autonomous.START_LENGTH_INCHES`. Retrieval depth is a nominal proxy,
so physically measure total protrusion/intake reach before adjusting clearance.

Upload `config/limelight/BIOBUZZ_OfficialAxes_RaisedBlue.fmap` to pipeline 0 and
deploy the updated app together. `tools/field_map/orient_fmap.py` rotates original
source-frame maps clockwise 90°; never feed its output back into it. See
[Bumper/field comparison](BUMPER_HIVE_POSITIONS.md) for current coordinates.


## Flower arm in autonomous

`FlowerServoConfig.java`: min/max **0.83/0.93**, start/stow **0.83**,
`AUTO_PICKUP_POSITION=0.91`, `DEPLOYED_EXTENSION_INCHES=5.5`. These values are
shared with the flower tests. `FlowerServoSubsystem.java` commands deployment;
`BiobuzzHiveAuto.java` deploys before flower approaches and retracts in stage
cleanup. Both primary and backup Red/Blue modes inherit it. `HiveAutoRoute`
adds the 5.5-in correction to flower wall distance exactly once.

Garden lateral clearance: `PreloadedHiveAutoConfig.GARDEN_STRAFE_BACKOFF_INCHES=3`
changes approach/pickup/retreat X from ±60 to ±57 for both alliances and backups.
`GARDEN_PICKUP_STANDOFF_INCHES=0` puts garden Y at ±60, three inches forward
from its former ±57 position. `GARDEN_PICKUP_MAX_SECONDS=2` caps final creep +
hold with intake on; transit to the garden approach is outside this budget.
`GardenPickupWindow` shares the same deadline across approach and hold. Auto
continues from its actual pose and reports the timed pickup count as unknown.

## Shared autonomous and bumper shooting targets

`HiveNavigationConfig.BLUE_BUMPER_X_INCHES=27` and
`BUMPER_SHOOT_Y_INCHES=46` now define both bumper and autonomous shooting poses.
`HiveAutoRoute.firstShootingTarget()` is the right-bumper pose (hive side 1);
`secondShootingTarget()` is the left-bumper pose (side 2). Primary, backup and
legacy hive routes share these targets; the separate `FortyEight` route uses
them too. Backups shoot every batch at side 1. There is no extra auto-only
shooting backoff.

| Alliance | Auto side 1 / right bumper | Auto side 2 / left bumper |
| --- | --- | --- |
| Blue | (27,46,−90°) | (27,−46,90°) |
| Red | (−27,−46,90°) | (−27,46,−90°) |

Park-only **8**: `opmodes/Eight.java` disables mechanisms and uses
`navigation/ParkOnlyAutoRoute.java` for one direct parking leg. D-pad L/R in INIT
selects Red/Blue; Play confirms placement. Parking coordinates come from
`PreloadedHiveAutoConfig.RED_PARK_CORNER_X/Y`. See [setup](EIGHT_PARK_AUTO.md).

## TeleTourneyDouble

Driver Station **TeleTourneyDouble** inherits TeleTourney's full implementation.
Gate speed defaults to **80 RPM reverse** (`TeleTourneyDouble.INITIAL_GATE_RPM`)
and is adjustable before Play. During INIT, D-pad left/right
decreases/increases gate RPM by **10 per press**, from either gamepad; holding
a button does not repeat, and opposing directions cancel. Selection is bounded
from 0 to the motor rating of 435 RPM and shown in INIT telemetry.

In this mode, **INIT left/right bumper selects Red/Blue** because D-pad is
used for gate tuning. A saved autonomous pose still supplies its alliance.
At Play, gate speed freezes at the selected value. D-pad left/right resumes
turret panning and bumpers resume shooting-position navigation. X toggles
gate START/STOP at the selected speed. STOP removes motor power without holding
the encoder position; passive BRAKE remains enabled. Drive uses 80%, shooter
starts at 3200 RPM reverse, and flowerServo holds 0.83. Controls, bumper
navigation, Limelight tracking, telemetry and jam recovery remain
shared. TeleTourney, TeleOpTourney and auto keep the shared 80-RPM gate default and START/HOLD behavior.

`opmodes/TeleTourneyDouble.java` supplies its INIT controls and telemetry, then
freezes the chosen RPM at Play. `GateRpmSelection.java` handles press edges and
bounds. The mode overrides `awaitStartingPose()` and `getGateRpm()` in its own
controls, so the controls created before INIT receive the selected speed.
`TeleTourney.java` defaults to HOLD; only Double overrides `gateHoldsWhenIdle()`
to select STOP. Live gate
target/actual telemetry shows the selected speed. Default TeleTourney and
TeleOpTourney INIT mappings remain unchanged.

## Two-tip pickup speed and stuck steps

Primary Red/Blue and backup normal transit uses 70% drive power. Only the final
8-inch Flower 1/2 pickup pass uses `FLOWER_PICKUP_DRIVE_POWER = 0.35`; the approach
to its creep start remains at 70%. Target positions,
5.5-inch flower-arm correction, flower dwell and garden's two-second intake
budget remain in effect.

Primary **Red/Blue 2 Tips + Park** overrides `skipStalledSteps()`.
`PreloadedHiveAutoConfig.STEP_STUCK_SECONDS=5` and `AutoStepProgress.java` bound
no-progress movement, turning and shooting waits. `BiobuzzHiveAuto.java` cleans
up failed stages and continues; `HiveAutoRoute.recoverToApproach()` routes the
next stage through the outer corridor from the measured current pose. Parking
is attempted at the end; stalled parking waypoints advance toward the final
parking target. TeleTourney and TeleTourneyDouble are unchanged.

## Continuous autonomous shooting

Primary Red/Blue and backup autos use `BiobuzzHiveAuto.shootContinuously()` and
`control/ContinuousAutoShot.java`. Tune
`PreloadedHiveAutoConfig.CONTINUOUS_SHOOT_FEED_SECONDS` (2 seconds of credited
forward gate travel) and `SHOOT_BATCH_TIMEOUT_SECONDS` (20 seconds). Gate starts
after Shoot1 is within 150 RPM of target at the shooting pose for 0.25 seconds.
Intake/gate remain on throughout feeding except jam recovery; no pulse gaps or
tag/tip gating. Every shooting phase has fresh state and resets prior gate faults.
Counts become UNKNOWN; stage errors do not block later phases when drive is healthy.
Legacy `HiveShotController` pulse behavior and tournament teleop controls are unchanged.

## Competition auto start alignment

Red/Blue two-tip, 1Tip and Backup autos start against the right edge of B1/E6,
facing into the field. With the 18 × 18-inch footprint: Red **(−33, −63, 90°)**;
Blue **(33, 63, −90°)**. Edit `BiobuzzFieldMap.rightAlignedHiveStartPose()` for
the tile-edge alignment and `RobotConfig.Autonomous.START_LENGTH_INCHES` /
`START_WIDTH_INCHES` for the measured robot dimensions. `PreloadedHiveAutoRoute`,
`OneTipAutoRoute` and `BackupHiveAutoRoute` all use it. General field presets and
the park-only / ParkB / ParkR test starts are unchanged.

## 9R: forward fifteen inches near Red parking

[NineRedAuto.java](../TeamCode/src/main/java/org/firstinspires/ftc/teamcode/opmodes/NineRedAuto.java)
registers **9R**. `NineRedAutoRoute.SIDE_WALL_CLEARANCE_INCHES = 6` measures
chassis-to-Red-wall clearance; `FORWARD_DISTANCE_INCHES = 15` sets the only leg.
With an 18 × 18-inch robot: start **(−57, 63, −90°)**, end **(−57, 48, −90°)**.
Rear touches the far wall; drive only at 70%, flowerServo stows at 0.83, then stop
and brake. See [placement details](NINE_RED_AUTO.md).

## Red / Blue three-tip autos

Driver Station **3TipR** / **3TipB** are enabled
by `RedPreloaded3tipHiveAuto.java` / `BluePreloaded3tipHiveAuto.java`. Shared settings
are in `Preloaded3tipHiveAuto.java`; `Preloaded3tipHiveAutoRoute.java` defines:
preloads to side 1 → garden → side 2 → flower 2 → side 2 → field at wall midpoint
→ side 1 → flower 1 → side 1 → park. Five shots each feed continuously for
5 seconds. `Preloaded3tipHiveAutoConfig.java` sets that duration and the
Red field pickup (−52, 0, 180°), rotated for Blue. Same right-aligned start,
3200-RPM shooter, 80-RPM gate, 435-RPM intake, 70% auto drive and flower limits.
The route requests fresh first-side tip evidence on the second scoring cycle.
See [route, coordinates and timing](BIOBUZZ_THREE_TIP_AUTO.md).
