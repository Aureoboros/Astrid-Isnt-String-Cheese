# Flower servo range test

Connect a **positional servo** to **Control Hub servo port 1**, named exactly
`flowerServo`, with device type **ServoFullRange**. The wiring reference is
[RobotConfig.xml](../.run/RobotConfig.xml). Import/activate the configuration on
the Robot Controller, checking the hub identifiers. Deploying the app alone does
not update the active hardware configuration.

## Quick range test

Select **Test: Flower Servo Quick**. At Play it enables `flowerServo` and commands
**0.83** immediately. D-pad **left decreases** and **right increases** by **0.005
per press**, clamped to **0.83–0.92**. Holding does not repeat: release and press
again for another step. Either gamepad works. Opposing inputs cancel.
Telemetry reports the position command. INIT and STOP disable this servo port's PWM.

Code: [FlowerServoQuickTestTeleOp.java](../TeamCode/src/main/java/org/firstinspires/ftc/teamcode/opmodes/FlowerServoQuickTestTeleOp.java).
The quick test shares `FlowerServoConfig` limits/start/step; it does not save calibration.

## Calibration test

Select **Test: Flower Servo** in the Driver Station. This test initializes only
`flowerServo`; it does not run the drive, intake, shooter, gate or camera tracker.
It disables this servo port's PWM during INIT and on STOP. After Play, press B to
enable it. The first enable commands the provisional start position **0.83**.
Disabling releases torque; re-enabling reapplies the last commanded position.

Initial settings in
[FlowerServoConfig.java](../TeamCode/src/main/java/org/firstinspires/ftc/teamcode/config/FlowerServoConfig.java):

| Setting | Provisional value |
| --- | --- |
| Minimum | 0.83 |
| Center | 0.875 |
| Maximum | 0.92 |
| Start | 0.83 |

These are normalized servo commands, not angles or measured feedback. The initial
window has **not been physically verified**. Check the mount can reach 0.83 before
enabling; change the initial settings first if needed.

## Controls (either gamepad)

| Input | Action |
| --- | --- |
| B | Enable / disable flower servo PWM |
| D-pad left / right | Decrease / increase position by 0.005; repeats every 0.15 seconds |
| Left / right bumper | Fine decrease / increase by 0.001 |
| Hold left trigger + a step button | Deliberately explore outside the recorded window, still bounded to 0–1 |
| A | Record current command as candidate minimum |
| X | Record current command as candidate center |
| Y | Record current command as candidate maximum |
| Back | Record current command as candidate start |
| D-pad up / down | Move to recorded start / center, if within the recorded window |

Ordinary steps stay within the current window. If you release exploration while
outside it, steps toward the window return gradually; steps farther away are
blocked. Opposing step buttons cancel. Recording a value does not move the servo.

## Measure and save

Use fine manual steps to find the useful travel, recording endpoints inside the
physical stops with room for linkage tolerances. There is no automatic sweep.
Choose center and start, then confirm the telemetry reports consistent values:
minimum < center < maximum, and start within the limits. Test both presets.

Copy the displayed candidate values into `MIN_POSITION`, `CENTER_POSITION`,
`MAX_POSITION` and `START_POSITION` in `FlowerServoConfig.java`, rebuild and deploy.
Recordings last only for this test session. Set `RANGE_VERIFIED = true` only after
checking the mounted mechanism. This setting labels the telemetry; it does not
change the limits. The test reports commanded positions because a normal
positional servo does not return its actual shaft position to the hub.

Test controls are in
[FlowerServoTestTeleOp.java](../TeamCode/src/main/java/org/firstinspires/ftc/teamcode/opmodes/FlowerServoTestTeleOp.java).
Range handling is in
[FlowerServoCalibration.java](../TeamCode/src/main/java/org/firstinspires/ftc/teamcode/control/FlowerServoCalibration.java).
The flower servo settings are independent of the turret's `CameraPanConfig`.


## Autonomous flower pickup

Primary Red/Blue four-batch autos and `AutoBBackup` / `AutoRBackup` use
`FlowerServoSubsystem` on the same Control Hub servo port 1. INIT disables PWM;
**Play commands 0.83**. Before a flower approach, it commands **0.91** and stays
there through the approach, final intake creep and pickup dwell. Completion or
a failed pickup with healthy active driving restores **0.83** before the next
stage. Garden pickup, shooting and parking keep the arm stowed. STOP or a drive
fault disables PWM without sending a new movement command. Dry run initializes
no servo hardware.

`FlowerServoConfig.DEPLOYED_EXTENSION_INCHES = 5.5` moves both flower pickup
robot-center targets **5.5 inches back** along their approach headings:

| Pickup | Red (X, Y, heading) | Blue (X, Y, heading) |
| --- | --- | --- |
| Flower 1 | (−52.93, −24, 180°) | (52.93, 24, 0°) |
| Flower 2 | (−24, 52.93, 90°) | (24, −52.93, −90°) |

This assumes the requested additional 5.5-inch forward extension at position
0.91. It is added once to the existing footprint/depth/clearance calculation;
there is no second correction applied by the runtime. Both final creeps remain
8 inches. Telemetry reports flower servo PWM and commanded position.

## Flower servo during tournament teleop

Both **TeleTourney** and **TeleOpTourney** command `flowerServo` to **0.83**
at Play and keep PWM enabled to hold that position throughout teleop. Controller
buttons do not move this servo; D-pad panning controls the turret servo. INIT
does not command flower-arm movement. STOP disables its PWM. Live telemetry
shows `Flower servo: HOLD / 0.830`. Shared code is in `TeleTourney.java`, using
`FlowerServoSubsystem.stow()` and `FlowerServoConfig.START_POSITION`.
