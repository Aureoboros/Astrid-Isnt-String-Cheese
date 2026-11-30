# Flower servo range test

Connect a **positional servo** to **Control Hub servo port 1**, named exactly
`flowerServo`, with device type **ServoFullRange**. The wiring reference is
[RobotConfig.xml](../.run/RobotConfig.xml). Import/activate the configuration on
the Robot Controller, checking the hub identifiers. Deploying the app alone does
not update the active hardware configuration.

Select **Test: Flower Servo** in the Driver Station. This test initializes only
`flowerServo`; it does not run the drive, intake, shooter, gate or camera tracker.
It disables this servo port's PWM during INIT and on STOP. After Play, press B to
enable it. The first enable commands the provisional start position **0.50**.
Disabling releases torque; re-enabling reapplies the last commanded position.

Initial settings in
[FlowerServoConfig.java](../TeamCode/src/main/java/org/firstinspires/ftc/teamcode/config/FlowerServoConfig.java):

| Setting | Provisional value |
| --- | --- |
| Minimum | 0.45 |
| Center | 0.50 |
| Maximum | 0.55 |
| Start | 0.50 |

These are normalized servo commands, not angles or measured feedback. The initial
window has **not been physically verified**. Check the mount can reach 0.50 before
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
