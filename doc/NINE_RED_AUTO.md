# 9R: Red wall approach

![9R movement diagram: wall clearance, start and stop footprints](media/NINE_RED_AUTO.png)

Regenerate this diagram from the current Java dimensions and route constants with
`python tools/diagrams/nine_red.py` (requires Pillow).

Select **9R** in the Driver Station autonomous list. The Red parking-side wall
is the west wall, X=−72; the other wall behind the robot is the far wall, Y=+72.
Place the robot facing into the field (−90°), rear touching the far wall, with
**6 inches between its right chassis edge and the Red wall**. Press Play to start.

| Robot-center pose, inches | X | Y | Heading |
| --- | --- | --- | --- |
| Start, 18 × 18-inch robot | −57 | 63 | −90° |
| After forward 15 inches | −57 | 48 | −90° |

One forward leg runs at the shared 70% maximum drive power using Pedro and
Pinpoint. Arrival tolerance is one inch / five degrees. The robot stops and
brakes immediately when the leg ends; all four drive motors receive zero power
and BRAKE, which remains applied through final cleanup. There is no return leg.
This is passive wheel braking, rather than active position correction if pushed.
STOP or invalid localization halts
movement. FlowerServo stows at 0.83 at Play. Shooter, intake, gate, turret and
Limelight remain disabled. The actual end pose is saved for Red teleop navigation.

`NineRedAuto.java` enables the entry; `NineRedAutoRoute.java` sets the six-inch
side clearance and fifteen-inch travel. `BiobuzzFieldMap.redParkingApproachStartPose()`
calculates the start from the measured robot width and length in `RobotConfig.Autonomous`.
