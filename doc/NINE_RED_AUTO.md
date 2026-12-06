# 9R: Red wall approach

Select **9R** in the Driver Station autonomous list. The Red parking-side wall
is the west wall, X=−72; the other wall behind the robot is the far wall, Y=+72.
Place the robot facing into the field (−90°), rear touching the far wall, with
**6 inches between its right chassis edge and the Red wall**. Press Play to start.

| Robot-center pose, inches | X | Y | Heading |
| --- | --- | --- | --- |
| Start, 18 × 18-inch robot | −57 | 63 | −90° |
| After forward 8 inches | −57 | 55 | −90° |

One forward leg runs at the shared 70% maximum drive power using Pedro and
Pinpoint. Arrival tolerance is one inch / five degrees. The robot stops and
brakes afterward; there is no return leg. STOP or invalid localization halts
movement. FlowerServo stows at 0.83 at Play. Shooter, intake, gate, turret and
Limelight remain disabled. The actual end pose is saved for Red teleop navigation.

`NineRedAuto.java` enables the entry; `NineRedAutoRoute.java` sets the six-inch
side clearance and eight-inch travel. `BiobuzzFieldMap.redParkingApproachStartPose()`
calculates the start from the measured robot width and length in `RobotConfig.Autonomous`.
