# ParkB / ParkR: twenty-four-inch park check

Select **ParkB** or **ParkR** from the Driver Station autonomous list. Place the
robot center at the indicated park pose with the indicated heading, then press
Play to confirm placement. No Limelight reset or A confirmation is required.

| OpMode | Starting park (X, Y, heading) | Out target | Return park |
| --- | --- | --- | --- |
| ParkB | (61, −48, 180°) | (37, −48, 180°) | (61, −48, 180°) |
| ParkR | (−61, 48, 0°) | (−37, 48, 0°) | (−61, 48, 0°) |

Coordinates are robot-center field inches. Both parked headings face into the field.
The outbound move is forward 24 inches; heading stays fixed and the return move
is backward 24 inches. Each leg settles within one inch / five degrees
before advancing, using Pedro/Pinpoint and the shared 70% maximum drive power.
STOP or a localization/drive fault stops the test. Practice movement timeouts
follow `PreloadedHiveAutoConfig`; no scoring stages run.

At Play, flowerServo stows to **0.83** and holds there. Required hardware is the
four drive motors, Pinpoint on Control Hub I2C bus 1, and flowerServo on Control
Hub servo port 1. Shooter, intake, gate, turret and Limelight are not initialized.
The actual end pose/alliance is handed off to tournament teleop.

`opmodes/ParkB.java` / `ParkR.java` register the entries;
`ParkReturnAutoBase.java` supplies test settings; `navigation/ParkReturnAutoRoute.java`
sets the two targets and custom starting pose. Park coordinates use
`PreloadedHiveAutoConfig.RED_PARK_CORNER_X/Y`, mirrored for Blue; distance is
`ParkReturnAutoRoute.OUT_DISTANCE_INCHES` (24).
