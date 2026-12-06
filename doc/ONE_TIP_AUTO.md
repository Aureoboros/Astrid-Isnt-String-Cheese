# 1TipR / 1TipB

Both enabled Driver Station entries run this route:
shoot four preloaded nectars at hive side 1 → garden pickup → shoot the refill
at the same hive side → park. There are no flower pickups. Place the robot at
the displayed alliance start pose; Play confirms placement and starts the route.

| Position (robot-center inches, heading) | 1TipR | 1TipB |
| --- | --- | --- |
| Start | (−33, −63, 90°) | (33, 63, −90°) |
| Both shooting phases | (−16, −45, 90°) | (16, 45, −90°) |
| Garden pickup | (−57, −60, −90°) | (57, 60, 90°) |
| Park | (−61, 48, 180°) | (61, −48, 0°) |

Each shooting phase uses **five seconds of continuous encoder-credited gate feed**,
after Shoot1 is ready at 3200 RPM reverse for 0.25 seconds at the shooting pose.
Gate runs at 80 RPM reverse and intake at 435 RPM forward. Jam recovery remains
active; stopped/reversed travel does not count and intake pauses during recovery.
Timed feed cannot prove exactly four discharged nectars. The garden retains its
two-second intake budget, and pickup count remains unknown.

Every phase starts fresh. A failed first shot, unknown inventory, missing tags or
a previously observed tip does not block the second shooting attempt. The
five-second no-progress guard skips a stuck stage; healthy movement continues
toward parking. STOP or invalid Pinpoint/drive faults still halt this master-branch
implementation. FlowerServo starts at 0.83 and stays stowed throughout.

Drive power is 70%, with the existing garden approach, corridor, arrival tolerances
and autonomous-to-teleop pose handoff. Existing four-batch/backup autos retain their
two-second feed setting.

Parking is the terminal destination; there is no move-out leg after it. The shared
autonomous cleanup explicitly zeros all drive powers and restores BRAKE after
Pedro's `breakFollowing()` sets FLOAT, including repeated final cleanup. This
reduces coasting after arrival without actively driving back to a holding point.

Quick edits: `opmodes/OneTipRedAuto.java` / `OneTipBlueAuto.java` register the names;
`OneTipAutoBase.java` supplies shared live settings; `navigation/OneTipAutoRoute.java`
sets the sequence and `SHOOT_FEED_SECONDS = 5`. Geometry is shared with
`PreloadedHiveAutoRoute.java`. `BiobuzzHiveAuto` executes continuous shooting,
pickup and parking using the route's `continuousFeedSeconds()`.

## Right-edge starting alignment

Four-batch, 1Tip and Backup Red/Blue autos use the same right-aligned B1/E6
start box, with the robot facing into the field and its rear touching the wall.
With an 18 × 18-inch starting footprint, Red center is **(−33, −63, 90°)**
and Blue center is **(33, 63, −90°)**. Red's right side aligns to X=−24;
Blue's right side aligns to X=+24. This tile-edge alignment is our placement
convention within the manual's G304 permitted regions, not a mandatory official slot.

`BiobuzzFieldMap.rightAlignedHiveStartPose()` uses half the configured robot
width and length to calculate the robot center. `PreloadedHiveAutoRoute` supplies
this pose, and `OneTipAutoRoute` / `BackupHiveAutoRoute` delegate to it. INIT and
Play both use the pose. Shooting, pickup and parking coordinates remain unchanged.
