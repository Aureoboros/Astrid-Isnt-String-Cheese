package org.firstinspires.ftc.teamcode.opmodes;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import org.firstinspires.ftc.teamcode.navigation.BiobuzzFieldMap.Alliance;
import org.firstinspires.ftc.teamcode.navigation.HiveAutoRoute;
import org.firstinspires.ftc.teamcode.navigation.NineRedAutoRoute;

/** Driver Station 9R: one forward leg using Pedro/Pinpoint, followed by a braked stop. */
@Autonomous(name = "9R", group = "Competition")
public final class NineRedAuto extends ParkReturnAutoBase {
  @Override protected Alliance initialAlliance() { return Alliance.RED; }
  @Override protected boolean brakeAfterMovement() { return true; }
  @Override protected HiveAutoRoute createRoute(Alliance alliance) { return new NineRedAutoRoute(); }
}
