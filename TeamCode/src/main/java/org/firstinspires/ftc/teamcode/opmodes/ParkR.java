package org.firstinspires.ftc.teamcode.opmodes;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import org.firstinspires.ftc.teamcode.navigation.BiobuzzFieldMap.Alliance;

@Autonomous(name = "ParkR", group = "Test")
public final class ParkR extends ParkReturnAutoBase {
  @Override protected Alliance initialAlliance() { return Alliance.RED; }
}
