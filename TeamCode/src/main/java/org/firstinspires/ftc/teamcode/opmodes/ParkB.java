package org.firstinspires.ftc.teamcode.opmodes;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import org.firstinspires.ftc.teamcode.navigation.BiobuzzFieldMap.Alliance;

@Autonomous(name = "ParkB", group = "Test")
public final class ParkB extends ParkReturnAutoBase {
  @Override protected Alliance initialAlliance() { return Alliance.BLUE; }
}
