package org.firstinspires.ftc.teamcode.opmodes;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import org.firstinspires.ftc.teamcode.navigation.BiobuzzFieldMap.Alliance;

@Autonomous(name = "1TipB", group = "Competition")
public final class OneTipBlueAuto extends OneTipAutoBase {
  @Override protected Alliance initialAlliance() { return Alliance.BLUE; }
}
