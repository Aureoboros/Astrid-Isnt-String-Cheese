package org.firstinspires.ftc.teamcode.opmodes;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import org.firstinspires.ftc.teamcode.navigation.BiobuzzFieldMap.Alliance;

@Autonomous(name = "1TipR", group = "Competition")
public final class OneTipRedAuto extends OneTipAutoBase {
  @Override protected Alliance initialAlliance() { return Alliance.RED; }
}
