package org.firstinspires.ftc.teamcode.opmodes;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import org.firstinspires.ftc.teamcode.navigation.BiobuzzFieldMap.Alliance;

@Autonomous(name = "BIOBUZZ: Blue 3 Tips + Park", group = "Competition")
public final class BluePreloaded3tipHiveAuto extends Preloaded3tipHiveAuto {
  @Override protected Alliance initialAlliance() { return Alliance.BLUE; }
}
