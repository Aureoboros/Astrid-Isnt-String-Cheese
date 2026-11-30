package org.firstinspires.ftc.teamcode.opmodes;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import org.firstinspires.ftc.teamcode.navigation.BiobuzzFieldMap.Alliance;

@Autonomous(name = "AutoBBackup", group = "Competition")
public final class AutoBBackup extends BackupHiveAutoBase {
  @Override protected Alliance initialAlliance() { return Alliance.BLUE; }
}
