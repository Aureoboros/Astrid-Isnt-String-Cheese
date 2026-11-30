package org.firstinspires.ftc.teamcode.opmodes;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import org.firstinspires.ftc.teamcode.navigation.BiobuzzFieldMap.Alliance;

@Autonomous(name = "AutoRBackup", group = "Competition")
public final class AutoRBackup extends BackupHiveAutoBase {
  @Override protected Alliance initialAlliance() { return Alliance.RED; }
}
