package org.firstinspires.ftc.teamcode.opmodes;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import org.firstinspires.ftc.teamcode.config.PreloadedHiveAutoConfig;
import org.firstinspires.ftc.teamcode.navigation.BiobuzzFieldMap.Alliance;
import org.firstinspires.ftc.teamcode.navigation.HiveAutoRoute;
import org.firstinspires.ftc.teamcode.navigation.ParkOnlyAutoRoute;

/** Driver Station "8": shared Pedro/Pinpoint movement and pose handoff, with scoring disabled. */
@Autonomous(name = "8", group = "Competition")
public final class Eight extends BiobuzzHiveAuto {
  @Override protected HiveAutoRoute createRoute(Alliance alliance) { return new ParkOnlyAutoRoute(alliance); }
  @Override protected boolean requiresPlacementConfirmation() { return false; }
  @Override protected boolean canRunRoute() { return true; }
  @Override protected boolean mechanismsEnabled() { return false; }
  @Override protected double autoBudgetSeconds() { return PreloadedHiveAutoConfig.autoBudgetSeconds(); }
  @Override protected double legTimeoutSeconds() { return PreloadedHiveAutoConfig.legTimeoutSeconds(); }
  @Override protected double positionToleranceInches() { return PreloadedHiveAutoConfig.positionToleranceInches(); }
}
