package org.firstinspires.ftc.teamcode.opmodes;

import org.firstinspires.ftc.teamcode.config.FlowerServoConfig;
import org.firstinspires.ftc.teamcode.config.PreloadedHiveAutoConfig;
import org.firstinspires.ftc.teamcode.navigation.BiobuzzFieldMap.Alliance;
import org.firstinspires.ftc.teamcode.navigation.HiveAutoRoute;
import org.firstinspires.ftc.teamcode.navigation.ParkReturnAutoRoute;

/** Drive-only park check; flowerServo stows at Play and camera is used only for INIT localization. */
abstract class ParkReturnAutoBase extends BiobuzzHiveAuto {
  @Override protected HiveAutoRoute createRoute(Alliance alliance) { return new ParkReturnAutoRoute(alliance); }
  @Override protected boolean allowAllianceSelection() { return false; }
  @Override protected boolean requiresPlacementConfirmation() { return false; }
  @Override protected boolean canRunRoute() { return FlowerServoConfig.autoReady(); }
  @Override protected boolean mechanismsEnabled() { return false; }
  @Override protected boolean stowsFlowerServo() { return true; }
  @Override protected double autoBudgetSeconds() { return PreloadedHiveAutoConfig.autoBudgetSeconds(); }
  @Override protected double legTimeoutSeconds() { return PreloadedHiveAutoConfig.legTimeoutSeconds(); }
  @Override protected double positionToleranceInches() { return 1; }
}
