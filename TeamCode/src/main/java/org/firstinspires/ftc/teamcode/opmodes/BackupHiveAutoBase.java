package org.firstinspires.ftc.teamcode.opmodes;

import org.firstinspires.ftc.teamcode.config.PreloadedHiveAutoConfig;
import org.firstinspires.ftc.teamcode.config.HiveAutoConfig;
import org.firstinspires.ftc.teamcode.navigation.BackupHiveAutoRoute;
import org.firstinspires.ftc.teamcode.navigation.BiobuzzFieldMap.Alliance;
import org.firstinspires.ftc.teamcode.navigation.HiveAutoRoute;

/** Backup route uses the existing auto tuning, mechanism enable, fault guards and pose handoff. */
public abstract class BackupHiveAutoBase extends BiobuzzHiveAuto {
  @Override protected boolean allowAllianceSelection() { return false; }
  @Override protected boolean requiresPlacementConfirmation() { return false; }
  @Override protected HiveAutoRoute createRoute(Alliance alliance) { return new BackupHiveAutoRoute(alliance); }
  @Override protected boolean canRunRoute() { return PreloadedHiveAutoConfig.canRun(); }
  @Override protected boolean usesSingleShooter() { return true; }
  @Override protected boolean mechanismsEnabled() { return PreloadedHiveAutoConfig.MECHANISMS_ENABLED; }
  @Override protected boolean usesGateFeeder() { return true; }
  @Override protected boolean continueAfterStageErrors() { return PreloadedHiveAutoConfig.CONTINUE_AFTER_STAGE_ERRORS; }
  @Override protected double pickupDrivePower() { return HiveAutoConfig.MAX_DRIVE_POWER; }
  @Override protected double autoBudgetSeconds() { return PreloadedHiveAutoConfig.autoBudgetSeconds(); }
  @Override protected double legTimeoutSeconds() { return PreloadedHiveAutoConfig.legTimeoutSeconds(); }
  @Override protected double positionToleranceInches() { return PreloadedHiveAutoConfig.positionToleranceInches(); }
  @Override protected double pickupPositionToleranceInches() { return PreloadedHiveAutoConfig.PICKUP_POSITION_TOLERANCE_INCHES; }
}
