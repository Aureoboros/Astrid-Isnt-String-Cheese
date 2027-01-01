package org.firstinspires.ftc.teamcode.opmodes;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import org.firstinspires.ftc.teamcode.config.PreloadedHiveAutoConfig;
import org.firstinspires.ftc.teamcode.config.HiveAutoConfig;
import org.firstinspires.ftc.teamcode.navigation.BiobuzzFieldMap.Alliance;
import org.firstinspires.ftc.teamcode.navigation.HiveAutoRoute;
import org.firstinspires.ftc.teamcode.navigation.PreloadedHiveAutoRoute;

/** Blue wall start; tip side 1 with preloads, then tip side 2 using garden and flower 2 refills. */
@Autonomous(name = "BIOBUZZ: Blue 2 Tips + Park", group = "Competition")
public final class BluePreloadedHiveAuto extends BiobuzzHiveAuto {
  @Override protected Alliance initialAlliance() { return Alliance.BLUE; }
  @Override protected boolean allowAllianceSelection() { return false; }
  @Override protected boolean requiresPlacementConfirmation() { return false; }
  @Override protected HiveAutoRoute createRoute(Alliance alliance) { return new PreloadedHiveAutoRoute(alliance); }
  @Override protected boolean canRunRoute() { return PreloadedHiveAutoConfig.canRun(); }
  @Override protected boolean usesSingleShooter() { return true; }
  @Override protected boolean keepShooterSpunUp() { return true; }
  @Override protected boolean mechanismsEnabled() { return PreloadedHiveAutoConfig.MECHANISMS_ENABLED; }
  @Override protected boolean usesGateFeeder() { return true; }
  @Override protected boolean usesEncoderLimitedFlowerPickup() { return true; }
  @Override protected boolean continueAfterStageErrors() { return PreloadedHiveAutoConfig.CONTINUE_AFTER_STAGE_ERRORS; }
  @Override protected boolean skipStalledSteps() { return true; }
  @Override protected double pickupDrivePower() { return HiveAutoConfig.MAX_DRIVE_POWER; }
  @Override protected double autoBudgetSeconds() { return PreloadedHiveAutoConfig.autoBudgetSeconds(); }
  @Override protected double legTimeoutSeconds() { return PreloadedHiveAutoConfig.legTimeoutSeconds(); }
  @Override protected double positionToleranceInches() { return PreloadedHiveAutoConfig.positionToleranceInches(); }
  @Override protected double pickupPositionToleranceInches() { return PreloadedHiveAutoConfig.PICKUP_POSITION_TOLERANCE_INCHES; }
}
