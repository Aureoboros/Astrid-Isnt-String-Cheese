package org.firstinspires.ftc.teamcode.opmodes;

import org.firstinspires.ftc.teamcode.config.Preloaded3tipHiveAutoConfig;
import org.firstinspires.ftc.teamcode.navigation.BiobuzzFieldMap.Alliance;
import org.firstinspires.ftc.teamcode.navigation.HiveAutoRoute;
import org.firstinspires.ftc.teamcode.navigation.Preloaded3tipHiveAutoRoute;

/** Shared live mechanism controls and two-tip-matched continuous batches for three tip attempts. */
public abstract class Preloaded3tipHiveAuto extends BackupHiveAutoBase {
  @Override protected HiveAutoRoute createRoute(Alliance alliance) { return new Preloaded3tipHiveAutoRoute(alliance); }
  @Override protected boolean canRunRoute() { return Preloaded3tipHiveAutoConfig.canRun(); }
  @Override protected boolean keepShooterSpunUp() { return true; }
  @Override protected boolean skipStalledSteps() { return true; }
  @Override protected boolean usesEncoderLimitedFlowerPickup() { return true; }
  @Override protected double pickupDrivePower(HiveAutoRoute.Stage stage) {
    return stage == HiveAutoRoute.Stage.FIELD_PICKUP
        ? Preloaded3tipHiveAutoConfig.FIELD_PICKUP_DRIVE_POWER : super.pickupDrivePower(stage);
  }
  @Override protected boolean skipsPickupHold(HiveAutoRoute.Stage stage) {
    return stage == HiveAutoRoute.Stage.FIELD_PICKUP;
  }
}
