package org.firstinspires.ftc.teamcode.opmodes;

import org.firstinspires.ftc.teamcode.config.PreloadedHiveAutoConfig;
import org.firstinspires.ftc.teamcode.navigation.BiobuzzFieldMap.Alliance;
import org.firstinspires.ftc.teamcode.navigation.HiveAutoRoute;
import org.firstinspires.ftc.teamcode.navigation.OneTipAutoRoute;

/** Shared live motor controls, garden timing, stage recovery and park handoff. */
abstract class OneTipAutoBase extends BackupHiveAutoBase {
  @Override protected HiveAutoRoute createRoute(Alliance alliance) { return new OneTipAutoRoute(alliance); }
  @Override protected boolean skipStalledSteps() { return true; }
  @Override protected boolean canRunRoute() {
    return super.canRunRoute() && Double.isFinite(OneTipAutoRoute.SHOOT_FEED_SECONDS)
        && OneTipAutoRoute.SHOOT_FEED_SECONDS > 0
        && OneTipAutoRoute.SHOOT_FEED_SECONDS < PreloadedHiveAutoConfig.SHOOT_BATCH_TIMEOUT_SECONDS;
  }
}
