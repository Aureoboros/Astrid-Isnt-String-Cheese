package org.firstinspires.ftc.teamcode.config;

/** Extra settings for five shooting batches targeting three hive tips. */
public final class Preloaded3tipHiveAutoConfig {
  private Preloaded3tipHiveAutoConfig() {}
  /** Keep every 3-tip shooting phase identical to the primary 2-tip continuous feed. */
  public static final double SHOOT_FEED_SECONDS =
      PreloadedHiveAutoConfig.CONTINUOUS_SHOOT_FEED_SECONDS;
  /** Stop with the front of the 18-inch robot this far from the side wall. */
  public static final double FIELD_PICKUP_WALL_CLEARANCE_INCHES = 3;
  /** Robot-center target at the midpoint of the Red side wall; Blue is rotated 180 degrees. */
  public static final double RED_FIELD_PICKUP_X = -72
      + RobotConfig.Autonomous.START_LENGTH_INCHES / 2
      + FIELD_PICKUP_WALL_CLEARANCE_INCHES;
  public static final double RED_FIELD_PICKUP_Y = 0;
  public static final double RED_FIELD_PICKUP_HEADING_DEGREES = 180;
  /** One intake-on pass along the four-pollen line; transit to its start remains at route speed. */
  public static final double FIELD_PICKUP_DRIVE_POWER = 0.35;

  public static boolean canRun() {
    return PreloadedHiveAutoConfig.canRun() && Double.isFinite(SHOOT_FEED_SECONDS)
        && SHOOT_FEED_SECONDS > 0 && SHOOT_FEED_SECONDS < PreloadedHiveAutoConfig.SHOOT_BATCH_TIMEOUT_SECONDS
        && Double.isFinite(FIELD_PICKUP_DRIVE_POWER) && FIELD_PICKUP_DRIVE_POWER > 0
        && FIELD_PICKUP_DRIVE_POWER <= HiveAutoConfig.MAX_DRIVE_POWER
        && Double.isFinite(FIELD_PICKUP_WALL_CLEARANCE_INCHES)
        && FIELD_PICKUP_WALL_CLEARANCE_INCHES > 0
        && Double.isFinite(RED_FIELD_PICKUP_X) && Double.isFinite(RED_FIELD_PICKUP_Y)
        && Double.isFinite(RED_FIELD_PICKUP_HEADING_DEGREES);
  }
}
