package org.firstinspires.ftc.teamcode.config;

/** Positional flower mechanism travel, autonomous presets and deployed forward extension. */
public final class FlowerServoConfig {
  private FlowerServoConfig() {}
  public static final int CONTROL_HUB_PORT = 1;
  public static final double MIN_POSITION = 0.83;
  public static final double CENTER_POSITION = 0.875;
  public static final double MAX_POSITION = 0.93;
  public static final double START_POSITION = 0.83;
  public static final double AUTO_PICKUP_POSITION = 0.91;
  /** Additional distance before each flower pickup target while deployed at 0.91. */
  public static final double DEPLOYED_EXTENSION_INCHES = 5.5;
  public static final double POSITION_STEP = 0.005;
  public static final double FINE_STEP = 0.001;
  public static final double REPEAT_SECONDS = 0.15;
  public static final boolean RANGE_VERIFIED = false;

  public static boolean autoReady() {
    return Double.isFinite(START_POSITION) && Double.isFinite(AUTO_PICKUP_POSITION)
        && MIN_POSITION >= 0 && MAX_POSITION <= 1 && MIN_POSITION <= START_POSITION
        && START_POSITION <= AUTO_PICKUP_POSITION && AUTO_PICKUP_POSITION <= MAX_POSITION
        && Double.isFinite(DEPLOYED_EXTENSION_INCHES) && DEPLOYED_EXTENSION_INCHES >= 0;
  }
}
