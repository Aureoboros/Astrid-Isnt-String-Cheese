package org.firstinspires.ftc.teamcode.config;

/** Independent positional flower servo calibration; these initial values are provisional. */
public final class FlowerServoConfig {
  private FlowerServoConfig() {}
  public static final int CONTROL_HUB_PORT = 1;
  public static final double MIN_POSITION = 0.45;
  public static final double CENTER_POSITION = 0.50;
  public static final double MAX_POSITION = 0.55;
  public static final double START_POSITION = 0.50;
  public static final double POSITION_STEP = 0.005;
  public static final double FINE_STEP = 0.001;
  public static final double REPEAT_SECONDS = 0.15;
  public static final boolean RANGE_VERIFIED = false;
}
