package org.firstinspires.ftc.teamcode.config;

/** Robot-center shooting presets in the TU06 audience-oriented field frame. */
public final class HiveNavigationConfig {
  private HiveNavigationConfig() {}
  // Blue hive is +X. Preserve the tuned 16-in lateral offset and 45-in shooting distance.
  public static final double BLUE_BUMPER_X_INCHES = 16;
  public static final double BUMPER_SHOOT_Y_INCHES = 45;
  public static final double OUTER_X_INCHES = 44;
  public static final double OUTER_Y_INCHES = 51;
}
