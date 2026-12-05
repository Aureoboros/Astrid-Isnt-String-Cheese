package org.firstinspires.ftc.teamcode.config;

/** Flower pickup servo: hardware name and the stowed/deployed positions found with the test OpMode. */
public final class FlowerServoConfig {
  private FlowerServoConfig() {}

  /** Must match the servo's name in the Robot Controller / Driver Station configuration. */
  public static final String FLOWER_SERVO = "flowerServo";

  /** Flip if the servo moves the wrong way (the test OpMode and TeleOp both honor this). */
  public static final boolean REVERSED = false;

  /**
   * Positions (0.0 to 1.0) found with "Test: Flower Servo". PLACEHOLDERS until you measure them:
   * copy the STOWED/DEPLOYED lines from that OpMode's telemetry here, then set POSITIONS_VERIFIED.
   */
  public static final double STOWED_POSITION = 0.0;
  public static final double DEPLOYED_POSITION = 0.5;

  /**
   * Safety latch: TeleTourney never moves the servo until this is true, so an unmeasured
   * placeholder can't drive the mechanism into something. Set true after measuring both positions.
   */
  public static final boolean POSITIONS_VERIFIED = false;

  // Test OpMode only.
  /** First D-pad press commands this position, then each press moves from it. */
  public static final double TEST_START_POSITION = 0.5;
  /** D-pad up/down step. */
  public static final double TEST_STEP = 0.01;
  /** D-pad right/left step for fine adjustment. */
  public static final double TEST_FINE_STEP = 0.002;

  public static boolean positionsReady() {
    return POSITIONS_VERIFIED
        && Double.isFinite(STOWED_POSITION) && Double.isFinite(DEPLOYED_POSITION)
        && STOWED_POSITION >= 0 && STOWED_POSITION <= 1
        && DEPLOYED_POSITION >= 0 && DEPLOYED_POSITION <= 1
        && STOWED_POSITION != DEPLOYED_POSITION;
  }
}
