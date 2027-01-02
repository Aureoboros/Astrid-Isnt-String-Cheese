package org.firstinspires.ftc.teamcode.config;

/** Primary two-tip route settings; shared timing/vision settings remain in HiveAutoConfig. */
public final class PreloadedHiveAutoConfig {
  private PreloadedHiveAutoConfig() {}
  // Operator enabled live camera, intake, gate and Shoot1 for primary/backup Red and Blue routes.
  public static final boolean ROUTE_VERIFIED = true;
  public static final boolean DRY_RUN = false;
  public static final boolean MECHANISMS_ENABLED = !DRY_RUN;
  // Attempt every stage even after a failed batch/pickup; STOP and positioning faults still abort.
  public static final boolean CONTINUE_AFTER_STAGE_ERRORS = true;
  public static final double STEP_STUCK_SECONDS = 5;
  // Legacy/backup frozen-position guard; primary two-tip modes use STEP_STUCK_SECONDS.
  public static final double NO_POSITION_CHANGE_SECONDS = 2;
  public static final double MIN_POSITION_CHANGE_INCHES = 0.1;
  public static final double MIN_TRANSLATION_COMMAND = 0.08;
  // Share the operator-validated tournament gate speed/direction across primary and backup autos.
  public static final double GATE_RPM = RobotConfig.TeleTourney.GATE_RPM;
  public static final boolean GATE_REVERSED = RobotConfig.GateMotor.START_REVERSED;
  // Feedback fault guard, independent of the operator-disabled movement deadlines.
  public static final double FEED_PROGRESS_FAULT_SECONDS = 10;
  public static final double SHOOT_BATCH_TIMEOUT_SECONDS = 20;
  /** Continuous gate feed per shooting phase; timing is not a measured nectar count. */
  public static final double CONTINUOUS_SHOOT_FEED_SECONDS = 2;
  // Retains the operator-requested untimed field test, including live mechanisms.
  public static final boolean UNLIMITED_DRIVING_TEST = true;
  // Operator requested no movement timeouts for driving-only practice; STOP/fault checks remain.
  public static final double PRACTICE_LEG_TIMEOUT_SECONDS = Double.POSITIVE_INFINITY;
  public static final double PRACTICE_POSITION_TOLERANCE_INCHES = 3;
  // TU06 Figure 9-12 retrieval-opening depth. Nominal wall-clearance proxy, not total protrusion.
  // Center-to-wall distance = half-length + depth + clearance + flowerServo extension - intake reach.
  public static final double FLOWER_PICKUP_DEPTH_INCHES = 3.57;
  public static final double FLOWER_PICKUP_CLEARANCE_INCHES = 1;
  public static final double FLOWER_CREEP_INCHES = 8;
  /** Final 8-inch Flower 1/2 collection pass only; route transit remains at 70%. */
  public static final double FLOWER_PICKUP_DRIVE_POWER = 0.35;
  /** Four physical picker contacts; the installed picker presents eight contacts per output revolution. */
  public static final int FLOWER_PICKUP_APPROACHES = 4;
  public static final double FLOWER_PICKER_APPROACHES_PER_REVOLUTION = 8;
  public static final double FLOWER_PICKUP_TIMEOUT_SECONDS = 2;
  public static final double FLOWER_PICKUP_EXTRA_REACH_INCHES = 0;
  public static final double FLOWER_2_ADDITIONAL_REACH_INCHES = 0;
  public static final double GARDEN_PICKUP_STANDOFF_INCHES = 0;
  /** Total intake-on budget for the final garden creep plus any hold at the target. */
  public static final double GARDEN_PICKUP_MAX_SECONDS = 2;
  /** Shorten the lateral garden approach toward the alliance-side wall by this distance. */
  public static final double GARDEN_STRAFE_BACKOFF_INCHES = 3;
  public static final double PICKUP_POSITION_TOLERANCE_INCHES = 1;

  // Existing far-side Red loading-zone target retained by one-tip, backup and park-test routes.
  public static final double RED_PARK_CORNER_X = -61;
  public static final double RED_PARK_CORNER_Y = 48;
  /** Near-side parking target used only by the primary two-tip and three-tip routes. */
  public static final double RED_PRIMARY_PARK_NEAR_X = -61;
  public static final double RED_PRIMARY_PARK_NEAR_Y = 24;
  public static final double SHOOT_RPM = RobotConfig.TeleTourney.SHOOTER_INITIAL_RPM;
  public static final boolean SHOOT_REVERSED = RobotConfig.TeleTourney.SHOOTER_REVERSED;

  public static boolean unlimitedDrivingTest() {
    return UNLIMITED_DRIVING_TEST;
  }

  public static double autoBudgetSeconds() {
    return unlimitedDrivingTest() ? Double.POSITIVE_INFINITY : HiveAutoConfig.AUTO_BUDGET_SECONDS;
  }

  public static double legTimeoutSeconds() {
    return unlimitedDrivingTest() ? PRACTICE_LEG_TIMEOUT_SECONDS : HiveAutoConfig.LEG_TIMEOUT_SECONDS;
  }

  public static double positionToleranceInches() {
    return PRACTICE_POSITION_TOLERANCE_INCHES;
  }

  public static boolean canRun() {
    if (DRY_RUN) { return ROUTE_VERIFIED && HiveAutoConfig.ROUTE_VERIFIED; }
    // This installed single-shooter/gate route does not depend on legacy dual-shooter commissioning.
    return ROUTE_VERIFIED && HiveAutoConfig.ROUTE_VERIFIED && FlowerServoConfig.autoReady()
        && Double.isFinite(HiveAutoConfig.MAX_DRIVE_POWER) && HiveAutoConfig.MAX_DRIVE_POWER > 0
        && HiveAutoConfig.MAX_DRIVE_POWER <= 1
        && Double.isFinite(HiveAutoConfig.PICKUP_DRIVE_POWER) && HiveAutoConfig.PICKUP_DRIVE_POWER > 0
        && HiveAutoConfig.PICKUP_DRIVE_POWER <= HiveAutoConfig.MAX_DRIVE_POWER
        && Double.isFinite(FLOWER_PICKUP_DRIVE_POWER) && FLOWER_PICKUP_DRIVE_POWER > 0
        && FLOWER_PICKUP_DRIVE_POWER <= HiveAutoConfig.MAX_DRIVE_POWER
        && Double.isFinite(HiveAutoConfig.ROBOT_ORIGIN_HEIGHT_INCHES)
        && Double.isFinite(HiveAutoConfig.LOW_MIN_INCHES) && Double.isFinite(HiveAutoConfig.LOW_MAX_INCHES)
        && Double.isFinite(HiveAutoConfig.HIGH_MIN_INCHES) && Double.isFinite(HiveAutoConfig.HIGH_MAX_INCHES)
        && HiveAutoConfig.LOW_MIN_INCHES < HiveAutoConfig.LOW_MAX_INCHES
        && HiveAutoConfig.LOW_MAX_INCHES < HiveAutoConfig.HIGH_MIN_INCHES
        && HiveAutoConfig.HIGH_MIN_INCHES < HiveAutoConfig.HIGH_MAX_INCHES
        && Double.isFinite(SHOOT_RPM) && SHOOT_RPM > 0 && SHOOT_RPM <= 6000
        && Double.isFinite(GATE_RPM) && GATE_RPM >= RobotConfig.GateMotor.JAM_MIN_COMMAND_RPM
        && GATE_RPM <= RobotConfig.GateMotor.MAX_RPM
        && Double.isFinite(HiveAutoConfig.FEED_POWER) && HiveAutoConfig.FEED_POWER > 0
        && HiveAutoConfig.FEED_POWER <= 1
        && Double.isFinite(HiveAutoConfig.PICKUP_INTAKE_POWER) && HiveAutoConfig.PICKUP_INTAKE_POWER > 0
        && HiveAutoConfig.PICKUP_INTAKE_POWER <= 1
        && Double.isFinite(HiveAutoConfig.PICKUP_HOLD_SECONDS) && HiveAutoConfig.PICKUP_HOLD_SECONDS > 0
        && HiveAutoConfig.PICKUP_HOLD_SECONDS <= 5
        && Double.isFinite(HiveAutoConfig.FEED_PULSE_SECONDS) && HiveAutoConfig.FEED_PULSE_SECONDS > 0
        && HiveAutoConfig.FEED_PULSE_SECONDS <= .5 && CameraPanConfig.travelReady()
        && Double.isFinite(FEED_PROGRESS_FAULT_SECONDS) && FEED_PROGRESS_FAULT_SECONDS > 0
        && Double.isFinite(SHOOT_BATCH_TIMEOUT_SECONDS) && SHOOT_BATCH_TIMEOUT_SECONDS > 0
        && Double.isFinite(CONTINUOUS_SHOOT_FEED_SECONDS) && CONTINUOUS_SHOOT_FEED_SECONDS > 0
        && CONTINUOUS_SHOOT_FEED_SECONDS < SHOOT_BATCH_TIMEOUT_SECONDS
        && FLOWER_PICKUP_APPROACHES > 0 && Double.isFinite(FLOWER_PICKER_APPROACHES_PER_REVOLUTION)
        && FLOWER_PICKER_APPROACHES_PER_REVOLUTION > 0 && Double.isFinite(FLOWER_PICKUP_TIMEOUT_SECONDS)
        && FLOWER_PICKUP_TIMEOUT_SECONDS > 0
        && Double.isFinite(GARDEN_PICKUP_MAX_SECONDS) && GARDEN_PICKUP_MAX_SECONDS > 0;
  }
}
