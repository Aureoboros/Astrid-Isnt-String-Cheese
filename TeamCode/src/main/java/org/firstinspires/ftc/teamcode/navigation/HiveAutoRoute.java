package org.firstinspires.ftc.teamcode.navigation;

import org.firstinspires.ftc.teamcode.localization.FieldHeading;
import org.firstinspires.ftc.teamcode.config.HiveNavigationConfig;
import org.firstinspires.ftc.teamcode.config.PreloadedHiveAutoConfig;
import org.firstinspires.ftc.teamcode.config.RobotConfig;
import org.firstinspires.ftc.teamcode.config.FlowerServoConfig;
import java.util.Arrays;
import java.util.Collections;
import java.util.List;
import org.firstinspires.ftc.teamcode.navigation.BiobuzzFieldMap.Alliance;
import org.firstinspires.ftc.teamcode.navigation.BiobuzzFieldMap.StartLocation;

/**
 * Nominal, team-chosen route; coordinates must be checked against actual field CAD and robot.
 * Field-center coordinates (see BiobuzzFieldMap): red routes live in -X, blue is red rotated 180.
 */
public class HiveAutoRoute {
  /** Ordered four-pollen batches; two flowers and own garden supply the three refills. */
  public enum Stage {
    PRELOAD_SHOT(false, false), FLOWER_1_PICKUP(true, false), FIRST_REFILL_SHOT(false, true),
    FLOWER_2_PICKUP(true, false), SECOND_INITIAL_SHOT(false, false),
    GARDEN_PICKUP(true, false), SECOND_REFILL_SHOT(false, true),
    FIRST_FLOWER_REFILL_SHOT(false, false), FIELD_PICKUP(true, false);
    private final boolean pickup, requireTip;
    Stage(boolean pickup, boolean requireTip) { this.pickup = pickup; this.requireTip = requireTip; }
    public boolean isPickup() { return pickup; }
    public boolean requiresTip() { return requireTip; }
  }
  private final Alliance alliance;
  public HiveAutoRoute(Alliance alliance) { this.alliance = alliance; }

  public List<Stage> stages() {
    // Keep the legacy route stable when another route adds its own stage.
    return Collections.unmodifiableList(Arrays.asList(Stage.PRELOAD_SHOT, Stage.FLOWER_1_PICKUP,
        Stage.FIRST_REFILL_SHOT, Stage.FLOWER_2_PICKUP, Stage.SECOND_INITIAL_SHOT,
        Stage.GARDEN_PICKUP, Stage.SECOND_REFILL_SHOT));
  }
  public boolean requiresTip(Stage stage) { return stage.requiresTip(); }
  public boolean requiresHighTagForShot(Stage stage) { return true; }
  /** Rotate at the current pose before following this stage's translational approach. */
  public boolean turnsBeforeApproach(Stage stage) { return false; }
  /** Forget prior tip evidence when starting another scoring cycle on the same cell. */
  public boolean startsNewTipCycle(Stage stage) { return false; }
  public String description() {
    return "4 preloads -> flower 1 -> first tip -> flower 2 -> garden -> second tip -> park";
  }

  public StartLocation start() {
    return alliance == Alliance.RED ? StartLocation.RED_B1_AUDIENCE : StartLocation.BLUE_E6_FAR;
  }
  public Waypoint startingPose(BiobuzzFieldMap field) { return field.startPose(start()); }
  public String startLabel() { return start().toString(); }
  public double continuousFeedSeconds() { return PreloadedHiveAutoConfig.CONTINUOUS_SHOOT_FEED_SECONDS; }

  protected static double shootingY() { return HiveNavigationConfig.BUMPER_SHOOT_Y_INCHES; }

  protected static Waypoint redFirstShootingTarget() {
    return new Waypoint(-HiveNavigationConfig.BLUE_BUMPER_X_INCHES, -shootingY(), 90);
  }

  protected static Waypoint redSecondShootingTarget() {
    return new Waypoint(-HiveNavigationConfig.BLUE_BUMPER_X_INCHES, shootingY(), -90);
  }

  /** Side 1 is the right bumper target; side 2 is the left, for either alliance. */
  public Waypoint firstShootingTarget() { return points(redFirstShootingTarget()).get(0); }
  public Waypoint secondShootingTarget() { return points(redSecondShootingTarget()).get(0); }

  /** After a skipped step, reach the next approach through the outside corridor from the actual pose. */
  public List<Waypoint> recoverToApproach(Waypoint current, Stage nextStage) {
    Waypoint next = approach(nextStage).get(0);
    double corridorX = alliance == Alliance.RED ? -HiveNavigationConfig.OUTER_X_INCHES
        : HiveNavigationConfig.OUTER_X_INCHES;
    return Collections.unmodifiableList(Arrays.asList(
        new Waypoint(corridorX, current.getY(), current.getHeadingDegrees()),
        new Waypoint(corridorX, next.getY(), current.getHeadingDegrees())));
  }

  public List<Waypoint> firstApproach() {
    return points(new Waypoint(-36, -51, 90), new Waypoint(-36, -shootingY(), 90),
        redFirstShootingTarget());
  }

  public List<Waypoint> oppositeApproach() {
    return points(new Waypoint(-44, -shootingY(), 90), new Waypoint(-44, shootingY(), 90),
        redSecondShootingTarget());
  }

  public List<Waypoint> leftHiveApproach() {
    // Player POV: RED far-side cell; Blue mirrors to its audience-side cell.
    return points(new Waypoint(-HiveNavigationConfig.OUTER_X_INCHES,
        HiveNavigationConfig.OUTER_Y_INCHES, -90),
        redSecondShootingTarget());
  }

  public List<Waypoint> rightHiveApproach() {
    return points(new Waypoint(-HiveNavigationConfig.OUTER_X_INCHES,
        -HiveNavigationConfig.OUTER_Y_INCHES, 90),
        redFirstShootingTarget());
  }

  /** Retreat laterally before traversing the corridor; never draw a straight line through the hive. */
  public List<Waypoint> parkFrom(Waypoint current) {
    double corridorX = alliance == Alliance.RED ? -44 : 44;
    double parkY = alliance == Alliance.RED ? 36 : -36;
    double parkX = alliance == Alliance.RED ? -60 : 60;
    double heading = alliance == Alliance.RED ? 180 : 0;
    return Collections.unmodifiableList(Arrays.asList(
        new Waypoint(corridorX, current.getY(), current.getHeadingDegrees()),
        new Waypoint(corridorX, parkY, heading), new Waypoint(parkX, parkY, heading)));
  }

  public int firstTagMin() { return alliance == Alliance.RED ? 34 : 42; }
  public int secondTagMin() { return alliance == Alliance.RED ? 30 : 38; }

  public int tagMin(Stage stage) {
    if (stage.isPickup()) { throw new IllegalArgumentException("Pickup has no target tag cluster"); }
    return stage == Stage.PRELOAD_SHOT || stage == Stage.FIRST_REFILL_SHOT ? firstTagMin() : secondTagMin();
  }

  /** All flower/garden positions are provisional ROBOT-CENTER approach poses, not flower centers. */
  public List<Waypoint> approach(Stage stage) {
    switch (stage) {
      case PRELOAD_SHOT: return firstApproach();
      case FLOWER_1_PICKUP: {
        Waypoint flowerStart = redFlowerApproach(stage);
        // Retreat laterally at the shooting heading, turn in the clear outer corridor, then
        // approach the flower row squarely. Never blend the retreat and 90-degree turn.
        return points(new Waypoint(flowerStart.getX(), -shootingY(), 90),
            new Waypoint(flowerStart.getX(), -shootingY(), 180), flowerStart);
      }
      case FIRST_REFILL_SHOT:
        return points(new Waypoint(-44, -24, 180), new Waypoint(-44, -shootingY(), 90), redFirstShootingTarget());
      case FLOWER_2_PICKUP:
        return points(new Waypoint(-44, -shootingY(), 90), new Waypoint(-44, shootingY(), 90),
            new Waypoint(-24, shootingY(), 90), redFlowerApproach(stage));
      case SECOND_INITIAL_SHOT:
        return points(redFlowerApproach(Stage.FLOWER_2_PICKUP), new Waypoint(-24, shootingY(), -90), redSecondShootingTarget());
      case GARDEN_PICKUP:
        return points(new Waypoint(-44, shootingY(), -90), new Waypoint(-44, -52, -90), new Waypoint(redGardenX(), -52, -90));
      case SECOND_REFILL_SHOT:
        // Reverse away from the garden wall before turning; do not rotate an 18-inch robot at Y=-60.
        return points(new Waypoint(redGardenX(), -52, -90), new Waypoint(-44, -52, 0),
            new Waypoint(-44, shootingY(), 0), redSecondShootingTarget());
      default: throw new IllegalArgumentException("Unknown stage");
    }
  }

  /** Flower wall/seam alignment from TU06; robot-center approach includes footprint and clearance. */
  public Waypoint pickupTarget(Stage stage) {
    switch (stage) {
      case FLOWER_1_PICKUP: case FLOWER_2_PICKUP: return points(redFlowerTarget(stage)).get(0);
      case GARDEN_PICKUP: return points(new Waypoint(redGardenX(), -60, -90)).get(0);
      default: throw new IllegalArgumentException("Not a pickup stage");
    }
  }

  protected static double redGardenX() {
    return -60 + PreloadedHiveAutoConfig.GARDEN_STRAFE_BACKOFF_INCHES;
  }

  private static Waypoint redFlowerTarget(Stage stage) {
    double reach = PreloadedHiveAutoConfig.FLOWER_PICKUP_EXTRA_REACH_INCHES
        + (stage == Stage.FLOWER_2_PICKUP ? PreloadedHiveAutoConfig.FLOWER_2_ADDITIONAL_REACH_INCHES : 0);
    // Retrieval depth is a nominal wall-clearance proxy, not a certified flower envelope.
    double wallDistance = RobotConfig.Autonomous.START_LENGTH_INCHES / 2
        + PreloadedHiveAutoConfig.FLOWER_PICKUP_DEPTH_INCHES
        + PreloadedHiveAutoConfig.FLOWER_PICKUP_CLEARANCE_INCHES
        + FlowerServoConfig.DEPLOYED_EXTENSION_INCHES - reach;
    double center = BiobuzzFieldMap.HALF_FIELD_INCHES - wallDistance;
    if (stage == Stage.FLOWER_1_PICKUP) { return new Waypoint(-center, -24, 180); }
    if (stage == Stage.FLOWER_2_PICKUP) { return new Waypoint(-24, center, 90); }
    throw new IllegalArgumentException("Not a flower pickup");
  }

  protected static Waypoint redFlowerApproach(Stage stage) {
    Waypoint target = redFlowerTarget(stage);
    double h = Math.toRadians(target.getHeadingDegrees());
    return new Waypoint(target.getX() - PreloadedHiveAutoConfig.FLOWER_CREEP_INCHES * Math.cos(h),
        target.getY() - PreloadedHiveAutoConfig.FLOWER_CREEP_INCHES * Math.sin(h), target.getHeadingDegrees());
  }

  protected final List<Waypoint> points(Waypoint... red) {
    if (alliance == Alliance.BLUE) {
      for (int i = 0; i < red.length; i++) {
        Waypoint p = red[i];
        red[i] = new Waypoint(-p.getX(), -p.getY(),
            FieldHeading.degrees(p.getHeadingDegrees() + 180));
      }
    }
    return Collections.unmodifiableList(Arrays.asList(red));
  }
}
