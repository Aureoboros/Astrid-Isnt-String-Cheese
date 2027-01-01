package org.firstinspires.ftc.teamcode.navigation;

import org.firstinspires.ftc.teamcode.localization.FieldHeading;
import java.util.Arrays;
import java.util.Collections;
import java.util.List;
import org.firstinspires.ftc.teamcode.config.PreloadedHiveAutoConfig;
import org.firstinspires.ftc.teamcode.navigation.BiobuzzFieldMap.Alliance;

/** Tip side 1 with preloads, then use garden and flower 2 batches to tip side 2. */
public final class PreloadedHiveAutoRoute extends HiveAutoRoute {
  private final Alliance alliance;
  private static final List<Stage> STAGES = Collections.unmodifiableList(Arrays.asList(
      Stage.PRELOAD_SHOT, Stage.GARDEN_PICKUP, Stage.SECOND_INITIAL_SHOT,
      Stage.FLOWER_2_PICKUP, Stage.SECOND_REFILL_SHOT));

  public PreloadedHiveAutoRoute(Alliance alliance) { super(alliance); this.alliance = alliance; }

  @Override public Waypoint startingPose(BiobuzzFieldMap field) {
    return field.rightAlignedHiveStartPose(alliance);
  }
  @Override public String startLabel() { return super.startLabel() + " / right edge aligned, facing field"; }

  @Override public List<Waypoint> oppositeApproach() {
    return points(new Waypoint(-44, -shootingY(), 90), new Waypoint(-44, shootingY(), 90),
        redSecondShootingTarget());
  }

  @Override public List<Stage> stages() { return STAGES; }
  @Override public boolean requiresTip(Stage stage) {
    return stage == Stage.PRELOAD_SHOT || stage == Stage.SECOND_REFILL_SHOT;
  }
  @Override public boolean turnsBeforeApproach(Stage stage) {
    return stage == Stage.FLOWER_2_PICKUP || stage == Stage.SECOND_REFILL_SHOT;
  }
  @Override public String description() {
    return "Side 1: shoot 4 preloads and tip -> garden: pick 4 -> side 2: shoot 4"
        + " -> flower 2: pick 4 -> side 2: shoot 4 and tip -> park";
  }

  @Override public int tagMin(Stage stage) {
    if (stage.isPickup()) { throw new IllegalArgumentException("Pickup has no target tags"); }
    switch (stage) {
      case PRELOAD_SHOT: case FIRST_REFILL_SHOT: return firstTagMin();
      case SECOND_INITIAL_SHOT: case SECOND_REFILL_SHOT: return secondTagMin();
      default: throw new IllegalArgumentException("Stage is not in this route");
    }
  }

  @Override public List<Waypoint> approach(Stage stage) {
    switch (stage) {
      case PRELOAD_SHOT: return firstApproach();
      case GARDEN_PICKUP:
        // Strafe clear of the hive at the shooting heading, then turn in place in the corridor.
        // Do not blend a 180-degree turn with the initial lateral retreat.
        return points(new Waypoint(-44, -shootingY(), 90), new Waypoint(-44, -shootingY(), -90),
            new Waypoint(-44, -52, -90),
            new Waypoint(redGardenX(), -52, -90));
      case FIRST_REFILL_SHOT:
        // Shared by the one-tip, backup and three-tip routes.
        return points(new Waypoint(redGardenX(), -52, -90), new Waypoint(-44, -52, -90),
            new Waypoint(-44, -52, 90),
            new Waypoint(-44, -shootingY(), 90), redFirstShootingTarget());
      case FLOWER_1_PICKUP: {
        // Shared by the backup and three-tip routes. Retreat without turning, rotate in the
        // clear corridor, then travel parallel to the wall to the exact 8-inch creep start.
        Waypoint flowerStart = redFlowerApproach(stage);
        return points(new Waypoint(flowerStart.getX(), -shootingY(), 90),
            new Waypoint(flowerStart.getX(), -shootingY(), 180), flowerStart);
      }
      case SECOND_INITIAL_SHOT:
        // Leave the garden before turning, then cross to the opposite hive side in the outer corridor.
        return points(new Waypoint(redGardenX(), -52, -90), new Waypoint(-44, -52, -90),
            new Waypoint(-44, shootingY(), -90), redSecondShootingTarget());
      case FLOWER_2_PICKUP:
        // The executor turns in place first, then drives directly to the calculated creep start.
        return points(redFlowerApproach(stage));
      case SECOND_REFILL_SHOT:
        // Go directly from the completed flower-2 pickup pose to the side-2 shooting pose.
        return points(redSecondShootingTarget());
      default: throw new IllegalArgumentException("Stage is not in this route");
    }
  }

  @Override public Waypoint pickupTarget(Stage stage) {
    if (stage != Stage.GARDEN_PICKUP && stage != Stage.FLOWER_1_PICKUP && stage != Stage.FLOWER_2_PICKUP) {
      throw new IllegalArgumentException("Not a garden or flower pickup");
    }
    Waypoint previous = super.pickupTarget(stage);
    double h = Math.toRadians(previous.getHeadingDegrees());
    double standoff = stage == Stage.GARDEN_PICKUP ? PreloadedHiveAutoConfig.GARDEN_PICKUP_STANDOFF_INCHES : 0;
    return new Waypoint(previous.getX() - standoff * Math.cos(h),
        previous.getY() - standoff * Math.sin(h), previous.getHeadingDegrees());
  }

  @Override public List<Waypoint> parkFrom(Waypoint current) {
    return parkFrom(current, PreloadedHiveAutoConfig.RED_PRIMARY_PARK_NEAR_X,
        PreloadedHiveAutoConfig.RED_PRIMARY_PARK_NEAR_Y);
  }

  /** Retains the established far-side target for routes that only borrow this route's helpers. */
  List<Waypoint> farSideParkFrom(Waypoint current) {
    return parkFrom(current, PreloadedHiveAutoConfig.RED_PARK_CORNER_X,
        PreloadedHiveAutoConfig.RED_PARK_CORNER_Y);
  }

  private List<Waypoint> parkFrom(Waypoint current, double redParkX, double redParkY) {
    // Turn in the outer corridor before moving laterally into the parking zone.
    double redCurrentY = alliance == Alliance.RED ? current.getY() : -current.getY();
    double redHeading = alliance == Alliance.RED ? current.getHeadingDegrees()
        : FieldHeading.degrees(current.getHeadingDegrees() + 180);
    return points(new Waypoint(-44, redCurrentY, redHeading),
        new Waypoint(-44, redParkY, 180),
        new Waypoint(redParkX, redParkY, 180));
  }
}
