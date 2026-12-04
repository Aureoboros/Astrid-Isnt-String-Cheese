package org.firstinspires.ftc.teamcode.navigation;

import org.firstinspires.ftc.teamcode.localization.FieldHeading;
import java.util.Arrays;
import java.util.Collections;
import java.util.List;
import org.firstinspires.ftc.teamcode.config.PreloadedHiveAutoConfig;
import org.firstinspires.ftc.teamcode.navigation.BiobuzzFieldMap.Alliance;

/** Eight nectars per hive side: preloads/garden on side 1, two flower batches on side 2. */
public final class PreloadedHiveAutoRoute extends HiveAutoRoute {
  private final Alliance alliance;
  private static final List<Stage> STAGES = Collections.unmodifiableList(Arrays.asList(
      Stage.PRELOAD_SHOT, Stage.GARDEN_PICKUP, Stage.FIRST_REFILL_SHOT,
      Stage.FLOWER_1_PICKUP, Stage.SECOND_INITIAL_SHOT, Stage.FLOWER_2_PICKUP, Stage.SECOND_REFILL_SHOT));

  public PreloadedHiveAutoRoute(Alliance alliance) { super(alliance); this.alliance = alliance; }

  private static double oppositeShotY() {
    // Red faces -Y here, so backing away from the hive increases Y; Blue is mirrored.
    return 40 + PreloadedHiveAutoConfig.OPPOSITE_SHOT_BACKOFF_INCHES;
  }

  @Override public List<Waypoint> oppositeApproach() {
    return points(new Waypoint(-44, -40, 90), new Waypoint(-44, 40, 90),
        new Waypoint(-44, oppositeShotY(), 90), new Waypoint(-12.75, oppositeShotY(), -90));
  }

  @Override public List<Stage> stages() { return STAGES; }
  @Override public boolean requiresTip(Stage stage) {
    return stage == Stage.FIRST_REFILL_SHOT || stage == Stage.SECOND_REFILL_SHOT;
  }
  @Override public String description() {
    return "Side 1: shoot 4 preloads -> garden: pick 4 -> side 1: shoot 4 and tip"
        + " -> flower 1: pick 4 -> side 2: shoot 4 -> flower 2: pick 4 -> side 2: shoot 4 and tip -> park";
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
        // Do not blend a 180-degree turn with the first 31.25-inch strafe.
        return points(new Waypoint(-44, -40, 90), new Waypoint(-44, -40, -90),
            new Waypoint(-44, -52, -90),
            new Waypoint(-60, -52, -90));
      case FIRST_REFILL_SHOT:
        // Back out to the garden approach before turning; return to the SAME first side.
        return points(new Waypoint(-60, -52, -90), new Waypoint(-44, -52, -90),
            new Waypoint(-44, -52, 90),
            new Waypoint(-44, -40, 90), new Waypoint(-12.75, -40, 90));
      case FLOWER_1_PICKUP:
        // Keep the depth-adjusted approach; extra reach is added only to the final intake creep.
        return points(new Waypoint(-44, -40, 180), new Waypoint(-44, -24, 180),
            new Waypoint(-49 + PreloadedHiveAutoConfig.FLOWER_PICKUP_DEPTH_INCHES, -24, 180));
      case SECOND_INITIAL_SHOT:
        // Back away from flower 1; use the outer corridor around the hive.
        return points(new Waypoint(-44, -24, 180), new Waypoint(-44, 40, 90),
            new Waypoint(-44, oppositeShotY(), 90), new Waypoint(-12.75, oppositeShotY(), -90));
      case FLOWER_2_PICKUP:
        // Face the flower during lateral travel, not on the short final approach segment.
        return points(new Waypoint(-24, oppositeShotY(), 90),
            new Waypoint(-24, 49 - PreloadedHiveAutoConfig.FLOWER_PICKUP_DEPTH_INCHES, 90));
      case SECOND_REFILL_SHOT:
        // Back away from flower 2, then return to the SAME side 2 for its second batch.
        return points(new Waypoint(-24, 49, 90), new Waypoint(-24, oppositeShotY(), -90),
            new Waypoint(-12.75, oppositeShotY(), -90));
      default: throw new IllegalArgumentException("Stage is not in this route");
    }
  }

  @Override public Waypoint pickupTarget(Stage stage) {
    if (stage != Stage.GARDEN_PICKUP && stage != Stage.FLOWER_1_PICKUP && stage != Stage.FLOWER_2_PICKUP) {
      throw new IllegalArgumentException("Not a garden or flower pickup");
    }
    Waypoint previous = super.pickupTarget(stage);
    double h = Math.toRadians(previous.getHeadingDegrees());
    double standoff = stage == Stage.GARDEN_PICKUP ? PreloadedHiveAutoConfig.GARDEN_PICKUP_STANDOFF_INCHES
        : PreloadedHiveAutoConfig.FLOWER_PICKUP_DEPTH_INCHES
        - PreloadedHiveAutoConfig.FLOWER_PICKUP_EXTRA_REACH_INCHES
        - (stage == Stage.FLOWER_2_PICKUP ? PreloadedHiveAutoConfig.FLOWER_2_ADDITIONAL_REACH_INCHES : 0);
    return new Waypoint(previous.getX() - standoff * Math.cos(h),
        previous.getY() - standoff * Math.sin(h), previous.getHeadingDegrees());
  }

  @Override public List<Waypoint> parkFrom(Waypoint current) {
    // Turn in the outer corridor before moving laterally to the inner parking corner.
    double redCurrentY = alliance == Alliance.RED ? current.getY() : -current.getY();
    double redHeading = alliance == Alliance.RED ? current.getHeadingDegrees()
        : FieldHeading.degrees(current.getHeadingDegrees() + 180);
    return points(new Waypoint(-44, redCurrentY, redHeading),
        new Waypoint(-44, PreloadedHiveAutoConfig.RED_PARK_CORNER_Y, 180),
        new Waypoint(PreloadedHiveAutoConfig.RED_PARK_CORNER_X,
            PreloadedHiveAutoConfig.RED_PARK_CORNER_Y, 180));
  }
}
