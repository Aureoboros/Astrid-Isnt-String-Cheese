package org.firstinspires.ftc.teamcode.navigation;

import java.util.Arrays;
import java.util.Collections;
import java.util.List;
import org.firstinspires.ftc.teamcode.config.Preloaded3tipHiveAutoConfig;
import org.firstinspires.ftc.teamcode.navigation.BiobuzzFieldMap.Alliance;

/** First side -> opposite side twice -> first side twice, with four separate pickups. */
public final class Preloaded3tipHiveAutoRoute extends HiveAutoRoute {
  private final PreloadedHiveAutoRoute shared;
  private static final List<Stage> STAGES = Collections.unmodifiableList(Arrays.asList(
      Stage.PRELOAD_SHOT, Stage.GARDEN_PICKUP, Stage.SECOND_INITIAL_SHOT,
      Stage.FLOWER_2_PICKUP, Stage.SECOND_REFILL_SHOT, Stage.FIELD_PICKUP,
      Stage.FIRST_REFILL_SHOT, Stage.FLOWER_1_PICKUP, Stage.FIRST_FLOWER_REFILL_SHOT));

  public Preloaded3tipHiveAutoRoute(Alliance alliance) { super(alliance); shared = new PreloadedHiveAutoRoute(alliance); }
  @Override public List<Stage> stages() { return STAGES; }
  @Override public Waypoint startingPose(BiobuzzFieldMap field) { return shared.startingPose(field); }
  @Override public String startLabel() { return shared.startLabel(); }
  @Override public double continuousFeedSeconds() { return Preloaded3tipHiveAutoConfig.SHOOT_FEED_SECONDS; }
  @Override public String description() {
    return "Hive 1 preloads -> garden -> hive 2 -> flower 2 -> hive 2 -> field at wall midpoint"
        + " -> hive 1 -> flower 1 -> hive 1 -> park (3 tip attempts)";
  }
  @Override public boolean requiresTip(Stage stage) {
    return stage == Stage.PRELOAD_SHOT || stage == Stage.SECOND_REFILL_SHOT || stage == Stage.FIRST_FLOWER_REFILL_SHOT;
  }
  @Override public boolean requiresHighTagForShot(Stage stage) { return false; }
  @Override public boolean turnsBeforeApproach(Stage stage) {
    return stage == Stage.FLOWER_1_PICKUP || stage == Stage.FLOWER_2_PICKUP
        || stage == Stage.SECOND_REFILL_SHOT;
  }
  @Override public boolean startsNewTipCycle(Stage stage) { return stage == Stage.FIRST_REFILL_SHOT; }
  @Override public int tagMin(Stage stage) {
    if (!STAGES.contains(stage) || stage.isPickup()) { throw new IllegalArgumentException("Not a three-tip shot stage"); }
    return stage == Stage.SECOND_INITIAL_SHOT || stage == Stage.SECOND_REFILL_SHOT ? secondTagMin() : firstTagMin();
  }

  @Override public List<Waypoint> approach(Stage stage) {
    switch (stage) {
      case PRELOAD_SHOT: return shared.approach(stage);
      case GARDEN_PICKUP: return shared.approach(stage);
      case SECOND_INITIAL_SHOT:
        // Leave the garden without turning next to the wall, then cross in the outer corridor.
        return points(new Waypoint(redGardenX(), -52, -90), new Waypoint(-44, -52, -90),
            new Waypoint(-44, shootingY(), -90), redSecondShootingTarget());
      case FLOWER_2_PICKUP: return shared.approach(stage);
      case SECOND_REFILL_SHOT:
        // Go directly from the completed flower-2 pickup pose to the side-2 shooting pose.
        return points(redSecondShootingTarget());
      case FLOWER_1_PICKUP: {
        // Use the flower-2 turn-once pattern, but retain one geometrically necessary clearance
        // leg: a direct shot-to-creep-start line intersects the hive footprint on this side.
        Waypoint creepStart = redFlowerApproach(stage);
        return points(new Waypoint(creepStart.getX(), -shootingY(), creepStart.getHeadingDegrees()),
            creepStart);
      }
      case FIRST_FLOWER_REFILL_SHOT:
        return points(redFlowerApproach(Stage.FLOWER_1_PICKUP),
            new Waypoint(redFlowerApproach(Stage.FLOWER_1_PICKUP).getX(), -24, 90),
            new Waypoint(-44, -shootingY(), 90), redFirstShootingTarget());
      case FIELD_PICKUP:
        // Clear side 2 and turn in the outer corridor before approaching the wall.
        return points(new Waypoint(-44, shootingY(), -90),
            new Waypoint(-44, Preloaded3tipHiveAutoConfig.RED_FIELD_PICKUP_Y,
                Preloaded3tipHiveAutoConfig.RED_FIELD_PICKUP_HEADING_DEGREES));
      case FIRST_REFILL_SHOT:
        return points(new Waypoint(-44, Preloaded3tipHiveAutoConfig.RED_FIELD_PICKUP_Y,
                Preloaded3tipHiveAutoConfig.RED_FIELD_PICKUP_HEADING_DEGREES),
            new Waypoint(-44, Preloaded3tipHiveAutoConfig.RED_FIELD_PICKUP_Y, 90),
            new Waypoint(-44, -shootingY(), 90), redFirstShootingTarget());
      default: throw new IllegalArgumentException("Stage is not in three-tip route");
    }
  }

  @Override public Waypoint pickupTarget(Stage stage) {
    if (stage == Stage.FIELD_PICKUP) {
      return points(new Waypoint(Preloaded3tipHiveAutoConfig.RED_FIELD_PICKUP_X,
          Preloaded3tipHiveAutoConfig.RED_FIELD_PICKUP_Y,
          Preloaded3tipHiveAutoConfig.RED_FIELD_PICKUP_HEADING_DEGREES)).get(0);
    }
    if (!STAGES.contains(stage) || !stage.isPickup()) { throw new IllegalArgumentException("Not a three-tip pickup"); }
    return shared.pickupTarget(stage);
  }
  @Override public List<Waypoint> parkFrom(Waypoint current) { return shared.parkFrom(current); }
}
