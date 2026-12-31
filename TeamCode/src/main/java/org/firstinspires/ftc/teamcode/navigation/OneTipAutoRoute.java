package org.firstinspires.ftc.teamcode.navigation;

import java.util.Arrays;
import java.util.Collections;
import java.util.List;
import org.firstinspires.ftc.teamcode.navigation.BiobuzzFieldMap.Alliance;

/** Two continuous batches at the first hive side, with one garden pickup, then park. */
public final class OneTipAutoRoute extends HiveAutoRoute {
  public static final double SHOOT_FEED_SECONDS = 5;
  private static final List<Stage> STAGES = Collections.unmodifiableList(Arrays.asList(
      Stage.PRELOAD_SHOT, Stage.GARDEN_PICKUP, Stage.FIRST_REFILL_SHOT));
  private final PreloadedHiveAutoRoute shared;
  public OneTipAutoRoute(Alliance alliance) { super(alliance); shared = new PreloadedHiveAutoRoute(alliance); }
  @Override public List<Stage> stages() { return STAGES; }
  @Override public Waypoint startingPose(BiobuzzFieldMap field) { return shared.startingPose(field); }
  @Override public String startLabel() { return shared.startLabel(); }
  @Override public double continuousFeedSeconds() { return SHOOT_FEED_SECONDS; }
  @Override public String description() {
    return "Hive 1: shoot preloads (5s) -> garden: pick 4 -> hive 1: shoot refill (5s) -> park";
  }
  @Override public boolean requiresTip(Stage stage) { return false; }
  @Override public boolean requiresHighTagForShot(Stage stage) { return false; }
  @Override public int tagMin(Stage stage) {
    if (!STAGES.contains(stage) || stage.isPickup()) { throw new IllegalArgumentException("Not a one-tip shot stage"); }
    return firstTagMin();
  }
  @Override public List<Waypoint> approach(Stage stage) {
    if (!STAGES.contains(stage)) { throw new IllegalArgumentException("Stage is not in one-tip route"); }
    return shared.approach(stage);
  }
  @Override public Waypoint pickupTarget(Stage stage) {
    if (stage != Stage.GARDEN_PICKUP) { throw new IllegalArgumentException("One-tip route picks only the garden"); }
    return shared.pickupTarget(stage);
  }
  @Override public List<Waypoint> parkFrom(Waypoint current) { return shared.farSideParkFrom(current); }
}
