package org.firstinspires.ftc.teamcode.navigation;

import java.util.Arrays;
import java.util.Collections;
import java.util.List;
import org.firstinspires.ftc.teamcode.navigation.BiobuzzFieldMap.Alliance;

/** Three four-nectar batches at hive side 1, garden/flower-1 refills, then park. */
public final class BackupHiveAutoRoute extends HiveAutoRoute {
  private final PreloadedHiveAutoRoute shared;
  private static final List<Stage> STAGES = Collections.unmodifiableList(Arrays.asList(
      Stage.PRELOAD_SHOT, Stage.GARDEN_PICKUP, Stage.FIRST_REFILL_SHOT,
      Stage.FLOWER_1_PICKUP, Stage.FIRST_FLOWER_REFILL_SHOT));

  public BackupHiveAutoRoute(Alliance alliance) {
    super(alliance);
    shared = new PreloadedHiveAutoRoute(alliance);
  }

  @Override public List<Stage> stages() { return STAGES; }
  @Override public Waypoint startingPose(BiobuzzFieldMap field) { return shared.startingPose(field); }
  @Override public String startLabel() { return shared.startLabel(); }
  @Override public boolean requiresTip(Stage stage) { return false; }
  @Override public boolean requiresHighTagForShot(Stage stage) { return false; }
  @Override public String description() {
    return "Hive 1: shoot 4 preloads -> garden: pick 4 -> hive 1: shoot 4"
        + " -> flower 1: pick 4 -> hive 1: shoot 4 -> park";
  }
  @Override public int tagMin(Stage stage) {
    if (!STAGES.contains(stage) || stage.isPickup()) { throw new IllegalArgumentException("Not a backup shot stage"); }
    return firstTagMin();
  }
  @Override public List<Waypoint> approach(Stage stage) {
    if (!STAGES.contains(stage)) { throw new IllegalArgumentException("Stage is not in the backup route"); }
    if (stage == Stage.FIRST_FLOWER_REFILL_SHOT) {
      // Back out of flower 1 and turn in the outer corridor before returning to hive 1.
      return points(new Waypoint(-44, -24, 180), new Waypoint(-44, -24, 90),
          new Waypoint(-44, -shootingY(), 90), redFirstShootingTarget());
    }
    return shared.approach(stage);
  }
  @Override public Waypoint pickupTarget(Stage stage) {
    if (stage != Stage.GARDEN_PICKUP && stage != Stage.FLOWER_1_PICKUP) {
      throw new IllegalArgumentException("Backup route picks only garden and flower 1");
    }
    return shared.pickupTarget(stage);
  }
  @Override public List<Waypoint> parkFrom(Waypoint current) { return shared.farSideParkFrom(current); }
}
