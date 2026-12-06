package org.firstinspires.ftc.teamcode.navigation;

import java.util.Collections;
import java.util.List;
import org.firstinspires.ftc.teamcode.config.PreloadedHiveAutoConfig;
import org.firstinspires.ftc.teamcode.navigation.BiobuzzFieldMap.Alliance;

/** A single start-to-park leg; no hive approach, pickup, shot or vision stage. */
public final class ParkOnlyAutoRoute extends HiveAutoRoute {
  public ParkOnlyAutoRoute(Alliance alliance) { super(alliance); }
  @Override public List<Stage> stages() { return Collections.emptyList(); }
  @Override public String description() { return "Selected alliance start -> directly to park (drive only)"; }
  @Override public List<Waypoint> approach(Stage stage) {
    throw new IllegalArgumentException("Park-only auto has no scoring stages");
  }
  @Override public List<Waypoint> parkFrom(Waypoint current) {
    return points(new Waypoint(PreloadedHiveAutoConfig.RED_PARK_CORNER_X,
        PreloadedHiveAutoConfig.RED_PARK_CORNER_Y, 180));
  }
}
