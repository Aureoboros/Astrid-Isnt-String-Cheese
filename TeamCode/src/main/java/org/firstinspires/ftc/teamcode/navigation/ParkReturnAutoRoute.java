package org.firstinspires.ftc.teamcode.navigation;

import java.util.Collections;
import java.util.List;
import org.firstinspires.ftc.teamcode.config.PreloadedHiveAutoConfig;
import org.firstinspires.ftc.teamcode.navigation.BiobuzzFieldMap.Alliance;

/** Start parked, drive forward into the field twenty-four inches, then return with the same heading. */
public final class ParkReturnAutoRoute extends HiveAutoRoute {
  public static final double OUT_DISTANCE_INCHES = 24;
  private final Alliance alliance;
  public ParkReturnAutoRoute(Alliance alliance) { super(alliance); this.alliance = alliance; }
  @Override public List<Stage> stages() { return Collections.emptyList(); }
  @Override public Waypoint startingPose(BiobuzzFieldMap field) {
    return points(new Waypoint(PreloadedHiveAutoConfig.RED_PARK_CORNER_X,
        PreloadedHiveAutoConfig.RED_PARK_CORNER_Y, 0)).get(0);
  }
  @Override public String startLabel() { return alliance + " park: robot center at displayed field pose"; }
  @Override public String description() { return "Start facing field -> forward 24 inches -> reverse 24 inches to park"; }
  @Override public List<Waypoint> approach(Stage stage) {
    throw new IllegalArgumentException("Park return has no scoring stages");
  }
  @Override public List<Waypoint> parkFrom(Waypoint current) {
    return points(new Waypoint(PreloadedHiveAutoConfig.RED_PARK_CORNER_X + OUT_DISTANCE_INCHES,
        PreloadedHiveAutoConfig.RED_PARK_CORNER_Y, 0),
        new Waypoint(PreloadedHiveAutoConfig.RED_PARK_CORNER_X,
            PreloadedHiveAutoConfig.RED_PARK_CORNER_Y, 0));
  }
}
