package org.firstinspires.ftc.teamcode.navigation;

import java.util.Collections;
import java.util.List;
import org.firstinspires.ftc.teamcode.config.RobotConfig;
import org.firstinspires.ftc.teamcode.navigation.BiobuzzFieldMap.Alliance;

/** Rear against the far wall, six inches clear of the Red wall; forward fifteen inches and stop. */
public final class NineRedAutoRoute extends HiveAutoRoute {
  public static final double SIDE_WALL_CLEARANCE_INCHES = 6;
  public static final double FORWARD_DISTANCE_INCHES = 15;

  public NineRedAutoRoute() { super(Alliance.RED); }
  @Override public List<Stage> stages() { return Collections.emptyList(); }
  @Override public Waypoint startingPose(BiobuzzFieldMap field) {
    return field.redParkingApproachStartPose(SIDE_WALL_CLEARANCE_INCHES);
  }
  @Override public String startLabel() { return "RED: rear on far wall, 6-inch clearance from Red wall"; }
  @Override public String description() { return "Red wall approach: forward 15 inches -> stop and brake"; }
  @Override public List<Waypoint> approach(Stage stage) {
    throw new IllegalArgumentException("9R has no scoring stages");
  }
  public Waypoint forwardTarget(BiobuzzFieldMap field) {
    Waypoint start = startingPose(field);
    return new Waypoint(start.getX(), start.getY() - FORWARD_DISTANCE_INCHES, start.getHeadingDegrees());
  }
  @Override public List<Waypoint> parkFrom(Waypoint current) {
    // Anchor to the configured start; initialization drift must not shorten or extend the leg.
    return Collections.singletonList(forwardTarget(new BiobuzzFieldMap(
        RobotConfig.Autonomous.START_LENGTH_INCHES, RobotConfig.Autonomous.START_WIDTH_INCHES)));
  }
}
