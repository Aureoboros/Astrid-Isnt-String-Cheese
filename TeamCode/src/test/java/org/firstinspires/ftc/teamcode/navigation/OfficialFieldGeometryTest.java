package org.firstinspires.ftc.teamcode.navigation;

import static org.junit.Assert.*;
import java.util.Arrays;
import java.util.List;
import org.junit.Test;
import org.firstinspires.ftc.teamcode.config.PreloadedHiveAutoConfig;
import org.firstinspires.ftc.teamcode.config.RobotConfig;
import org.firstinspires.ftc.teamcode.navigation.BiobuzzFieldMap.Alliance;
import org.firstinspires.ftc.teamcode.navigation.HiveAutoRoute.Stage;

/** TU06 wall anchors, alliance hive sides and independent robot-footprint checks. */
public final class OfficialFieldGeometryTest {
  @Test public void allRoutesUseSameFlowerWallClearanceWithoutAccumulatedReachOffsets() {
    assertEquals(3.57, PreloadedHiveAutoConfig.FLOWER_PICKUP_DEPTH_INCHES, 0);
    assertEquals(0, PreloadedHiveAutoConfig.FLOWER_PICKUP_EXTRA_REACH_INCHES, 0);
    assertEquals(0, PreloadedHiveAutoConfig.FLOWER_2_ADDITIONAL_REACH_INCHES, 0);
    BiobuzzFieldMap field = new BiobuzzFieldMap(18, 18);
    for (Alliance a : Alliance.values()) {
      double sign = a == Alliance.BLUE ? 1 : -1;
      for (HiveAutoRoute route : Arrays.asList(new HiveAutoRoute(a),
          new PreloadedHiveAutoRoute(a), new BackupHiveAutoRoute(a))) {
        for (Stage stage : Arrays.asList(Stage.FLOWER_1_PICKUP, Stage.FLOWER_2_PICKUP)) {
          if (route instanceof BackupHiveAutoRoute && stage == Stage.FLOWER_2_PICKUP) { continue; }
          Waypoint target = route.pickupTarget(stage);
          double wallCoordinate = stage == Stage.FLOWER_1_PICKUP ? target.getX() : target.getY();
          double seamCoordinate = stage == Stage.FLOWER_1_PICKUP ? target.getY() : target.getX();
          assertEquals(24*sign, seamCoordinate, 1e-9);
          double wallToFront = 72 - Math.abs(wallCoordinate) - RobotConfig.Autonomous.START_LENGTH_INCHES/2;
          assertEquals(4.57, wallToFront, 1e-9); // 3.57-in nominal depth + 1-in approach margin.
          assertTrue(field.footprintInsideField(target));
          List<Waypoint> approach = route.approach(stage);
          Waypoint start = approach.get(approach.size()-1);
          assertEquals(8, Math.hypot(start.getX()-target.getX(), start.getY()-target.getY()), 1e-9);
        }
      }
    }
  }

  @Test public void bumpersAndAutoShotsPointTowardOwnHiveInOfficialAxes() {
    for (Alliance a : Alliance.values()) {
      double sign = a == Alliance.BLUE ? 1 : -1;
      HiveAutoRoute route = new HiveAutoRoute(a);
      for (List<Waypoint> points : Arrays.asList(route.leftHiveApproach(), route.rightHiveApproach(),
          route.firstApproach(), route.oppositeApproach())) {
        Waypoint end = points.get(points.size()-1);
        assertTrue(end.getX()*sign > 0);
        double heading = Math.toRadians(end.getHeadingDegrees());
        assertEquals(0, Math.cos(heading), 1e-9);
        assertTrue(end.getY()*Math.sin(heading) < 0); // Forward ray heads toward the hive, not away.
      }
    }
  }
}
