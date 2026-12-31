package org.firstinspires.ftc.teamcode.navigation;

import static org.junit.Assert.*;
import java.util.Arrays;
import org.junit.Test;
import org.firstinspires.ftc.teamcode.config.PreloadedHiveAutoConfig;
import org.firstinspires.ftc.teamcode.navigation.BiobuzzFieldMap.Alliance;
import org.firstinspires.ftc.teamcode.navigation.BiobuzzFieldMap.StartLocation;

public final class RightAlignedHiveStartTest {
  @Test public void rightSideTouchesBoxEdgeAndRearTouchesWallForBothRobotSizes() {
    for (double[] dimensions : new double[][] {{18, 18}, {16, 14}}) {
      double length = dimensions[0], width = dimensions[1];
      BiobuzzFieldMap field = new BiobuzzFieldMap(length, width);
      for (Alliance alliance : Alliance.values()) {
        Waypoint start = field.rightAlignedHiveStartPose(alliance);
        double sign = alliance == Alliance.RED ? -1 : 1;
        double heading = Math.toRadians(start.getHeadingDegrees());
        // Robot-right vector is (sin heading, -cos heading).
        assertEquals(sign * 24, start.getX() + width / 2 * Math.sin(heading), 1e-9);
        assertEquals(sign * 72, start.getY() - length / 2 * Math.sin(heading), 1e-9);
        assertEquals(sign * (24 + width / 2), start.getX(), 1e-9);
        assertTrue(field.footprintInsideField(start));
        assertEquals(0, Math.cos(heading), 1e-9);
        assertTrue(start.getY() * Math.sin(heading) < 0);
      }
    }
  }

  @Test public void legacyPresetsAndParkTestStartsRemainUnchanged() {
    BiobuzzFieldMap field = new BiobuzzFieldMap(18, 18);
    assertEquals(-36, field.startPose(StartLocation.RED_B1_AUDIENCE).getX(), 0);
    assertEquals(36, field.startPose(StartLocation.BLUE_E6_FAR).getX(), 0);
    for (Alliance alliance : Alliance.values()) {
      assertEquals(field.startPose(new HiveAutoRoute(alliance).start()).getX(),
          new ParkOnlyAutoRoute(alliance).startingPose(field).getX(), 0);
      assertEquals(alliance == Alliance.RED ? -61 : 61,
          new ParkReturnAutoRoute(alliance).startingPose(field).getX(), 0);
    }
  }

  @Test public void allSixCompetitionRoutesSimulateFromAlignedStartToParkAtBothSpeeds() {
    for (Alliance alliance : Alliance.values()) {
      for (HiveAutoRoute route : Arrays.asList(new PreloadedHiveAutoRoute(alliance),
          new OneTipAutoRoute(alliance), new BackupHiveAutoRoute(alliance))) {
        for (double speed : new double[] {100, 20}) {
          HiveRouteMovementSimulator sim = new HiveRouteMovementSimulator(route, speed,
              speed * 3.6, false, PreloadedHiveAutoConfig.autoBudgetSeconds(),
              PreloadedHiveAutoConfig.legTimeoutSeconds()).run();
          Waypoint start = sim.samples.get(0);
          assertEquals(alliance == Alliance.RED ? -33 : 33, start.getX(), 0);
          assertEquals(alliance == Alliance.RED ? -63 : 63, start.getY(), 0);
          assertTrue(route.startLabel().contains("right edge aligned"));
          assertTrue(sim.parked); assertFalse(sim.movementFault);
          assertEquals(route.stages().size(), sim.completedStages);
          assertEquals(alliance == Alliance.RED ? -61 : 61, sim.current.getX(), 0);
          double redParkY = route instanceof PreloadedHiveAutoRoute ? 24 : 48;
          assertEquals(alliance == Alliance.RED ? redParkY : -redParkY, sim.current.getY(), 0);
          for (Waypoint sample : sim.samples) { assertTrue(sim.field.footprintInsideField(sample)); }
        }
      }
    }
  }
}
