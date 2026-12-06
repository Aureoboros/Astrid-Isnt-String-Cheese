package org.firstinspires.ftc.teamcode.navigation;

import static org.junit.Assert.*;
import org.junit.Test;
import org.firstinspires.ftc.teamcode.config.PreloadedHiveAutoConfig;

public final class NineRedAutoRouteTest {
  @Test public void startHasSixInchChassisClearanceRearWallContactAndFifteenInchForwardLeg() {
    NineRedAutoRoute route = new NineRedAutoRoute();
    for (double[] size : new double[][] {{18, 18}, {16, 14}}) {
      BiobuzzFieldMap field = new BiobuzzFieldMap(size[0], size[1]);
      Waypoint start = route.startingPose(field), end = route.forwardTarget(field);
      assertEquals(6, start.getX() - size[1] / 2 + 72, 1e-9);
      assertEquals(72, start.getY() + size[0] / 2, 1e-9);
      assertEquals(-90, start.getHeadingDegrees(), 0);
      assertEquals(start.getX(), end.getX(), 0);
      assertEquals(15, start.getY() - end.getY(), 0);
      assertEquals(start.getHeadingDegrees(), end.getHeadingDegrees(), 0);
      assertTrue(field.footprintInsideField(start)); assertTrue(field.footprintInsideField(end));
    }
    assertTrue(route.stages().isEmpty());
    assertEquals(1, route.parkFrom(new Waypoint(-56, 62, -89)).size());
    Waypoint end = route.parkFrom(new Waypoint(-56, 62, -89)).get(0);
    assertEquals(-57, end.getX(), 0); assertEquals(48, end.getY(), 0);
  }

  @Test public void simulationMovesFifteenInchesWithoutShotsPickupsTurnsOrReturnLegAtBothSpeeds() {
    for (double speed : new double[] {100, 20}) {
      HiveRouteMovementSimulator sim = new HiveRouteMovementSimulator(new NineRedAutoRoute(),
          speed, speed * 3.6, true, PreloadedHiveAutoConfig.autoBudgetSeconds(),
          PreloadedHiveAutoConfig.legTimeoutSeconds()).run();
      assertTrue(sim.parked); assertFalse(sim.movementFault);
      assertEquals(15, sim.distance, 1e-9);
      assertEquals(0, sim.attemptedStages); assertEquals(0, sim.shootingAttempts);
      assertEquals(-57, sim.current.getX(), 0); assertEquals(48, sim.current.getY(), 0);
      double previousY = 63;
      for (Waypoint sample : sim.samples) {
        assertEquals(-57, sample.getX(), 0); assertEquals(-90, sample.getHeadingDegrees(), 0);
        assertTrue(sample.getY() <= previousY); previousY = sample.getY();
        assertTrue(sim.field.footprintInsideField(sample));
        assertTrue(Math.abs(sample.getX()) > 49.46 / 2 + Math.hypot(9, 9));
      }
    }
  }
}
