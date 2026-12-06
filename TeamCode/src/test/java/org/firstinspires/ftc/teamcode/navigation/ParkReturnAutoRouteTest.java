package org.firstinspires.ftc.teamcode.navigation;

import static org.junit.Assert.*;
import java.util.List;
import org.junit.Test;
import org.firstinspires.ftc.teamcode.config.PreloadedHiveAutoConfig;
import org.firstinspires.ftc.teamcode.navigation.BiobuzzFieldMap.Alliance;

public final class ParkReturnAutoRouteTest {
  @Test public void eachRouteStartsAtParkFacingFieldAndDrivesForwardExactlyTwentyFourInches() {
    BiobuzzFieldMap field = new BiobuzzFieldMap(18, 18);
    for (Alliance alliance : Alliance.values()) {
      ParkReturnAutoRoute route = new ParkReturnAutoRoute(alliance);
      Waypoint start = route.startingPose(field);
      Waypoint existingPark = new ParkOnlyAutoRoute(alliance).parkFrom(start).get(0);
      assertEquals(existingPark.getX(), start.getX(), 0);
      assertEquals(existingPark.getY(), start.getY(), 0);
      assertEquals(alliance == Alliance.BLUE ? 180 : 0, start.getHeadingDegrees(), 0);
      assertTrue(route.stages().isEmpty());
      List<Waypoint> legs = route.parkFrom(start);
      assertEquals(2, legs.size());
      Waypoint out = legs.get(0), back = legs.get(1);
      double h = Math.toRadians(start.getHeadingDegrees());
      assertEquals(24, (out.getX()-start.getX())*Math.cos(h)
          + (out.getY()-start.getY())*Math.sin(h), 1e-9);
      assertTrue(Math.abs(out.getX()) < Math.abs(start.getX()));
      assertEquals(start.getY(), out.getY(), 0);
      assertEquals(start.getHeadingDegrees(), out.getHeadingDegrees(), 0);
      assertEquals(start.getX(), back.getX(), 0); assertEquals(start.getY(), back.getY(), 0);
      assertEquals(start.getHeadingDegrees(), back.getHeadingDegrees(), 0);
    }
  }
  @Test public void bothAllianceSimulationsTravelFortyEightInchesAndReturnWithoutScoring() {
    for (Alliance alliance : Alliance.values()) {
      for (double speed : new double[] {100, 20}) {
        HiveRouteMovementSimulator sim = new HiveRouteMovementSimulator(new ParkReturnAutoRoute(alliance),
            speed, speed*3.6, true, PreloadedHiveAutoConfig.autoBudgetSeconds(),
            PreloadedHiveAutoConfig.legTimeoutSeconds()).run();
        assertTrue(sim.parked); assertEquals("FULL_ROUTE_PARKED", sim.outcome);
        assertEquals(48, sim.distance, 1e-9);
        assertEquals(0, sim.attemptedStages); assertEquals(0, sim.shootingAttempts);
        assertEquals(sim.samples.get(0).getX(), sim.current.getX(), 0);
        assertEquals(sim.samples.get(0).getY(), sim.current.getY(), 0);
        for (Waypoint p : sim.samples) {
          assertTrue(sim.field.footprintInsideField(p));
          assertTrue("Out-and-back must stay outside the nominal hive frame", Math.abs(p.getX()) >= 37);
          assertEquals(alliance == Alliance.BLUE ? -48 : 48, p.getY(), 0);
        }
      }
    }
  }
  @Test public void competitionStartAlignmentDoesNotChangeParkReturnStart() {
    BiobuzzFieldMap field = new BiobuzzFieldMap(18, 18);
    for (Alliance alliance : Alliance.values()) {
      HiveAutoRoute route = new PreloadedHiveAutoRoute(alliance);
      assertEquals(alliance == Alliance.RED ? -33 : 33, route.startingPose(field).getX(), 0);
      assertEquals(field.startPose(route.start()).getY(), route.startingPose(field).getY(), 0);
      assertEquals(field.startPose(route.start()).getHeadingDegrees(), route.startingPose(field).getHeadingDegrees(), 0);
      assertEquals(alliance == Alliance.RED ? -61 : 61,
          new ParkReturnAutoRoute(alliance).startingPose(field).getX(), 0);
    }
  }
}
