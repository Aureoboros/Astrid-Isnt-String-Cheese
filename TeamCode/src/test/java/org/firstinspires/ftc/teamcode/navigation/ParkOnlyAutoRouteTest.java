package org.firstinspires.ftc.teamcode.navigation;

import static org.junit.Assert.*;
import org.junit.Test;
import org.firstinspires.ftc.teamcode.config.PreloadedHiveAutoConfig;
import org.firstinspires.ftc.teamcode.navigation.BiobuzzFieldMap.Alliance;

public final class ParkOnlyAutoRouteTest {
  @Test public void bothAlliancesTakeOneDirectLegWithoutScoringAndCompleteAtSlowSpeed() {
    for (Alliance alliance : Alliance.values()) {
      ParkOnlyAutoRoute route = new ParkOnlyAutoRoute(alliance);
      BiobuzzFieldMap field = new BiobuzzFieldMap(18, 18);
      Waypoint start = field.startPose(route.start());
      assertTrue(route.stages().isEmpty());
      assertEquals(1, route.parkFrom(start).size());
      Waypoint park = route.parkFrom(start).get(0);
      assertEquals(alliance == Alliance.RED ? -61 : 61, park.getX(), 0);
      assertEquals(alliance == Alliance.RED ? 48 : -48, park.getY(), 0);
      for (double speed : new double[] {100, 20}) {
        HiveRouteMovementSimulator sim = new HiveRouteMovementSimulator(route, speed, speed * 3.6, true,
            PreloadedHiveAutoConfig.autoBudgetSeconds(), PreloadedHiveAutoConfig.legTimeoutSeconds()).run();
        assertEquals("FULL_ROUTE_PARKED", sim.outcome);
        assertTrue(sim.parked);
        assertEquals(0, sim.completedStages);
        assertEquals(0, sim.inventory.getTotalFed());
        assertEquals(Math.hypot(park.getX()-start.getX(), park.getY()-start.getY()), sim.distance, 1e-6);
        for (Waypoint sample : sim.samples) {
          assertTrue(field.footprintInsideField(sample));
          double radius = Math.hypot(9, 9);
          assertFalse("Direct route crosses nominal hive frame", Math.abs(sample.getX()) < 49.46/2+radius
              && Math.abs(sample.getY()) < 38.95/2+radius);
          double extent = 9 * (Math.abs(Math.cos(Math.toRadians(sample.getHeadingDegrees())))
              + Math.abs(Math.sin(Math.toRadians(sample.getHeadingDegrees()))));
          assertTrue(alliance == Alliance.RED ? sample.getX()+extent <= 0 : sample.getX()-extent >= 0);
        }
      }
    }
  }
}
