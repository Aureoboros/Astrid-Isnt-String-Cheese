package org.firstinspires.ftc.teamcode.navigation;

import static org.junit.Assert.*;
import java.util.Arrays;
import java.util.List;
import org.junit.Test;
import org.firstinspires.ftc.teamcode.config.PreloadedHiveAutoConfig;
import org.firstinspires.ftc.teamcode.navigation.BiobuzzFieldMap.Alliance;
import org.firstinspires.ftc.teamcode.navigation.HiveAutoRoute.Stage;

public final class OneTipAutoRouteTest {
  @Test public void eachRouteUsesOnlyPreloadsGardenAndSameHiveRefillWithFiveSecondFeeds() {
    for (Alliance alliance : Alliance.values()) {
      OneTipAutoRoute route = new OneTipAutoRoute(alliance);
      PreloadedHiveAutoRoute shared = new PreloadedHiveAutoRoute(alliance);
      assertEquals(Arrays.asList(Stage.PRELOAD_SHOT, Stage.GARDEN_PICKUP, Stage.FIRST_REFILL_SHOT), route.stages());
      assertEquals(5, route.continuousFeedSeconds(), 0);
      assertEquals(2, shared.continuousFeedSeconds(), 0);
      for (Stage stage : route.stages()) {
        List<Waypoint> expected = shared.approach(stage), actual = route.approach(stage);
        assertEquals(expected.size(), actual.size());
        for (int i=0; i<actual.size(); i++) {
          assertPose(expected.get(i), actual.get(i));
        }
        if (!stage.isPickup()) { assertEquals(route.firstTagMin(), route.tagMin(stage)); }
      }
      assertPose(route.pickupTarget(Stage.GARDEN_PICKUP), shared.pickupTarget(Stage.GARDEN_PICKUP));
      assertPose(last(route.approach(Stage.PRELOAD_SHOT)), last(route.approach(Stage.FIRST_REFILL_SHOT)));
    }
  }
  @Test public void liveRedAndBlueSimulationsShootTwiceForFiveSecondsAndPark() {
    for (Alliance alliance : Alliance.values()) {
      for (double speed : new double[] {100, 20}) {
        HiveRouteMovementSimulator sim = simulation(alliance, speed).run();
        assertEquals("FULL_ROUTE_PARKED", sim.outcome);
        assertTrue(sim.parked); assertFalse(sim.movementFault);
        assertEquals(3, sim.completedStages); assertEquals(2, sim.completedShootingPhases);
        assertEquals(2, sim.shootingAttempts); assertTrue(sim.inventoryUnknown);
        assertEquals(alliance == Alliance.BLUE ? 61 : -61, sim.current.getX(), 0);
        assertEquals(alliance == Alliance.BLUE ? -48 : 48, sim.current.getY(), 0);
        for (HiveRouteMovementSimulator.StageTiming stage : sim.stageTimings) {
          double duration = stage.completed-stage.approachEnded;
          if (stage.stage.isPickup()) { assertEquals(2, duration, .021); }
          else { assertTrue(duration >= 5); assertTrue(duration < 5.5); }
        }
        for (Waypoint p : sim.samples) {
          assertTrue(sim.field.footprintInsideField(p));
          double radius = Math.hypot(9, 9);
          assertFalse("Route crosses nominal hive frame", Math.abs(p.getX()) < 49.46/2+radius
              && Math.abs(p.getY()) < 38.95/2+radius);
        }
      }
    }
  }
  @Test public void failedFirstShotStillAttemptsGardenSecondShotAndParkingOnBothAlliances() {
    for (Alliance alliance : Alliance.values()) {
      HiveRouteMovementSimulator sim = simulation(alliance, 20);
      sim.stalledShotStages.add(Stage.PRELOAD_SHOT);
      sim.run();
      assertTrue(sim.parked); assertFalse(sim.movementFault);
      assertEquals(3, sim.attemptedStages); assertEquals(1, sim.skippedStages);
      assertEquals(2, sim.shootingAttempts); assertEquals(1, sim.completedShootingPhases);
      assertEquals(Stage.FIRST_REFILL_SHOT, sim.stageTimings.get(1).stage);
    }
  }
  private HiveRouteMovementSimulator simulation(Alliance alliance, double speed) {
    return new HiveRouteMovementSimulator(new OneTipAutoRoute(alliance), speed, speed*3.6, false,
        PreloadedHiveAutoConfig.autoBudgetSeconds(), PreloadedHiveAutoConfig.legTimeoutSeconds());
  }
  private Waypoint last(List<Waypoint> points) { return points.get(points.size()-1); }
  private void assertPose(Waypoint a, Waypoint b) {
    assertEquals(a.getX(), b.getX(), 0); assertEquals(a.getY(), b.getY(), 0);
    assertEquals(a.getHeadingDegrees(), b.getHeadingDegrees(), 0);
  }
}
