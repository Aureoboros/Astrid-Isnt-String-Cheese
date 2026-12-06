package org.firstinspires.ftc.teamcode.navigation;

import static org.junit.Assert.*;
import org.firstinspires.ftc.teamcode.config.HiveAutoConfig;
import org.firstinspires.ftc.teamcode.config.PreloadedHiveAutoConfig;
import org.firstinspires.ftc.teamcode.navigation.BiobuzzFieldMap.Alliance;
import org.junit.Test;

/** Illustrative speed profiles, NOT measured robot velocities or a test of Pedro PID dynamics. */
public final class HiveRouteMovementSimulationTest {
  @Test public void eachFailedShootingPhaseStillAllowsEveryLaterShootingPhaseAndParking() {
    for (Alliance alliance : Alliance.values()) {
      PreloadedHiveAutoRoute route = new PreloadedHiveAutoRoute(alliance);
      for (HiveAutoRoute.Stage failed : route.stages()) {
        if (failed.isPickup()) { continue; }
        HiveRouteMovementSimulator sim = new HiveRouteMovementSimulator(route, 20, 72, false,
            PreloadedHiveAutoConfig.autoBudgetSeconds(), PreloadedHiveAutoConfig.legTimeoutSeconds());
        sim.stalledShotStages.add(failed);
        sim.run();
        assertEquals(4, sim.shootingAttempts);
        assertEquals(3, sim.completedShootingPhases);
        assertEquals(1, sim.skippedStages);
        assertTrue(sim.inventoryUnknown); assertTrue(sim.parked); assertFalse(sim.movementFault);
      }
    }
  }
  @Test public void primaryAndBackupGardenIntakeIsBoundedAndSlowPartialApproachStillParks() {
    for (Alliance alliance : Alliance.values()) {
      for (HiveAutoRoute route : java.util.Arrays.asList(new PreloadedHiveAutoRoute(alliance),
          new BackupHiveAutoRoute(alliance))) {
        for (double speed : new double[] {100, 2}) {
          HiveRouteMovementSimulator sim = new HiveRouteMovementSimulator(route, speed, speed * 3.6, false,
              PreloadedHiveAutoConfig.autoBudgetSeconds(), PreloadedHiveAutoConfig.legTimeoutSeconds()).run();
          assertTrue(sim.parked);
          assertEquals("FULL_ROUTE_PARKED", sim.outcome);
          HiveRouteMovementSimulator.StageTiming garden = sim.stageTimings.get(1);
          assertEquals(HiveAutoRoute.Stage.GARDEN_PICKUP, garden.stage);
          assertEquals(2, garden.completed - garden.approachEnded, 0.021);
          if (speed == 2) {
            assertEquals(garden.creepEnded, garden.completed, 0); // Creep uses entire budget; no extra dwell.
          } else {
            assertTrue(garden.completed > garden.creepEnded); // Early arrival holds for remainder only.
          }
        }
      }
    }
  }

  @Test public void stalledMovementAndTagWaitsSkipTheirStagesAndStillAttemptEveryStageAndPark() {
    for (Alliance alliance : Alliance.values()) {
      for (HiveAutoRoute.Stage stalled : HiveAutoRoute.Stage.values()) {
        PreloadedHiveAutoRoute route = new PreloadedHiveAutoRoute(alliance);
        if (!route.stages().contains(stalled)) { continue; }
        HiveRouteMovementSimulator sim = new HiveRouteMovementSimulator(route, 20, 72, false,
            PreloadedHiveAutoConfig.autoBudgetSeconds(), PreloadedHiveAutoConfig.legTimeoutSeconds());
        sim.stalledMovementStages.add(stalled);
        sim.run();
        assertEquals(7, sim.attemptedStages);
        assertEquals(1, sim.skippedStages);
        assertTrue(sim.parked); assertFalse(sim.movementFault);
        assertTrue(sim.inventoryUnknown);
        for (Waypoint p : sim.samples) {
          assertTrue(sim.field.footprintInsideField(p));
          double radius = Math.hypot(9, 9);
          assertFalse("Skipped-stage recovery crosses nominal hive frame",
              Math.abs(p.getX()) < 49.46/2+radius && Math.abs(p.getY()) < 38.95/2+radius);
        }
      }
      HiveRouteMovementSimulator sim = new HiveRouteMovementSimulator(alliance, 20, 72, false,
          PreloadedHiveAutoConfig.autoBudgetSeconds(), PreloadedHiveAutoConfig.legTimeoutSeconds());
      for (HiveAutoRoute.Stage stage : sim.route.stages()) {
        if (!stage.isPickup()) { sim.stalledShotStages.add(stage); }
      }
      sim.run();
      assertEquals(7, sim.attemptedStages);
      assertEquals(4, sim.skippedStages);
      assertTrue(sim.parked); assertFalse(sim.movementFault);
    }
  }

  @Test public void simulatedLiveRedBlueRoutesCompleteAllBatchesAndParkAtNominalAndSlowSpeeds() {
    for (double linear : new double[] {100, 20}) {
      HiveRouteMovementSimulator red = new HiveRouteMovementSimulator(Alliance.RED, linear, linear * 3.6, false,
          PreloadedHiveAutoConfig.autoBudgetSeconds(), PreloadedHiveAutoConfig.legTimeoutSeconds()).run();
      HiveRouteMovementSimulator blue = new HiveRouteMovementSimulator(Alliance.BLUE, linear, linear * 3.6, false,
          PreloadedHiveAutoConfig.autoBudgetSeconds(), PreloadedHiveAutoConfig.legTimeoutSeconds()).run();
      for (HiveRouteMovementSimulator s : new HiveRouteMovementSimulator[] {red, blue}) {
        Alliance a = s == red ? Alliance.RED : Alliance.BLUE;
        System.out.println("SIMULATED LIVE, assumed full-power " + linear + " in/s: " + s.summary(a));
        for (String event : s.events) { System.out.println("  " + event); }
        s.printPickupTimings();
        assertEquals("FULL_ROUTE_PARKED", s.outcome);
        assertEquals(7, s.completedStages); assertEquals(0, s.inventory.getTotalFed());
        assertEquals(4, s.shootingAttempts); assertEquals(4, s.completedShootingPhases);
        assertTrue(s.inventoryUnknown); assertEquals(0, s.confirmedTips); assertTrue(s.parked);
        assertFalse(s.reserveReached); assertFalse(s.movementFault);
        assertEquals(a == Alliance.RED ? -61 : 61, s.current.getX(), 1e-6);
        assertEquals(a == Alliance.RED ? 48 : -48, s.current.getY(), 1e-6);
        for (Waypoint p : s.samples) {
          assertTrue("Footprint left field", s.field.footprintInsideField(p));
          double extent = 9 * (Math.abs(Math.cos(Math.toRadians(p.getHeadingDegrees())))
              + Math.abs(Math.sin(Math.toRadians(p.getHeadingDegrees()))));
          assertTrue("Footprint crossed alliance half", a == Alliance.RED ? p.getX() + extent <= 0
              : p.getX() - extent >= 0);
          double radius = Math.hypot(9, 9);
          assertFalse("Nominal hive-frame collision", p.getX() > -49.46 / 2 - radius
              && p.getX() < 49.46 / 2 + radius && p.getY() > -38.95 / 2 - radius
              && p.getY() < 38.95 / 2 + radius);
        }
      }
      assertEquals(red.time, blue.time, 1e-6); assertEquals(red.samples.size(), blue.samples.size());
      for (int i = 0; i < red.samples.size(); i++) {
        assertEquals(-red.samples.get(i).getX(), blue.samples.get(i).getX(), 1e-6);
        assertEquals(-red.samples.get(i).getY(), blue.samples.get(i).getY(), 1e-6);
      }
      if (linear == 20) { assertTrue(red.time > 30); }
    }
  }

  @Test public void unlimitedPracticeCompletesBothRoutesAtSlowSpeedBeyondThirtySeconds() {
    for (Alliance a : Alliance.values()) {
      HiveRouteMovementSimulator s = new HiveRouteMovementSimulator(a, 20, 72, true,
          PreloadedHiveAutoConfig.autoBudgetSeconds(), PreloadedHiveAutoConfig.legTimeoutSeconds()).run();
      System.out.println("UNLIMITED PRACTICE " + s.summary(a));
      assertEquals("FULL_ROUTE_PARKED", s.outcome);
      assertEquals(7, s.completedStages);
      assertEquals(16, s.inventory.getTotalFed());
      assertTrue(s.time > 30);
      assertFalse(s.reserveReached); assertFalse(s.movementFault); assertTrue(s.parked);
      assertEquals(a == Alliance.RED ? -61 : 61, s.current.getX(), 1e-6);
      assertEquals(a == Alliance.RED ? 48 : -48, s.current.getY(), 1e-6);
    }
  }

  @Test public void unlimitedPracticeStallWaitsBeyondOldLegTimeoutUntilDriverStop() {
    for (Alliance a : Alliance.values()) {
      HiveRouteMovementSimulator s = new HiveRouteMovementSimulator(a, 0, 360, true,
          PreloadedHiveAutoConfig.autoBudgetSeconds(), PreloadedHiveAutoConfig.legTimeoutSeconds());
      s.stopAtSeconds = 40;
      s.run();
      assertTrue(s.movementFault); assertFalse(s.parked);
      assertEquals("DRIVER_STOP_ABORT", s.outcome);
      assertEquals(40, s.time, 0.03);
    }
  }

  @Test public void individualLegCanExceedThirtySecondsWithoutAbortingRoute() {
    for (Alliance a : Alliance.values()) {
      HiveRouteMovementSimulator s = new HiveRouteMovementSimulator(a, 2, 7.2, true,
          PreloadedHiveAutoConfig.autoBudgetSeconds(), PreloadedHiveAutoConfig.legTimeoutSeconds()).run();
      assertEquals("FULL_ROUTE_PARKED", s.outcome);
      assertTrue(s.time > 200);
      assertEquals(7, s.completedStages); assertTrue(s.parked); assertFalse(s.movementFault);
    }
  }

  @Test public void bothUnlimitedDrivingOnlyRoutesFinishAndParkUnderNominalAssumedSpeed() {
    // Explicit simulator dry mode remains available independently of deployed live settings.
    HiveRouteMovementSimulator red = new HiveRouteMovementSimulator(Alliance.RED, 100, 360, true,
        PreloadedHiveAutoConfig.autoBudgetSeconds(), PreloadedHiveAutoConfig.legTimeoutSeconds()).run();
    HiveRouteMovementSimulator blue = new HiveRouteMovementSimulator(Alliance.BLUE, 100, 360, true,
        PreloadedHiveAutoConfig.autoBudgetSeconds(), PreloadedHiveAutoConfig.legTimeoutSeconds()).run();
    for (HiveRouteMovementSimulator s : new HiveRouteMovementSimulator[] {red, blue}) {
      assertEquals("FULL_ROUTE_PARKED", s.outcome);
      assertEquals(7, s.completedStages);
      assertEquals(16, s.inventory.getTotalFed());
      assertEquals(0, s.confirmedTips);
      assertFalse(s.movementFault);
      assertFalse(s.reserveReached);
    }
    assertEquals(-61, red.current.getX(), 1e-6); assertEquals(48, red.current.getY(), 1e-6);
    assertEquals(61, blue.current.getX(), 1e-6); assertEquals(-48, blue.current.getY(), 1e-6);
    assertEquals(red.time, blue.time, 1e-6);
    assertEquals(red.distance, blue.distance, 1e-6);
    assertEquals(red.samples.size(), blue.samples.size());
    for (int i = 0; i < red.samples.size(); i++) {
      assertEquals(-red.samples.get(i).getX(), blue.samples.get(i).getX(), 1e-6);
      assertEquals(-red.samples.get(i).getY(), blue.samples.get(i).getY(), 1e-6);
    }
  }

  @Test public void slowerDrivingReachesScoringDeadlineAndParksWithoutFinishingAllStages() {
    for (Alliance a : Alliance.values()) {
      HiveRouteMovementSimulator s = simulate(a, 30, 108, true);
      assertTrue(s.reserveReached); assertTrue(s.parked);
      assertTrue(s.completedStages < 7);
      assertEquals("PARKED_AFTER_SCORING_CUTOFF", s.outcome);
    }
  }

  @Test public void stalledMovementAbortsWithoutAttemptingBlindParking() {
    for (Alliance a : Alliance.values()) {
      HiveRouteMovementSimulator s = simulate(a, 0, 360, true);
      assertEquals("LEG_TIMEOUT_ABORT", s.outcome);
      assertTrue(s.movementFault); assertFalse(s.parked);
      assertEquals(0, s.completedStages);
      assertEquals(HiveAutoConfig.LEG_TIMEOUT_SECONDS, s.time, 0.03);
    }
  }

  @Test public void addingIdealShotAndPickupDwellTimingCanInterruptScoringEvenAtNominalSpeed() {
    for (Alliance a : Alliance.values()) {
      HiveRouteMovementSimulator s = simulate(a, 100, 360, false);
      assertTrue(s.reserveReached); assertTrue(s.parked);
      assertTrue(s.completedStages < 7);
      assertEquals("PARKED_AFTER_SCORING_CUTOFF", s.outcome);
    }
  }

  private static HiveRouteMovementSimulator simulate(Alliance a, double linear, double angular, boolean dry) {
    HiveRouteMovementSimulator s = new HiveRouteMovementSimulator(a, linear, angular, dry).run();
    System.out.println(s.summary(a));
    for (String event : s.events) { System.out.println("  " + event); }
    for (Waypoint p : s.samples) {
      assertTrue("Simulated footprint left field", s.field.footprintInsideField(p));
      double extent = 9 * (Math.abs(Math.cos(Math.toRadians(p.getHeadingDegrees())))
          + Math.abs(Math.sin(Math.toRadians(p.getHeadingDegrees()))));
      assertTrue("Simulated footprint crossed alliance half", a == Alliance.RED ? p.getX() + extent <= 0
          : p.getX() - extent >= 0);
      double radius = Math.hypot(9, 9);
      assertFalse("Simulated nominal hive-frame collision", p.getX() > -49.46 / 2 - radius
          && p.getX() < 49.46 / 2 + radius && p.getY() > -38.95 / 2 - radius
          && p.getY() < 38.95 / 2 + radius);
    }
    return s;
  }
}
