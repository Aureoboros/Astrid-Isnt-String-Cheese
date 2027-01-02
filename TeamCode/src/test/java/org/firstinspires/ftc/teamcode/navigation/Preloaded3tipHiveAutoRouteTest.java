package org.firstinspires.ftc.teamcode.navigation;

import static org.junit.Assert.*;
import java.util.Arrays;
import java.util.List;
import org.junit.Test;
import org.firstinspires.ftc.teamcode.config.Preloaded3tipHiveAutoConfig;
import org.firstinspires.ftc.teamcode.config.PreloadedHiveAutoConfig;
import org.firstinspires.ftc.teamcode.config.RobotConfig;
import org.firstinspires.ftc.teamcode.navigation.BiobuzzFieldMap.Alliance;
import org.firstinspires.ftc.teamcode.navigation.HiveAutoRoute.Stage;

public final class Preloaded3tipHiveAutoRouteTest {
  private static final List<Stage> ORDER = Arrays.asList(Stage.PRELOAD_SHOT, Stage.GARDEN_PICKUP,
      Stage.SECOND_INITIAL_SHOT, Stage.FLOWER_2_PICKUP, Stage.SECOND_REFILL_SHOT,
      Stage.FIELD_PICKUP, Stage.FIRST_REFILL_SHOT, Stage.FLOWER_1_PICKUP, Stage.FIRST_FLOWER_REFILL_SHOT);

  @Test public void sequenceHasFiveShotsFourPickupsAndThreeTipAttemptsOnCorrectSides() {
    for (Alliance alliance : Alliance.values()) {
      Preloaded3tipHiveAutoRoute route = new Preloaded3tipHiveAutoRoute(alliance);
      assertEquals(ORDER, route.stages());
      assertEquals(PreloadedHiveAutoConfig.CONTINUOUS_SHOOT_FEED_SECONDS,
          route.continuousFeedSeconds(), 0);
      int shots = 0, pickups = 0, tips = 0, newCycles = 0;
      for (Stage stage : route.stages()) {
        if (stage.isPickup()) { pickups++; continue; }
        shots++;
        boolean secondSide = stage == Stage.SECOND_INITIAL_SHOT || stage == Stage.SECOND_REFILL_SHOT;
        Waypoint expected = secondSide ? route.secondShootingTarget() : route.firstShootingTarget();
        List<Waypoint> approach = route.approach(stage);
        assertPose(expected, approach.get(approach.size() - 1));
        assertEquals(secondSide ? route.secondTagMin() : route.firstTagMin(), route.tagMin(stage));
        if (route.requiresTip(stage)) { tips++; }
        if (route.startsNewTipCycle(stage)) { newCycles++; assertEquals(Stage.FIRST_REFILL_SHOT, stage); }
      }
      assertEquals(5, shots); assertEquals(4, pickups); assertEquals(3, tips); assertEquals(1, newCycles);
      assertFalse(new PreloadedHiveAutoRoute(alliance).startsNewTipCycle(Stage.FIRST_REFILL_SHOT));
      assertFalse(new OneTipAutoRoute(alliance).startsNewTipCycle(Stage.FIRST_REFILL_SHOT));
    }
  }

  @Test public void allWaypointsAndFieldPickupAreMirroredWithSharedStartAndParkGeometry() {
    BiobuzzFieldMap field = new BiobuzzFieldMap(18, 18);
    Preloaded3tipHiveAutoRoute red = new Preloaded3tipHiveAutoRoute(Alliance.RED);
    Preloaded3tipHiveAutoRoute blue = new Preloaded3tipHiveAutoRoute(Alliance.BLUE);
    assertMirrored(red.startingPose(field), blue.startingPose(field));
    assertEquals(-33, red.startingPose(field).getX(), 0);
    for (Stage stage : ORDER) {
      List<Waypoint> r = red.approach(stage), b = blue.approach(stage);
      assertEquals(r.size(), b.size());
      for (int i = 0; i < r.size(); i++) { assertMirrored(r.get(i), b.get(i)); }
      if (stage.isPickup()) { assertMirrored(red.pickupTarget(stage), blue.pickupTarget(stage)); }
    }
    Waypoint pickup = red.pickupTarget(Stage.FIELD_PICKUP);
    assertEquals(-60, pickup.getX(), 0); assertEquals(0, pickup.getY(), 0); assertEquals(180, pickup.getHeadingDegrees(), 0);
    assertEquals(Preloaded3tipHiveAutoConfig.FIELD_PICKUP_WALL_CLEARANCE_INCHES,
        BiobuzzFieldMap.HALF_FIELD_INCHES - Math.abs(pickup.getX())
            - RobotConfig.Autonomous.START_LENGTH_INCHES / 2, 0);
    List<Waypoint> fieldApproach = red.approach(Stage.FIELD_PICKUP);
    Waypoint pickupStart = fieldApproach.get(fieldApproach.size() - 1);
    assertEquals(-44, pickupStart.getX(), 0); assertEquals(0, pickupStart.getY(), 0);
    assertEquals(16, Math.hypot(pickup.getX() - pickupStart.getX(),
        pickup.getY() - pickupStart.getY()), 0);
    assertTrue(field.footprintInsideField(pickup));
    assertFalse(org.firstinspires.ftc.teamcode.subsystems.FlowerServoSubsystem.isFlowerPickup(Stage.FIELD_PICKUP));
    PreloadedHiveAutoRoute original = new PreloadedHiveAutoRoute(Alliance.RED);
    assertEquals(5, original.stages().size());
    List<Waypoint> parking = red.parkFrom(red.firstShootingTarget());
    assertPose(original.parkFrom(red.firstShootingTarget()).get(2), parking.get(2));
  }

  @Test public void secondHiveRefillMovesDirectlyFromFlowerTwoToShootingPose() {
    for (Alliance alliance : Alliance.values()) {
      Preloaded3tipHiveAutoRoute route = new Preloaded3tipHiveAutoRoute(alliance);
      List<Waypoint> approach = route.approach(Stage.SECOND_REFILL_SHOT);
      assertEquals(1, approach.size());
      assertTrue(route.turnsBeforeApproach(Stage.SECOND_REFILL_SHOT));
      assertPose(route.secondShootingTarget(), approach.get(0));
    }
  }

  @Test public void flowerRoutesOmitSubInchAlignmentSegments() {
    for (Alliance alliance : Alliance.values()) {
      Preloaded3tipHiveAutoRoute route = new Preloaded3tipHiveAutoRoute(alliance);
      assertEquals(1, route.approach(Stage.FLOWER_2_PICKUP).size());
      assertTrue(route.turnsBeforeApproach(Stage.FLOWER_2_PICKUP));
      assertEquals(2, route.approach(Stage.FLOWER_1_PICKUP).size());
      assertTrue(route.turnsBeforeApproach(Stage.FLOWER_1_PICKUP));
      assertEquals(4, route.approach(Stage.FIRST_FLOWER_REFILL_SHOT).size());
      for (Stage stage : Arrays.asList(Stage.FLOWER_1_PICKUP, Stage.FIRST_FLOWER_REFILL_SHOT)) {
        List<Waypoint> points = route.approach(stage);
        for (int i = 1; i < points.size(); i++) {
          double distance = Math.hypot(points.get(i).getX() - points.get(i - 1).getX(),
              points.get(i).getY() - points.get(i - 1).getY());
          assertTrue("Unexpected sub-inch translation in " + stage, distance == 0 || distance >= 1);
        }
      }
    }
  }

  @Test public void bothFlowersTurnOnceEndAtOneCreepStartThenPickupStraightEightInches() {
    for (Alliance alliance : Alliance.values()) {
      Preloaded3tipHiveAutoRoute route = new Preloaded3tipHiveAutoRoute(alliance);
      for (Stage stage : Arrays.asList(Stage.FLOWER_2_PICKUP, Stage.FLOWER_1_PICKUP)) {
        List<Waypoint> approach = route.approach(stage);
        assertEquals(stage == Stage.FLOWER_2_PICKUP ? 1 : 2, approach.size());
        assertTrue(route.turnsBeforeApproach(stage));
        Waypoint creepStart = approach.get(approach.size() - 1), target = route.pickupTarget(stage);
        assertEquals(target.getHeadingDegrees(), creepStart.getHeadingDegrees(), 0);
        double h = Math.toRadians(target.getHeadingDegrees());
        double forward = (target.getX() - creepStart.getX()) * Math.cos(h)
            + (target.getY() - creepStart.getY()) * Math.sin(h);
        double lateral = -(target.getX() - creepStart.getX()) * Math.sin(h)
            + (target.getY() - creepStart.getY()) * Math.cos(h);
        assertEquals(8, forward, 1e-6); assertEquals(0, lateral, 1e-6);
      }
      List<Waypoint> flowerOne = route.approach(Stage.FLOWER_1_PICKUP);
      assertEquals(flowerOne.get(0).getX(), flowerOne.get(1).getX(), 0);
      assertEquals(route.firstShootingTarget().getY(), flowerOne.get(0).getY(), 0);
    }
  }

  @Test public void redAndBlueLiveSimulationsCompleteFiveFeedsAndParkAtBothSpeeds() {
    for (Alliance alliance : Alliance.values()) {
      for (double speed : new double[] {100, 20}) {
        HiveRouteMovementSimulator sim = simulation(alliance, speed).run();
        assertTrue(sim.parked); assertFalse(sim.movementFault);
        assertEquals(9, sim.completedStages); assertEquals(5, sim.shootingAttempts);
        assertEquals(5, sim.completedShootingPhases); assertTrue(sim.inventoryUnknown);
        assertEquals(0, sim.confirmedTips); // Kinematics and timed feed do not prove a physical tip.
        assertEquals(alliance == Alliance.RED ? -61 : 61, sim.current.getX(), 0);
        assertEquals(alliance == Alliance.RED ? 24 : -24, sim.current.getY(), 0);
        for (HiveRouteMovementSimulator.StageTiming timing : sim.stageTimings) {
          if (!timing.stage.isPickup()) {
            double dwell = timing.completed - timing.approachEnded;
            assertTrue(dwell >= sim.route.continuousFeedSeconds());
            assertTrue(dwell < sim.route.continuousFeedSeconds() + .5);
          }
          if (timing.stage == Stage.GARDEN_PICKUP) {
            assertEquals(2, timing.completed - timing.approachEnded, .021);
          }
        }
        assertClear(sim);
        System.out.println(sim.summary(alliance));
      }
    }
  }

  @Test public void eachFailedStageStillAttemptsEveryLaterStageAndParksOnBothAlliances() {
    for (Alliance alliance : Alliance.values()) {
      for (Stage failed : ORDER) {
        HiveRouteMovementSimulator sim = simulation(alliance, 20);
        if (failed.isPickup()) { sim.stalledMovementStages.add(failed); }
        else { sim.stalledShotStages.add(failed); }
        sim.run();
        assertTrue(sim.parked); assertFalse(sim.movementFault);
        assertEquals(9, sim.attemptedStages); assertEquals(1, sim.skippedStages);
        assertEquals(failed.isPickup() ? 5 : 4, sim.completedShootingPhases);
        assertClear(sim);
      }
    }
  }

  @Test public void allFailedShotsStillAttemptFourPickupsAndParking() {
    for (Alliance alliance : Alliance.values()) {
      HiveRouteMovementSimulator sim = simulation(alliance, 20);
      for (Stage stage : ORDER) { if (!stage.isPickup()) { sim.stalledShotStages.add(stage); } }
      sim.run();
      assertEquals(9, sim.attemptedStages); assertEquals(5, sim.skippedStages);
      assertEquals(5, sim.shootingAttempts); assertEquals(0, sim.completedShootingPhases);
      assertTrue(sim.parked); assertFalse(sim.movementFault); assertClear(sim);
    }
  }

  private HiveRouteMovementSimulator simulation(Alliance alliance, double speed) {
    return new HiveRouteMovementSimulator(new Preloaded3tipHiveAutoRoute(alliance), speed, speed * 3.6,
        false, PreloadedHiveAutoConfig.autoBudgetSeconds(), PreloadedHiveAutoConfig.legTimeoutSeconds());
  }
  private void assertClear(HiveRouteMovementSimulator sim) {
    double radius = Math.hypot(9, 9);
    for (Waypoint sample : sim.samples) {
      assertTrue("Robot footprint leaves field", sim.field.footprintInsideField(sample));
      assertFalse(String.format(java.util.Locale.US,
          "Route crosses nominal hive frame at (%.2f, %.2f, %.1f deg)",
          sample.getX(), sample.getY(), sample.getHeadingDegrees()),
          Math.abs(sample.getX()) < 49.46 / 2 + radius
              && Math.abs(sample.getY()) < 38.95 / 2 + radius);
    }
  }
  private void assertPose(Waypoint expected, Waypoint actual) {
    assertEquals(expected.getX(), actual.getX(), 1e-9); assertEquals(expected.getY(), actual.getY(), 1e-9);
    assertEquals(1, Math.cos(Math.toRadians(expected.getHeadingDegrees() - actual.getHeadingDegrees())), 1e-9);
  }
  private void assertMirrored(Waypoint red, Waypoint blue) {
    assertEquals(-red.getX(), blue.getX(), 1e-9); assertEquals(-red.getY(), blue.getY(), 1e-9);
    assertEquals(-1, Math.cos(Math.toRadians(red.getHeadingDegrees() - blue.getHeadingDegrees())), 1e-9);
  }
}
