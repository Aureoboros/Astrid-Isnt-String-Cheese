package org.firstinspires.ftc.teamcode.navigation;

import org.firstinspires.ftc.teamcode.localization.FieldHeading;
import static org.junit.Assert.*;
import java.util.ArrayList;
import java.util.Arrays;
import java.util.List;
import org.firstinspires.ftc.teamcode.config.PreloadedHiveAutoConfig;
import org.firstinspires.ftc.teamcode.control.PollenBatchInventory;
import org.firstinspires.ftc.teamcode.navigation.BiobuzzFieldMap.Alliance;
import org.firstinspires.ftc.teamcode.navigation.BiobuzzFieldMap.StartLocation;
import org.firstinspires.ftc.teamcode.navigation.HiveAutoRoute.Stage;
import org.junit.Test;

public final class PreloadedHiveAutoRouteTest {
  @Test public void threeBatchesTipWithPreloadsAndFinalOppositeSideRefill() {
    for (Alliance a : Alliance.values()) {
      PreloadedHiveAutoRoute r = new PreloadedHiveAutoRoute(a);
      assertEquals(Arrays.asList(Stage.PRELOAD_SHOT, Stage.GARDEN_PICKUP, Stage.SECOND_INITIAL_SHOT,
          Stage.FLOWER_2_PICKUP, Stage.SECOND_REFILL_SHOT), r.stages());
      assertTrue(r.requiresTip(Stage.PRELOAD_SHOT));
      assertFalse(r.requiresTip(Stage.SECOND_INITIAL_SHOT)); assertTrue(r.requiresTip(Stage.SECOND_REFILL_SHOT));
      assertEquals(r.firstTagMin(), r.tagMin(Stage.PRELOAD_SHOT));
      assertEquals(r.secondTagMin(), r.tagMin(Stage.SECOND_INITIAL_SHOT));
      assertEquals(r.secondTagMin(), r.tagMin(Stage.SECOND_REFILL_SHOT));
      for (Stage[] pair : new Stage[][] {{Stage.SECOND_INITIAL_SHOT,Stage.SECOND_REFILL_SHOT}}) {
        Waypoint first=last(r.approach(pair[0])), second=last(r.approach(pair[1]));
        assertEquals(first.getX(),second.getX(),0); assertEquals(first.getY(),second.getY(),0);
        assertEquals(first.getHeadingDegrees(),second.getHeadingDegrees(),0);
      }
    }
  }

  @Test public void inventoryNeverExceedsFourAndTwoPickupsSupplyTwelveTotalShots() {
    PollenBatchInventory inventory = new PollenBatchInventory();
    int pickups = 0;
    for (Stage stage : new PreloadedHiveAutoRoute(Alliance.RED).stages()) {
      if (stage.isPickup()) {
        assertTrue(inventory.canPickup()); inventory.recordPickup(); pickups++;
      } else {
        assertEquals(4, inventory.getRemaining()); inventory.recordFed(4);
      }
      assertTrue(inventory.getRemaining() >= 0 && inventory.getRemaining() <= 4);
    }
    assertEquals(2, pickups);
    assertEquals(12, inventory.getTotalFed());
    assertEquals(0, inventory.getRemaining());
  }

  @Test public void startsAndEveryBlueWaypointAreRotatedRed() {
    PreloadedHiveAutoRoute red = new PreloadedHiveAutoRoute(Alliance.RED);
    PreloadedHiveAutoRoute blue = new PreloadedHiveAutoRoute(Alliance.BLUE);
    assertEquals(StartLocation.RED_B1_AUDIENCE, red.start());
    assertEquals(StartLocation.BLUE_E6_FAR, blue.start());
    for (Stage stage : red.stages()) {
      List<Waypoint> rp = red.approach(stage), bp = blue.approach(stage);
      assertEquals(rp.size(), bp.size());
      for (int i = 0; i < rp.size(); i++) { compare(rp.get(i), bp.get(i)); }
      if (stage.isPickup()) { compare(red.pickupTarget(stage), blue.pickupTarget(stage)); }
    }
    List<Waypoint> rp = red.parkFrom(last(red.approach(Stage.SECOND_REFILL_SHOT)));
    List<Waypoint> bp = blue.parkFrom(last(blue.approach(Stage.SECOND_REFILL_SHOT)));
    for (int i = 0; i < rp.size(); i++) { compare(rp.get(i), bp.get(i)); }
  }

  @Test public void flowerTwoUsesEightInchCreepAndSharedWallClearance() {
    for (Alliance a : Alliance.values()) {
      PreloadedHiveAutoRoute r = new PreloadedHiveAutoRoute(a);
      for (Stage stage : Arrays.asList(Stage.FLOWER_2_PICKUP)) {
        Waypoint from = last(r.approach(stage)), to = r.pickupTarget(stage);
        double h = Math.toRadians(to.getHeadingDegrees());
        assertEquals(8,
            (to.getX() - from.getX()) * Math.cos(h)
            + (to.getY() - from.getY()) * Math.sin(h), 1e-6);
        Waypoint original = new HiveAutoRoute(a).pickupTarget(stage);
        assertEquals(0,
            (to.getX() - original.getX()) * Math.cos(h)
            + (to.getY() - original.getY()) * Math.sin(h), 1e-6);
        assertEquals(from.getHeadingDegrees(), to.getHeadingDegrees(), 0);
      }
      List<Waypoint> transit = r.approach(Stage.SECOND_INITIAL_SHOT);
      assertEquals(a == Alliance.RED ? -57 : 57, transit.get(0).getX(), 0);
      assertEquals(a == Alliance.RED ? -44 : 44, transit.get(1).getX(), 0);
      assertEquals(transit.get(1).getX(), transit.get(2).getX(), 0);
    }
  }

  @Test public void oppositeSideShotsMatchBumperPoseAndParkCenterIsOnNearSide() {
    for (Alliance a : Alliance.values()) {
      PreloadedHiveAutoRoute r = new PreloadedHiveAutoRoute(a);
      double sign = a == Alliance.RED ? 1 : -1;
      assertEquals(-52.93 * sign, r.pickupTarget(Stage.FLOWER_1_PICKUP).getX(), 1e-6);
      assertEquals(52.93 * sign, r.pickupTarget(Stage.FLOWER_2_PICKUP).getY(), 1e-6);
      for (Stage stage : Arrays.asList(Stage.SECOND_INITIAL_SHOT, Stage.SECOND_REFILL_SHOT)) {
        Waypoint shot = last(r.approach(stage));
        assertEquals(-27 * sign, shot.getX(), 0);
        assertEquals(46 * sign, shot.getY(), 0);
        assertEquals(a == Alliance.RED ? -90 : 90, shot.getHeadingDegrees(), 0);
      }
      Waypoint park = last(r.parkFrom(last(r.approach(Stage.SECOND_REFILL_SHOT))));
      assertEquals(PreloadedHiveAutoConfig.RED_PRIMARY_PARK_NEAR_X * sign, park.getX(), 0);
      assertEquals(PreloadedHiveAutoConfig.RED_PRIMARY_PARK_NEAR_Y * sign, park.getY(), 0);
    }
  }

  @Test public void oneTipAndBackupKeepTheirExistingFarSideParkTarget() {
    for (Alliance a : Alliance.values()) {
      double sign = a == Alliance.RED ? 1 : -1;
      for (HiveAutoRoute route : Arrays.asList(new OneTipAutoRoute(a), new BackupHiveAutoRoute(a))) {
        Waypoint park = last(route.parkFrom(route.firstShootingTarget()));
        assertEquals(PreloadedHiveAutoConfig.RED_PARK_CORNER_X * sign, park.getX(), 0);
        assertEquals(PreloadedHiveAutoConfig.RED_PARK_CORNER_Y * sign, park.getY(), 0);
      }
    }
  }

  @Test public void secondFlowerTurnsDuringLateralApproachBeforeFinalIntakeCreep() {
    for (Alliance a : Alliance.values()) {
      PreloadedHiveAutoRoute r = new PreloadedHiveAutoRoute(a);
      List<Waypoint> approach = r.approach(Stage.FLOWER_2_PICKUP);
      double heading = a == Alliance.RED ? 90 : -90;
      assertEquals(1, approach.size());
      assertTrue(r.turnsBeforeApproach(Stage.FLOWER_2_PICKUP));
      assertEquals(heading, approach.get(0).getHeadingDegrees(), 0);
      assertEquals(heading, last(approach).getHeadingDegrees(), 0);
      assertEquals(heading, r.pickupTarget(Stage.FLOWER_2_PICKUP).getHeadingDegrees(), 0);
    }
  }

  @Test public void finalShotMovesDirectlyFromFlowerTwoToShootingPose() {
    for (Alliance a : Alliance.values()) {
      PreloadedHiveAutoRoute r = new PreloadedHiveAutoRoute(a);
      List<Waypoint> approach = r.approach(Stage.SECOND_REFILL_SHOT);
      assertEquals(1, approach.size());
      assertTrue(r.turnsBeforeApproach(Stage.SECOND_REFILL_SHOT));
      assertFalse(r.turnsBeforeApproach(Stage.SECOND_INITIAL_SHOT));
      Waypoint shot = approach.get(0);
      assertEquals(r.secondShootingTarget().getX(), shot.getX(), 0);
      assertEquals(r.secondShootingTarget().getY(), shot.getY(), 0);
      assertEquals(r.secondShootingTarget().getHeadingDegrees(), shot.getHeadingDegrees(), 0);
    }
  }

  @Test public void completeRouteFitsFieldOwnHalfAndAvoidsNominalHiveFrame() {
    BiobuzzFieldMap field = new BiobuzzFieldMap(18, 18);
    double radius = Math.hypot(9, 9);
    for (Alliance a : Alliance.values()) {
      PreloadedHiveAutoRoute r = new PreloadedHiveAutoRoute(a);
      Waypoint previous = field.startPose(r.start());
      List<Waypoint> points = new ArrayList<>();
      for (Stage stage : r.stages()) {
        points.addAll(r.approach(stage));
        if (stage.isPickup()) { points.add(r.pickupTarget(stage)); }
      }
      points.addAll(r.parkFrom(last(points)));
      for (Waypoint next : points) {
        for (int sample = 0; sample <= 100; sample++) {
          double t = sample / 100.0;
          double x = previous.getX() + t * (next.getX() - previous.getX());
          double y = previous.getY() + t * (next.getY() - previous.getY());
          double h = previous.getHeadingDegrees() + t * (next.getHeadingDegrees() - previous.getHeadingDegrees());
          assertTrue(field.footprintInsideField(new Waypoint(x, y, h)));
          double extent = 9 * (Math.abs(Math.cos(Math.toRadians(h))) + Math.abs(Math.sin(Math.toRadians(h))));
          assertTrue(a == Alliance.RED ? x + extent <= 0 : x - extent >= 0);
          assertFalse("Nominal hive frame collision", x > -49.46 / 2 - radius
              && x < 49.46 / 2 + radius && y > -38.95 / 2 - radius && y < 38.95 / 2 + radius);
        }
        previous = next;
      }
      Waypoint park = last(points);
      assertTrue(a == Alliance.RED ? park.getX() - 9 < -61 : park.getX() + 9 > 61);
    }
  }

  @Test public void gardenAdvancesThreeInchesWithEightInchCreepAndRetreatsBeforeTurning() {
    for (Alliance a : Alliance.values()) {
      PreloadedHiveAutoRoute r=new PreloadedHiveAutoRoute(a);
      Waypoint from=last(r.approach(Stage.GARDEN_PICKUP)), to=r.pickupTarget(Stage.GARDEN_PICKUP);
      double h=Math.toRadians(to.getHeadingDegrees());
      assertEquals(8,(to.getX()-from.getX())*Math.cos(h)+(to.getY()-from.getY())*Math.sin(h),1e-9);
      Waypoint original = new HiveAutoRoute(a).pickupTarget(Stage.GARDEN_PICKUP);
      assertEquals(0, (original.getX()-to.getX())*Math.cos(h)
          + (original.getY()-to.getY())*Math.sin(h), 1e-9);
      assertEquals(a == Alliance.RED ? -57 : 57, to.getX(), 1e-9);
      assertEquals(a == Alliance.RED ? -60 : 60, to.getY(), 1e-9);
      Waypoint retreat=r.approach(Stage.SECOND_INITIAL_SHOT).get(0);
      assertEquals(from.getX(),retreat.getX(),0); assertEquals(from.getY(),retreat.getY(),0);
      assertEquals(to.getHeadingDegrees(),retreat.getHeadingDegrees(),0);
    }
  }

  @Test public void gardenTransitSeparatesHalfTurnsFromStrafingForBothAlliances() {
    for (Alliance a : Alliance.values()) {
      PreloadedHiveAutoRoute r = new PreloadedHiveAutoRoute(a);
      Waypoint shot = last(r.approach(Stage.PRELOAD_SHOT));
      List<Waypoint> approach = r.approach(Stage.GARDEN_PICKUP);
      Waypoint strafe = approach.get(0), turn = approach.get(1);
      assertEquals(shot.getHeadingDegrees(), strafe.getHeadingDegrees(), 0);
      assertEquals(shot.getY(), strafe.getY(), 0);
      assertEquals(17, Math.abs(strafe.getX() - shot.getX()), 1e-9);
      assertEquals(strafe.getX(), turn.getX(), 0);
      assertEquals(strafe.getY(), turn.getY(), 0);
      assertEquals(180, Math.abs(turn.getHeadingDegrees() - strafe.getHeadingDegrees()), 0);
      assertEquals(turn.getHeadingDegrees(), last(approach).getHeadingDegrees(), 0);
      Waypoint beforeGardenStrafe = approach.get(approach.size() - 2);
      assertEquals(13, Math.abs(last(approach).getX() - beforeGardenStrafe.getX()), 1e-9);
      assertEquals(beforeGardenStrafe.getY(), last(approach).getY(), 0);

      List<Waypoint> back = r.approach(Stage.SECOND_INITIAL_SHOT);
      assertEquals(back.get(0).getHeadingDegrees(), back.get(1).getHeadingDegrees(), 0);
      assertEquals(back.get(1).getX(), back.get(2).getX(), 0);
      assertEquals(back.get(1).getHeadingDegrees(), back.get(2).getHeadingDegrees(), 0);
    }
  }

  private static Waypoint last(List<Waypoint> points) { return points.get(points.size() - 1); }
  private static void compare(Waypoint red, Waypoint blue) {
    assertEquals(-red.getX(), blue.getX(), 1e-6);
    assertEquals(-red.getY(), blue.getY(), 1e-6);
    assertEquals(FieldHeading.degrees(red.getHeadingDegrees() + 180), blue.getHeadingDegrees(), 1e-6);
  }
}
