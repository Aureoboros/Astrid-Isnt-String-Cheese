package org.firstinspires.ftc.teamcode.navigation;

import static org.junit.Assert.*;
import java.util.Arrays;
import org.junit.Test;
import org.firstinspires.ftc.teamcode.control.PollenBatchInventory;
import org.firstinspires.ftc.teamcode.config.PreloadedHiveAutoConfig;
import org.firstinspires.ftc.teamcode.navigation.BiobuzzFieldMap.Alliance;
import org.firstinspires.ftc.teamcode.navigation.HiveAutoRoute.Stage;

public final class BackupHiveAutoRouteTest {
  @Test public void threeFourNectarBatchesGoToSameHiveWithOnlyGardenAndFlowerOnePickups() {
    for (Alliance a : Alliance.values()) {
      BackupHiveAutoRoute route=new BackupHiveAutoRoute(a);
      assertEquals(Arrays.asList(Stage.PRELOAD_SHOT,Stage.GARDEN_PICKUP,Stage.FIRST_REFILL_SHOT,
          Stage.FLOWER_1_PICKUP,Stage.FIRST_FLOWER_REFILL_SHOT),route.stages());
      PollenBatchInventory inventory=new PollenBatchInventory();
      int pickups=0;
      Waypoint first=last(route.approach(Stage.PRELOAD_SHOT));
      for (Stage stage : route.stages()) {
        if (stage.isPickup()) { inventory.recordPickup(); pickups++; }
        else {
          Waypoint shot=last(route.approach(stage));
          assertEquals(first.getX(),shot.getX(),0); assertEquals(first.getY(),shot.getY(),0);
          assertEquals(first.getHeadingDegrees(),shot.getHeadingDegrees(),0);
          assertEquals(route.firstTagMin(),route.tagMin(stage));
          assertFalse(route.requiresTip(stage)); assertFalse(route.requiresHighTagForShot(stage));
          inventory.recordFed(4);
        }
      }
      assertEquals(2,pickups); assertEquals(12,inventory.getTotalFed()); assertEquals(0,inventory.getRemaining());
      assertEquals(a==Alliance.BLUE?57:-57,route.pickupTarget(Stage.GARDEN_PICKUP).getX(),1e-9);
      assertEquals(a==Alliance.BLUE?60:-60,route.pickupTarget(Stage.GARDEN_PICKUP).getY(),1e-9);
      assertEquals(a==Alliance.BLUE?52.93:-52.93,route.pickupTarget(Stage.FLOWER_1_PICKUP).getX(),1e-9);
    }
  }

  @Test public void fullBlueAndRedBackupSimulationsParkAtNominalAndSlowSpeedsInDryAndLiveModes() {
    for (double speed : new double[] {100,20}) {
      for (boolean dry : new boolean[] {true,false}) {
        HiveRouteMovementSimulator red=simulate(Alliance.RED,speed,dry);
        HiveRouteMovementSimulator blue=simulate(Alliance.BLUE,speed,dry);
        for (HiveRouteMovementSimulator sim : new HiveRouteMovementSimulator[] {red,blue}) {
          System.out.println("BACKUP full-power " + speed + " in/s: " + sim.summary(sim == blue ? Alliance.BLUE : Alliance.RED));
          sim.printPickupTimings();
          assertEquals("FULL_ROUTE_PARKED",sim.outcome); assertEquals(5,sim.completedStages);
          assertEquals(dry ? 12 : 0,sim.inventory.getTotalFed()); assertEquals(0,sim.confirmedTips);
          if (!dry) { assertEquals(3,sim.completedShootingPhases); assertTrue(sim.inventoryUnknown); }
          assertTrue(sim.parked); assertFalse(sim.movementFault); assertFalse(sim.reserveReached);
          assertEquals(sim==blue?61:-61,sim.current.getX(),1e-9);
          assertEquals(sim==blue?-48:48,sim.current.getY(),1e-9);
          for (Waypoint p : sim.samples) {
            assertTrue(sim.field.footprintInsideField(p));
            double extent=9*(Math.abs(Math.cos(Math.toRadians(p.getHeadingDegrees())))
                +Math.abs(Math.sin(Math.toRadians(p.getHeadingDegrees()))));
            assertTrue(sim==blue?p.getX()-extent>=0:p.getX()+extent<=0);
            double radius=Math.hypot(9,9);
            assertFalse("Nominal hive-frame collision",p.getX()>-49.46/2-radius
                &&p.getX()<49.46/2+radius&&p.getY()>-38.95/2-radius&&p.getY()<38.95/2+radius);
          }
        }
        assertEquals(red.time,blue.time,1e-6); assertEquals(red.distance,blue.distance,1e-6);
        assertEquals(red.samples.size(),blue.samples.size());
        for (int i=0;i<red.samples.size();i++) {
          assertEquals(-red.samples.get(i).getX(),blue.samples.get(i).getX(),1e-6);
          assertEquals(-red.samples.get(i).getY(),blue.samples.get(i).getY(),1e-6);
        }
      }
    }
  }

  private static HiveRouteMovementSimulator simulate(Alliance a,double speed,boolean dry) {
    return new HiveRouteMovementSimulator(new BackupHiveAutoRoute(a),speed,speed*3.6,dry,
        PreloadedHiveAutoConfig.autoBudgetSeconds(),PreloadedHiveAutoConfig.legTimeoutSeconds()).run();
  }
  private static Waypoint last(java.util.List<Waypoint> points) { return points.get(points.size()-1); }
}
