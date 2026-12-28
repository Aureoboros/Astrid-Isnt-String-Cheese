package org.firstinspires.ftc.teamcode.opmodes;

import static org.junit.Assert.*;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.Disabled;
import org.junit.Test;
import org.firstinspires.ftc.teamcode.navigation.BiobuzzFieldMap;
import org.firstinspires.ftc.teamcode.navigation.BiobuzzFieldMap.Alliance;

public final class Preloaded3tipHiveAutoStartTest {
  @Test public void bothEntriesAreEnabledLiveAndUseLockedAllianceAndPlayConfirmation() {
    assertEquals("BIOBUZZ: Blue 3 Tips + Park", BluePreloaded3tipHiveAuto.class.getAnnotation(Autonomous.class).name());
    assertEquals("BIOBUZZ: Red 3 Tips + Park", RedPreloaded3tipHiveAuto.class.getAnnotation(Autonomous.class).name());
    assertNull(BluePreloaded3tipHiveAuto.class.getAnnotation(Disabled.class));
    assertNull(RedPreloaded3tipHiveAuto.class.getAnnotation(Disabled.class));
    assertEquals(Alliance.BLUE, new BluePreloaded3tipHiveAuto().initialAlliance());
    assertEquals(Alliance.RED, new RedPreloaded3tipHiveAuto().initialAlliance());
    for (Preloaded3tipHiveAuto auto : new Preloaded3tipHiveAuto[] {
        new BluePreloaded3tipHiveAuto(), new RedPreloaded3tipHiveAuto()}) {
      assertTrue(auto.canRunRoute()); assertTrue(auto.mechanismsEnabled());
      assertTrue(auto.usesSingleShooter()); assertTrue(auto.usesGateFeeder()); assertTrue(auto.stowsFlowerServo());
      assertFalse(auto.allowAllianceSelection()); assertFalse(auto.requiresPlacementConfirmation());
      assertTrue(auto.skipStalledSteps()); assertTrue(auto.continueAfterStageErrors());
      assertEquals(9, auto.createRoute(auto.initialAlliance()).stages().size());
      assertEquals(auto.initialAlliance() == Alliance.RED ? -33 : 33,
          auto.createRoute(auto.initialAlliance()).startingPose(new BiobuzzFieldMap(18, 18)).getX(), 0);
    }
  }
}
