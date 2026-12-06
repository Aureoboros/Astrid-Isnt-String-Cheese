package org.firstinspires.ftc.teamcode.opmodes;

import static org.junit.Assert.*;
import org.junit.Test;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.Disabled;
import org.firstinspires.ftc.teamcode.navigation.BiobuzzFieldMap.Alliance;

public final class OneTipAutoStartTest {
  @Test public void bothDriverStationEntriesAreEnabledLiveLockedAndUsePlayConfirmation() {
    assertEquals("1TipR", OneTipRedAuto.class.getAnnotation(Autonomous.class).name());
    assertEquals("1TipB", OneTipBlueAuto.class.getAnnotation(Autonomous.class).name());
    assertNull(OneTipRedAuto.class.getAnnotation(Disabled.class)); assertNull(OneTipBlueAuto.class.getAnnotation(Disabled.class));
    assertEquals(Alliance.RED, new OneTipRedAuto().initialAlliance());
    assertEquals(Alliance.BLUE, new OneTipBlueAuto().initialAlliance());
    for (OneTipAutoBase auto : new OneTipAutoBase[] {new OneTipRedAuto(), new OneTipBlueAuto()}) {
      assertFalse(auto.allowAllianceSelection()); assertFalse(auto.requiresPlacementConfirmation());
      assertTrue(auto.canRunRoute()); assertTrue(auto.mechanismsEnabled());
      assertTrue(auto.usesSingleShooter()); assertTrue(auto.usesGateFeeder()); assertTrue(auto.stowsFlowerServo());
      assertTrue(auto.continueAfterStageErrors()); assertTrue(auto.skipStalledSteps());
      assertEquals(5, auto.createRoute(auto.initialAlliance()).continuousFeedSeconds(), 0);
    }
  }
}
