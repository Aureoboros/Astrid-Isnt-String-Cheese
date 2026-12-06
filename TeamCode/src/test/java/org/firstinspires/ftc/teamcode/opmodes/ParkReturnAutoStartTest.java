package org.firstinspires.ftc.teamcode.opmodes;

import static org.junit.Assert.*;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.Disabled;
import org.junit.Test;
import org.firstinspires.ftc.teamcode.navigation.BiobuzzFieldMap.Alliance;

public final class ParkReturnAutoStartTest {
  @Test public void enabledEntriesLockAllianceAndStowOnlyFlowerServoWithPlayConfirmation() {
    assertEquals("ParkB", ParkB.class.getAnnotation(Autonomous.class).name());
    assertEquals("ParkR", ParkR.class.getAnnotation(Autonomous.class).name());
    assertNull(ParkB.class.getAnnotation(Disabled.class)); assertNull(ParkR.class.getAnnotation(Disabled.class));
    assertEquals(Alliance.BLUE, new ParkB().initialAlliance());
    assertEquals(Alliance.RED, new ParkR().initialAlliance());
    for (ParkReturnAutoBase auto : new ParkReturnAutoBase[] {new ParkB(), new ParkR()}) {
      assertFalse(auto.allowAllianceSelection()); assertFalse(auto.requiresPlacementConfirmation());
      assertTrue(auto.canRunRoute()); assertFalse(auto.mechanismsEnabled());
      assertFalse(auto.usesGateFeeder()); assertTrue(auto.stowsFlowerServo());
      assertTrue(auto.createRoute(auto.initialAlliance()).stages().isEmpty());
      assertEquals(1, auto.positionToleranceInches(), 0);
    }
  }
}
