package org.firstinspires.ftc.teamcode.opmodes;

import static org.junit.Assert.*;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.Disabled;
import org.junit.Test;
import org.firstinspires.ftc.teamcode.navigation.BiobuzzFieldMap;
import org.firstinspires.ftc.teamcode.navigation.BiobuzzFieldMap.Alliance;

public final class NineRedAutoStartTest {
  @Test public void enabledRedEntryUsesPlayConfirmationDriveOnlyAndStowsFlowerServo() {
    NineRedAuto auto = new NineRedAuto();
    assertEquals("9R", NineRedAuto.class.getAnnotation(Autonomous.class).name());
    assertNull(NineRedAuto.class.getAnnotation(Disabled.class));
    assertEquals(Alliance.RED, auto.initialAlliance());
    assertFalse(auto.allowAllianceSelection()); assertFalse(auto.requiresPlacementConfirmation());
    assertTrue(auto.canRunRoute()); assertFalse(auto.mechanismsEnabled());
    assertFalse(auto.usesGateFeeder()); assertTrue(auto.stowsFlowerServo());
    assertEquals(1, auto.positionToleranceInches(), 0);
    assertTrue(auto.brakeAfterMovement());
    assertFalse(new OneTipRedAuto().brakeAfterMovement());
    assertEquals(-57, auto.createRoute(Alliance.RED).startingPose(new BiobuzzFieldMap(18, 18)).getX(), 0);
  }
}
