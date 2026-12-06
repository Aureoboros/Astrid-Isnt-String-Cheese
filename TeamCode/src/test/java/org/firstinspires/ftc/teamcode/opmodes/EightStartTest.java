package org.firstinspires.ftc.teamcode.opmodes;

import static org.junit.Assert.*;
import org.junit.Test;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import org.firstinspires.ftc.teamcode.navigation.BiobuzzFieldMap.Alliance;

public final class EightStartTest {
  @Test public void driverStationEightIsEnabledParkOnlyWithPlayConfirmationAndNoMechanismDependencies() {
    Eight auto = new Eight();
    assertEquals("8", Eight.class.getAnnotation(Autonomous.class).name());
    assertNotEquals("8", FortyEight.class.getAnnotation(Autonomous.class).name());
    assertNotEquals("8", EightJustEight.class.getAnnotation(Autonomous.class).name());
    assertTrue(auto.allowAllianceSelection());
    assertFalse(auto.requiresPlacementConfirmation());
    assertTrue(auto.canRunRoute());
    assertFalse(auto.mechanismsEnabled());
    assertFalse(auto.usesGateFeeder());
    for (Alliance alliance : Alliance.values()) { assertTrue(auto.createRoute(alliance).stages().isEmpty()); }
  }
}
