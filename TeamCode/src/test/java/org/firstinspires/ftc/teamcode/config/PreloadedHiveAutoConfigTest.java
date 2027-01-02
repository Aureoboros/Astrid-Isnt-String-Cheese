package org.firstinspires.ftc.teamcode.config;

import static org.junit.Assert.*;
import org.junit.Test;

public final class PreloadedHiveAutoConfigTest {
  @Test public void redBlueLiveModeEnablesMechanismsAndRetainsUntimedTraversal() {
    assertTrue(PreloadedHiveAutoConfig.ROUTE_VERIFIED);
    assertTrue(PreloadedHiveAutoConfig.canRun());
    assertFalse(PreloadedHiveAutoConfig.DRY_RUN);
    assertTrue(PreloadedHiveAutoConfig.MECHANISMS_ENABLED);
    assertEquals(.70, HiveAutoConfig.MAX_DRIVE_POWER, 0);
    assertEquals(.15, HiveAutoConfig.PICKUP_DRIVE_POWER, 0);
    assertEquals(.35, PreloadedHiveAutoConfig.FLOWER_PICKUP_DRIVE_POWER, 0);
    assertEquals(80, PreloadedHiveAutoConfig.GATE_RPM, 0);
    assertTrue(PreloadedHiveAutoConfig.GATE_REVERSED);
    org.firstinspires.ftc.teamcode.control.TeleTourneyMechanismControls tele =
        new org.firstinspires.ftc.teamcode.control.TeleTourneyMechanismControls();
    assertEquals(tele.getGateRpm(), PreloadedHiveAutoConfig.GATE_RPM, 0);
    assertEquals(tele.isGateReversed(), PreloadedHiveAutoConfig.GATE_REVERSED);
    assertEquals(Double.POSITIVE_INFINITY, PreloadedHiveAutoConfig.autoBudgetSeconds(), 0);
    assertEquals(Double.POSITIVE_INFINITY, PreloadedHiveAutoConfig.legTimeoutSeconds(), 0);
  }

  @Test public void sharesTournament3200RpmAndShootOneDirection() {
    assertEquals(3200, PreloadedHiveAutoConfig.SHOOT_RPM, 0);
    assertEquals(RobotConfig.TeleTourney.SHOOTER_INITIAL_RPM, PreloadedHiveAutoConfig.SHOOT_RPM, 0);
    assertEquals(3200, RobotConfig.TeleTourney.SHOOTER_INITIAL_RPM, 0);
    assertTrue(PreloadedHiveAutoConfig.SHOOT_REVERSED);
  }

  @Test public void installedEightContactPickerStopsAfterFourApproaches() {
    assertEquals(4, PreloadedHiveAutoConfig.FLOWER_PICKUP_APPROACHES);
    assertEquals(8, PreloadedHiveAutoConfig.FLOWER_PICKER_APPROACHES_PER_REVOLUTION, 0);
    org.firstinspires.ftc.teamcode.control.FlowerPickupCycle cycle =
        new org.firstinspires.ftc.teamcode.control.FlowerPickupCycle(100,
            RobotConfig.IntakeMotor.TICKS_PER_REVOLUTION,
            PreloadedHiveAutoConfig.FLOWER_PICKUP_APPROACHES,
            PreloadedHiveAutoConfig.FLOWER_PICKER_APPROACHES_PER_REVOLUTION, 0, 2);
    // Half of the 384.5-tick output revolution produces exactly four approaches.
    assertFalse(cycle.complete(100 + 192));
    assertTrue(cycle.complete(100 + 193));
  }
}
