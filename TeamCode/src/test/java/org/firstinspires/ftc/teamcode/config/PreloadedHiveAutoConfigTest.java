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
    assertEquals(60, PreloadedHiveAutoConfig.GATE_RPM, 0);
    assertFalse(PreloadedHiveAutoConfig.GATE_REVERSED);
    assertEquals(Double.POSITIVE_INFINITY, PreloadedHiveAutoConfig.autoBudgetSeconds(), 0);
    assertEquals(Double.POSITIVE_INFINITY, PreloadedHiveAutoConfig.legTimeoutSeconds(), 0);
  }

  @Test public void usesRequested2900RpmAndExistingShootOneDirection() {
    assertEquals(2900, PreloadedHiveAutoConfig.SHOOT_RPM, 0);
    assertEquals(3200, RobotConfig.TeleTourney.SHOOTER_INITIAL_RPM, 0);
    assertTrue(PreloadedHiveAutoConfig.SHOOT_REVERSED);
  }
}
