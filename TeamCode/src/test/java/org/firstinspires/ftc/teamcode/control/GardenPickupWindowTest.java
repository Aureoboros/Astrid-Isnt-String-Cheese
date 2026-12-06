package org.firstinspires.ftc.teamcode.control;

import static org.junit.Assert.*;
import org.junit.Test;

public final class GardenPickupWindowTest {
  @Test public void approachAndHoldShareOneBudgetRatherThanTwoSecondsEach() {
    GardenPickupWindow window = new GardenPickupWindow(10, 2);
    assertEquals(2, window.remaining(10), 1e-9);
    assertEquals(0.5, window.remaining(11.5), 1e-9); // Arrived after 1.5-second creep.
    assertFalse(window.expired(11.99));
    assertTrue(window.expired(12));
    assertEquals(0, window.remaining(13), 0);
  }

  @Test public void partialPickupCanContinueWithUnknownCountButNotAfterDriveFault() {
    PollenBatchInventory inventory = new PollenBatchInventory();
    inventory.recordFed(4);
    inventory.invalidate(); // No sensor guarantees how many were collected in the short window.
    AutoStageRecovery recovery = new AutoStageRecovery(true);
    assertFalse(inventory.isKnown());
    assertTrue(recovery.allowsUnknownInventory());
    assertTrue(recovery.mayContinue(true, true, "GARDEN_PICKUP", "timed pickup finished"));
    assertFalse(recovery.mayContinue(true, false, "GARDEN_PICKUP", "drive fault"));
  }
}
