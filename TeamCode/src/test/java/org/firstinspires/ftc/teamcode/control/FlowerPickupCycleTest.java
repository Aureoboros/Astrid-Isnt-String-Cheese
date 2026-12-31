package org.firstinspires.ftc.teamcode.control;

import static org.junit.Assert.*;
import org.junit.Test;

public final class FlowerPickupCycleTest {
  @Test public void fourContactsWithTwoEdgesPerRevolutionStopsAfterTwoRevolutions() {
    FlowerPickupCycle cycle = new FlowerPickupCycle(100, 384.5, 4, 2, 10, 2);
    assertFalse(cycle.complete(100 + 768));
    assertTrue(cycle.complete(100 + 769));
    assertEquals(2, cycle.revolutions(100 - 769), .001);
    assertEquals(4, cycle.approaches(100 - 769), .001);
    assertTrue(cycle.complete(100 - 769));
  }

  @Test public void timeoutBoundsAStalledIntake() {
    FlowerPickupCycle cycle = new FlowerPickupCycle(0, 384.5, 4, 2, 10, 2);
    assertFalse(cycle.expired(11.999));
    assertTrue(cycle.expired(12));
    assertFalse(cycle.complete(0));
  }

  @Test(expected = IllegalArgumentException.class)
  public void rejectsInvalidEncoderScale() { new FlowerPickupCycle(0, 0, 4, 2, 0, 2); }
}
