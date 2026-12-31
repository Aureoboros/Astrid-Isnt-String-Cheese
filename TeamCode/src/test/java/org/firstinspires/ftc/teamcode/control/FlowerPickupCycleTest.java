package org.firstinspires.ftc.teamcode.control;

import static org.junit.Assert.*;
import org.junit.Test;

public final class FlowerPickupCycleTest {
  @Test public void completesAfterFourRevolutionsInEitherEncoderDirection() {
    FlowerPickupCycle forward = new FlowerPickupCycle(100, 384.5, 4, 10, 2);
    assertFalse(forward.complete(100 + 1537));
    assertTrue(forward.complete(100 + 1538));
    assertEquals(4, forward.revolutions(100 - 1538), .001);
    assertTrue(forward.complete(100 - 1538));
  }

  @Test public void timeoutBoundsAStalledIntake() {
    FlowerPickupCycle cycle = new FlowerPickupCycle(0, 384.5, 4, 10, 2);
    assertFalse(cycle.expired(11.999));
    assertTrue(cycle.expired(12));
    assertFalse(cycle.complete(0));
  }

  @Test(expected = IllegalArgumentException.class)
  public void rejectsInvalidEncoderScale() { new FlowerPickupCycle(0, 0, 4, 0, 2); }
}
