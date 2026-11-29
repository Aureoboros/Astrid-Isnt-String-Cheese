package org.firstinspires.ftc.teamcode.control;

import static org.junit.Assert.*;
import org.junit.Test;

public final class OdometryMotionWatchdogTest {
  @Test public void frozenStrafeStopsAtTwoSecondsAndFaultStaysLatched() {
    OdometryMotionWatchdog watch = new OdometryMotionWatchdog(2, .1);
    assertFalse(watch.update(0, 12.75, 40, true));
    assertFalse(watch.update(1.99, 12.75, 40, true));
    assertTrue(watch.update(2, 12.75, 40, true));
    assertTrue(watch.update(3, 44, 40, false));
  }

  @Test public void translationOnEitherFieldAxisKeepsWatchdogHealthy() {
    for (boolean fieldX : new boolean[] {true, false}) {
      OdometryMotionWatchdog watch = new OdometryMotionWatchdog(2, .1);
      for (int i = 0; i < 100; i++) {
        assertFalse(watch.update(i * .5, fieldX ? i * .11 : 0, fieldX ? 0 : -i * .11, true));
      }
    }
  }

  @Test public void slowCumulativeMotionCountsInsteadOfRequiringMotionEveryLoop() {
    OdometryMotionWatchdog watch = new OdometryMotionWatchdog(2, .1);
    for (int i = 0; i < 1000; i++) {
      assertFalse(watch.update(i * .01, i * .001, 0, true));
    }
  }

  @Test public void noTranslationCommandOrArrivalDoesNotFaultAtStationaryPose() {
    OdometryMotionWatchdog watch = new OdometryMotionWatchdog(2, .1);
    assertFalse(watch.update(0, 44, 40, true));
    assertFalse(watch.update(1, 44, 40, false));
    assertFalse(watch.update(30, 44, 40, false)); // Pure turn/arrival does not demand XY motion.
    assertFalse(watch.update(31, 44, 40, true));
    assertFalse(watch.update(32.99, 44, 40, true));
    assertTrue(watch.update(33, 44, 40, true));
  }

  @Test public void tinyPoseNoiseDoesNotHideFrozenFeedback() {
    OdometryMotionWatchdog watch = new OdometryMotionWatchdog(2, .1);
    assertFalse(watch.update(0, 0, 0, true));
    assertFalse(watch.update(1, .01, -.01, true));
    assertTrue(watch.update(2, -.01, .01, true));
  }

  @Test public void invalidFeedbackFaultsImmediately() {
    assertTrue(new OdometryMotionWatchdog(2, .1).update(0, Double.NaN, 0, true));
  }
}
