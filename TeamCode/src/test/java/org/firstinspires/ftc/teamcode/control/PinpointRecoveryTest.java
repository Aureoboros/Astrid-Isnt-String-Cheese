package org.firstinspires.ftc.teamcode.control;

import static org.junit.Assert.*;
import org.junit.Test;

public final class PinpointRecoveryTest {
  private PinpointRecovery recovery(double heading) {
    return new PinpointRecovery(0, 3, 2, .1, .3, 4, -39, 7, heading, 6, 15);
  }
  private void sample(PinpointRecovery retry, double now, boolean ready, double x, double y, double h) {
    assertTrue(retry.readDue(now, true));
    retry.sample(now, ready, x, y, h);
  }

  @Test public void disconnectedDeviceCanReconnectOnSecondAttemptAndRecoverActualPose() {
    PinpointRecovery retry = recovery(0);
    sample(retry, 0, false, 0, 0, 0);
    sample(retry, 1, false, 0, 0, 0);
    sample(retry, 2, true, -38, 7.5, 1);
    sample(retry, 2.11, true, -38, 7.5, 1);
    sample(retry, 2.22, true, -38, 7.5, 1);
    assertEquals(PinpointRecovery.State.RETRYING, retry.getState());
    sample(retry, 2.33, true, -38, 7.5, 1);
    assertEquals(PinpointRecovery.State.RECOVERED, retry.getState());
    assertEquals(2, retry.getAttempts());
    assertEquals(-38, retry.getX(), 0); // Recovered reading, not stale reference -39.
    assertEquals(7.5, retry.getY(), 0);
    assertEquals(1, retry.getHeading(), 0);
  }

  @Test public void permanentDisconnectionExhaustsThreeAttemptsInSixSeconds() {
    PinpointRecovery retry = recovery(0);
    sample(retry, 0, false, 0, 0, 0);
    assertFalse(retry.readDue(.05, true)); // Avoid hammering the I2C bus.
    sample(retry, 2, false, 0, 0, 0);
    sample(retry, 4, false, 0, 0, 0);
    assertFalse(retry.readDue(6, true));
    assertEquals(3, retry.getAttempts());
    assertEquals(PinpointRecovery.State.FAILED, retry.getState());
  }

  @Test public void readinessMustRemainStableAndCannotCarryAcrossRetryWindows() {
    PinpointRecovery retry = recovery(0);
    sample(retry, 1.7, true, -39, 7, 0);
    sample(retry, 1.81, true, -39, 7, 0);
    sample(retry, 1.92, true, -39, 7, 0);
    sample(retry, 2.03, true, -39, 7, 0);
    assertEquals(1, retry.getStableSamples());
    sample(retry, 2.14, false, -39, 7, 0);
    assertEquals(0, retry.getStableSamples());
    sample(retry, 2.25, true, -39, 7, 0);
    assertEquals(PinpointRecovery.State.RETRYING, retry.getState());
  }

  @Test public void resetOriginNonfinitePoseAndUnexpectedHeadingAreRejected() {
    PinpointRecovery retry = recovery(0);
    sample(retry, 0, true, 0, 0, 0);
    sample(retry, .11, true, Double.NaN, 7, 0);
    sample(retry, .22, true, -39, 7, Double.POSITIVE_INFINITY);
    sample(retry, .33, true, -39, 7, 90);
    sample(retry, .44, true, -32, 7, 0);
    assertEquals(0, retry.getStableSamples());
    assertEquals(PinpointRecovery.State.RETRYING, retry.getState());
  }

  @Test public void movingRobotDoesNotPassStationaryPoseCheck() {
    PinpointRecovery retry = recovery(0);
    for (int i=0; i<4; i++) { sample(retry, i*.11, true, -39+i*1.1, 7, 0); }
    assertEquals(1, retry.getStableSamples());
    assertEquals(PinpointRecovery.State.RETRYING, retry.getState());
  }

  @Test public void headingWrapIsAcceptedButStopAlwaysWinsEvenAfterRecovery() {
    PinpointRecovery retry = recovery(179);
    for (int i=0; i<4; i++) { sample(retry, i*.11, true, -39, 7, -179); }
    assertEquals(PinpointRecovery.State.RECOVERED, retry.getState());
    assertFalse(retry.readDue(.5, false));
    assertEquals(PinpointRecovery.State.STOPPED, retry.getState());
    assertFalse(retry.readDue(.6, true));
  }

  @Test public void stopDuringRetryAndReadReturningAfterDeadlineCannotRecover() {
    PinpointRecovery stopped = recovery(0);
    sample(stopped, 0, true, -39, 7, 0);
    assertFalse(stopped.readDue(.05, false));
    stopped.sample(.33, true, -39, 7, 0);
    assertEquals(PinpointRecovery.State.STOPPED, stopped.getState());
    PinpointRecovery late = recovery(0);
    sample(late, 5.6, true, -39, 7, 0);
    sample(late, 5.71, true, -39, 7, 0);
    sample(late, 5.82, true, -39, 7, 0);
    assertTrue(late.readDue(5.93, true));
    late.sample(6.1, true, -39, 7, 0); // Simulates a slow I2C transaction.
    assertEquals(PinpointRecovery.State.FAILED, late.getState());
  }

  @Test public void missingReferenceFailsWithoutAttemptingBlindNavigation() {
    PinpointRecovery retry = new PinpointRecovery(0, 3, 2, .1, .3, 4, Double.NaN, 7, 0, 6, 15);
    assertFalse(retry.readDue(0, true));
    assertEquals(PinpointRecovery.State.FAILED, retry.getState());
  }
}
