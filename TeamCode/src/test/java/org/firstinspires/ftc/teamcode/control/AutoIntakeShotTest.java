package org.firstinspires.ftc.teamcode.control;

import static org.junit.Assert.*;
import org.junit.Test;

public final class AutoIntakeShotTest {
  private HiveShotController shot() { return new HiveShotController(0, .15, 1, false, 20, false); }
  private void update(HiveShotController s, double t, boolean ready) {
    s.update(t, true, true, false, false, ready, true);
  }
  @Test public void intakeStartsWithShooterButGateWaitsForRpmAndPulseCompletion() {
    HiveShotController s = shot();
    assertFalse(s.intakeOn(true)); assertFalse(s.shooterOn()); assertFalse(s.feederOn());
    update(s, 0, false);
    assertTrue(s.shooterOn()); assertTrue(s.intakeOn(false)); assertFalse(s.feederOn());
    update(s, .1, true); update(s, .36, true);
    assertTrue(s.feederOn()); assertTrue(s.intakeOn(true));
    assertFalse(s.intakeOn(false)); // Recovery/stalled gate blocks intake without changing feed request.
    assertTrue(s.feederOn()); assertTrue(s.shooterOn());
    update(s, .52, true);
    assertFalse(s.feederOn()); assertFalse(s.shooterOn()); assertFalse(s.intakeOn(true));
    update(s, 1.3, true);
    assertTrue(s.isDone()); assertEquals(1, s.getCompletedPulses()); assertFalse(s.intakeOn(true));
  }
  @Test public void failedShotCannotRunIntakeOrGate() {
    HiveShotController s = shot(); update(s, 0, false);
    s.update(.1, true, true, false, false, true, false);
    assertEquals(HiveShotController.State.FAILED, s.getState());
    assertFalse(s.intakeOn(true)); assertFalse(s.shooterOn()); assertFalse(s.feederOn());
  }
}
