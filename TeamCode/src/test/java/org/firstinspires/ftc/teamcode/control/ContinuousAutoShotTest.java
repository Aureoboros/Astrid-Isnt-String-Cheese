package org.firstinspires.ftc.teamcode.control;

import static org.junit.Assert.*;
import org.junit.Test;

public final class ContinuousAutoShotTest {
  private ContinuousAutoShot feeding() {
    ContinuousAutoShot shot = new ContinuousAutoShot(0, 2, 20);
    shot.update(0, true, true, 0, false);
    shot.update(.25, true, true, 0, false);
    assertTrue(shot.feederOn());
    return shot;
  }
  @Test public void rpmAndPoseMustBeStableBeforeGateStarts() {
    ContinuousAutoShot shot = new ContinuousAutoShot(0, 2, 20);
    shot.update(0, false, true, 0, false);
    assertFalse(shot.feederOn()); assertTrue(shot.intakeOn(false));
    shot.update(.1, true, true, 0, false);
    shot.update(.3, true, false, 0, false);
    shot.update(.4, true, true, 0, false);
    shot.update(.65, true, true, 0, false);
    assertTrue(shot.feederOn());
  }
  @Test public void feedRemainsContinuousThroughRpmDroopAndHasNoPulseGaps() {
    ContinuousAutoShot shot = feeding();
    for (int i=1; i<=19; i++) {
      shot.update(.25+i*.1, false, false, .1, false);
      assertTrue(shot.feederOn()); assertTrue(shot.intakeOn(true)); assertTrue(shot.shooterOn());
    }
    shot.update(2.35, false, false, .1, false);
    assertEquals(ContinuousAutoShot.State.COMPLETE, shot.getState());
    assertFalse(shot.feederOn()); assertFalse(shot.shooterOn()); assertFalse(shot.intakeOn(true));
  }
  @Test public void jamPauseDoesNotCountAndIntakeHoldsDuringGateRecovery() {
    ContinuousAutoShot shot = feeding();
    shot.update(1.25, true, true, 0, false);
    assertTrue(shot.feederOn()); assertFalse(shot.intakeOn(false));
    assertEquals(0, shot.getFedSeconds(), 0);
    shot.update(2.25, true, true, 1, false);
    shot.update(3.25, true, true, 1, false);
    assertEquals(ContinuousAutoShot.State.COMPLETE, shot.getState());
  }
  @Test public void failedFirstPhaseCannotBlockAnyOfTheNextThreePhases() {
    ContinuousAutoShot first = feeding();
    first.update(.3, true, true, 0, true);
    assertEquals(ContinuousAutoShot.State.FAILED, first.getState());
    for (int phase=0; phase<3; phase++) {
      ContinuousAutoShot next = feeding();
      next.update(2.25, true, true, 2, false);
      assertEquals(ContinuousAutoShot.State.COMPLETE, next.getState());
    }
  }
  @Test public void permanentWaitAndJamRemainBoundedAndBadTimeFailsClosed() {
    ContinuousAutoShot shot = feeding();
    shot.update(20, true, true, 0, false);
    assertEquals(ContinuousAutoShot.State.FAILED, shot.getState());
    ContinuousAutoShot invalid = feeding();
    invalid.update(Double.NaN, true, true, 1, false);
    assertEquals(ContinuousAutoShot.State.FAILED, invalid.getState());
  }
}
