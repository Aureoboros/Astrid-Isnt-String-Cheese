package org.firstinspires.ftc.teamcode.control;

import static org.junit.Assert.*;
import org.junit.Test;

public final class FlowerServoCalibrationTest {
  private static final double EPS = 1e-9;
  private FlowerServoCalibration calibration() {
    return new FlowerServoCalibration(.45, .50, .55, .50);
  }

  @Test public void disabledServoIgnoresStepsCapturesAndPresets() {
    FlowerServoCalibration c = calibration();
    assertFalse(c.isEnabled());
    assertFalse(c.nudge(.2, true));
    c.recordMin(); c.recordMax(); c.recordCenter(); c.recordStart();
    assertFalse(c.goToStart()); assertFalse(c.goToCenter());
    assertEquals(.5, c.getPosition(), EPS);
    assertEquals(.45, c.getMin(), EPS); assertEquals(.55, c.getMax(), EPS);
    c.toggleEnabled(); c.nudge(.02, false); c.toggleEnabled();
    assertFalse(c.nudge(.01, true));
    assertEquals(.52, c.getPosition(), EPS);
  }

  @Test public void ordinaryStepsStayWithinWindowAndRejectNonFiniteInputs() {
    FlowerServoCalibration c = calibration(); c.toggleEnabled();
    assertTrue(c.nudge(.1, false)); assertEquals(.55, c.getPosition(), EPS);
    assertFalse(c.nudge(.005, false));
    assertTrue(c.nudge(-.2, false)); assertEquals(.45, c.getPosition(), EPS);
    assertFalse(c.nudge(Double.NaN, true));
    assertFalse(c.nudge(Double.POSITIVE_INFINITY, true));
    assertEquals(.45, c.getPosition(), EPS);
  }

  @Test public void explorationStopsAtNormalizedEndpoints() {
    FlowerServoCalibration c = calibration(); c.toggleEnabled();
    c.nudge(2, true); assertEquals(1, c.getPosition(), EPS);
    assertFalse(c.nudge(.01, true));
    c.nudge(-2, true); assertEquals(0, c.getPosition(), EPS);
    assertFalse(c.nudge(-.01, true));
  }

  @Test public void releasingExplorationDoesNotSnapBackOrAllowFartherTravel() {
    FlowerServoCalibration c = calibration(); c.toggleEnabled();
    c.nudge(.3, true);
    assertFalse(c.nudge(.005, false)); assertEquals(.8, c.getPosition(), EPS);
    c.nudge(-.005, false); assertEquals(.795, c.getPosition(), EPS);
    c.nudge(-.5, false); assertEquals(.55, c.getPosition(), EPS);
    c.nudge(-.35, true); assertEquals(.2, c.getPosition(), EPS);
    assertFalse(c.nudge(-.005, false));
    c.nudge(.005, false); assertEquals(.205, c.getPosition(), EPS);
    c.nudge(.5, false); assertEquals(.45, c.getPosition(), EPS);
  }

  @Test public void recordsMeasuredCandidateWindowWithoutMoving() {
    FlowerServoCalibration c = calibration(); c.toggleEnabled();
    c.nudge(-.2, true); c.recordMin();
    assertEquals(.3, c.getPosition(), EPS); assertEquals(.3, c.getMin(), EPS);
    c.nudge(.4, true); c.recordMax();
    assertEquals(.7, c.getPosition(), EPS); assertEquals(.7, c.getMax(), EPS);
    c.nudge(-.1, false); c.recordCenter(); c.recordStart();
    assertEquals(.6, c.getPosition(), EPS);
    assertEquals(.6, c.getCenter(), EPS); assertEquals(.6, c.getStart(), EPS);
    assertTrue(c.isConsistent());
    c.nudge(-.1, false); assertTrue(c.goToStart());
    assertEquals(.6, c.getPosition(), EPS);
    c.nudge(.05, false); assertTrue(c.goToCenter());
    assertEquals(.6, c.getPosition(), EPS);
  }

  @Test public void rejectsCrossedLimitsAndOutOfWindowPresets() {
    FlowerServoCalibration c = calibration(); c.toggleEnabled();
    c.nudge(.2, true); c.recordMin();
    assertEquals(.45, c.getMin(), EPS);
    c.recordStart(); c.recordCenter();
    assertFalse(c.isConsistent());
    c.nudge(-.2, true);
    assertFalse(c.goToStart()); assertFalse(c.goToCenter());
    assertEquals(.5, c.getPosition(), EPS);
    c.nudge(-.2, true); c.recordMax();
    assertEquals(.55, c.getMax(), EPS); assertEquals(.3, c.getPosition(), EPS);
  }

  @Test(expected = IllegalArgumentException.class) public void rejectsInvalidInitialWindow() {
    new FlowerServoCalibration(.55, .5, .45, .5);
  }
}
