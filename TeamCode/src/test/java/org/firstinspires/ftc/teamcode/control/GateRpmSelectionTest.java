package org.firstinspires.ftc.teamcode.control;

import static org.junit.Assert.*;
import org.junit.Test;

public final class GateRpmSelectionTest {
  @Test public void holdsDoNotRepeatAndOpposingInputsRequireAFreshPress() {
    GateRpmSelection selection = new GateRpmSelection(80, 10, 435);
    selection.update(true, false);
    selection.update(true, false);
    assertEquals(70, selection.getRpm(), 0);
    selection.update(false, false);
    selection.update(false, true);
    assertEquals(80, selection.getRpm(), 0);
    selection.update(true, true);
    selection.update(true, false);
    assertEquals(80, selection.getRpm(), 0);
    selection.update(false, false);
    selection.update(true, false);
    assertEquals(70, selection.getRpm(), 0);
  }

  @Test public void speedCannotExceedMotorRatingOrBecomeNegative() {
    GateRpmSelection selection = new GateRpmSelection(80, 10, 435);
    for (int i=0; i<100; i++) { selection.update(false, true); selection.update(false, false); }
    assertEquals(435, selection.getRpm(), 0);
    for (int i=0; i<100; i++) { selection.update(true, false); selection.update(false, false); }
    assertEquals(0, selection.getRpm(), 0);
  }
}
