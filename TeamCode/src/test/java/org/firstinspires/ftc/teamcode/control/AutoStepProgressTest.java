package org.firstinspires.ftc.teamcode.control;

import static org.junit.Assert.*;
import org.junit.Test;

public final class AutoStepProgressTest {
  @Test public void continuousFeedProgressRenewsDeadlineButRpmNoiseAndStoppedGateDoNot() {
    AutoStepProgress progress = new AutoStepProgress(0, 5);
    progress.continuousShooting(0, false, 0, 3200);
    progress.continuousShooting(1, true, 0, 0);
    progress.continuousShooting(2, true, .5, 10);
    assertFalse(progress.expired(6.99));
    progress.continuousShooting(7, true, .5, 0);
    assertTrue(progress.expired(7));
    progress.continuousShooting(7.1, true, .6, 0);
    assertFalse(progress.expired(7.1));
  }
  @Test public void flickeringTagsCannotKeepRestartingTheShootingWait() {
    AutoStepProgress progress = new AutoStepProgress(0, 5);
    progress.shooting(0, HiveShotController.State.WAIT_HIGH, 0, 0);
    progress.shooting(0.2, HiveShotController.State.SPIN_UP, 0, 0);
    for (int second=1; second<=5; second++) {
      progress.shooting(second, HiveShotController.State.WAIT_HIGH, 0, 0);
      progress.shooting(second+0.1, HiveShotController.State.SPIN_UP, 0, 0);
    }
    assertTrue(progress.expired(5.2));
    progress.shooting(5.2, HiveShotController.State.WAIT_TIP, 1, 0);
    assertFalse(progress.expired(5.2));
  }
  @Test public void stalledTranslationOrRotationExpiresAfterFiveSeconds() {
    AutoStepProgress progress = new AutoStepProgress(0, 5);
    progress.movement(0, 12, 90);
    progress.movement(4, 12, 90);
    assertFalse(progress.expired(4.99));
    assertTrue(progress.expired(5));
  }
  @Test public void longMovesAndTurnsContinueWhileClosingTheirErrors() {
    AutoStepProgress progress = new AutoStepProgress(0, 5);
    for (int second=0; second<30; second++) {
      progress.movement(second, 60-second, 90-second);
      assertFalse(progress.expired(second));
    }
    assertTrue(progress.expired(34));
  }
  @Test public void noisyMotionDoesNotExtendDeadlineAndCompletedFeedDoes() {
    AutoStepProgress progress = new AutoStepProgress(0, 5);
    progress.movement(0, 10, 0);
    progress.movement(4, 9.99, 0.1);
    assertTrue(progress.expired(5));
    progress.progress(5); // Real gate travel or completed shot-state progress.
    assertFalse(progress.expired(9.99));
    assertTrue(progress.expired(10));
  }
}
