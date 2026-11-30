package org.firstinspires.ftc.teamcode.control;

import static org.junit.Assert.*;
import org.junit.Test;

public final class BackupHiveShotControllerTest {
  @Test public void threeBackupBatchesFeedTwelveEvenWithLowTagAndPreviouslyLatchedTip() {
    int total=0;
    for (int batch=0;batch<3;batch++) {
      HiveShotController shot=new HiveShotController(0,.15,4,false,20,false);
      for (int tick=0;tick<2000&&!shot.isDone();tick++) {
        shot.update(tick*.01,false,false,true,true,true,true);
      }
      assertEquals(HiveShotController.State.COMPLETE,shot.getState());
      assertEquals(4,shot.getCompletedPulses()); assertFalse(shot.isTipConfirmed());
      total+=shot.getCompletedPulses();
    }
    assertEquals(12,total);
  }

  @Test public void backupStillBlocksFeedingWhenFlywheelIsUnready() {
    HiveShotController shot=new HiveShotController(0,.15,4,false,20,false);
    for (int tick=0;tick<=2000;tick++) { shot.update(tick*.01,false,false,true,true,false,true); }
    assertEquals(HiveShotController.State.FAILED,shot.getState()); assertEquals(0,shot.getCompletedPulses());
  }

  @Test public void backupStillFailsOnUnsettledRobotPose() {
    HiveShotController shot=new HiveShotController(0,.15,4,false,20,false);
    shot.update(.1,false,false,true,true,true,false);
    assertEquals(HiveShotController.State.FAILED,shot.getState()); assertFalse(shot.feederOn());
  }

  @Test public void primaryAutosStillUseTagEvidenceAndTipGuards() {
    HiveShotController shot=new HiveShotController(0,.15,4,false,20);
    shot.update(.1,false,true,false,false,true,true);
    assertEquals(HiveShotController.State.FAILED,shot.getState());
  }
}
