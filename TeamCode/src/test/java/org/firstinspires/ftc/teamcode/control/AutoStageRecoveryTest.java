package org.firstinspires.ftc.teamcode.control;

import static org.junit.Assert.*;
import org.junit.Test;
import org.firstinspires.ftc.teamcode.navigation.BiobuzzFieldMap.Alliance;
import org.firstinspires.ftc.teamcode.navigation.HiveAutoRoute.Stage;
import org.firstinspires.ftc.teamcode.navigation.PreloadedHiveAutoRoute;

public final class AutoStageRecoveryTest {
  @Test public void bothAlliancesAttemptAllStagesDespiteEveryActionFailing() {
    for (Alliance alliance : Alliance.values()) {
      AutoStageRecovery recovery = new AutoStageRecovery(true);
      int attempted = 0;
      for (Stage stage : new PreloadedHiveAutoRoute(alliance).stages()) {
        attempted++;
        assertTrue(recovery.mayContinue(false, true, stage.name(), "tag/pickup failure"));
      }
      assertEquals(7, attempted);
      assertEquals(7, recovery.getFailures());
      assertTrue(recovery.getLastFailure().contains("SECOND_REFILL_SHOT"));
      assertTrue(recovery.allowsUnknownInventory());
    }
  }

  @Test public void stopOrUnusablePositionAlwaysAbortsEvenAfterSuccessfulAction() {
    AutoStageRecovery recovery = new AutoStageRecovery(true);
    assertFalse(recovery.mayContinue(false, false, "FLOWER_1_PICKUP", "Pinpoint fault"));
    assertFalse(recovery.mayContinue(true, false, "PRELOAD_SHOT", "STOP"));
  }

  @Test public void legacyStrictModeStillStopsAtFirstFailure() {
    AutoStageRecovery recovery = new AutoStageRecovery(false);
    assertTrue(recovery.mayContinue(true, true, "PRELOAD_SHOT", "complete"));
    assertFalse(recovery.mayContinue(false, true, "GARDEN_PICKUP", "pose drift"));
    assertFalse(recovery.allowsUnknownInventory());
    assertEquals(1, recovery.getFailures());
  }

  @Test public void successfulStagesDoNotEraseFailureTelemetry() {
    AutoStageRecovery recovery = new AutoStageRecovery(true);
    recovery.mayContinue(false, true, "PRELOAD_SHOT", "gate jam");
    recovery.mayContinue(true, true, "GARDEN_PICKUP", "complete");
    assertEquals(1, recovery.getFailures());
    assertEquals("PRELOAD_SHOT: gate jam", recovery.getLastFailure());
  }
}
