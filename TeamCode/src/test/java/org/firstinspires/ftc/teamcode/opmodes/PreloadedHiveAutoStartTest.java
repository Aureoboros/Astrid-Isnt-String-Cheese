package org.firstinspires.ftc.teamcode.opmodes;

import static org.junit.Assert.*;
import com.pedropathing.geometry.BezierLine;
import com.pedropathing.geometry.Pose;
import com.pedropathing.paths.Path;
import org.firstinspires.ftc.teamcode.navigation.BiobuzzFieldMap.Alliance;
import org.firstinspires.ftc.teamcode.config.PreloadedHiveAutoConfig;
import org.firstinspires.ftc.teamcode.control.TeleTourneyMechanismControls;
import org.firstinspires.ftc.teamcode.control.TeleOpTourneyControls;
import org.junit.Test;

public final class PreloadedHiveAutoStartTest {
  @Test public void autonomousShooterAndGateMatchBothTournamentTeleopDefaults() {
    for (TeleTourneyMechanismControls teleop : new TeleTourneyMechanismControls[] {
        new TeleTourneyMechanismControls(), new TeleOpTourneyControls()}) {
      assertEquals(teleop.getShooterRpm(), PreloadedHiveAutoConfig.SHOOT_RPM, 0);
      assertEquals(teleop.isShooterReversed(), PreloadedHiveAutoConfig.SHOOT_REVERSED);
      assertEquals(teleop.getGateRpm(), PreloadedHiveAutoConfig.GATE_RPM, 0);
      assertEquals(teleop.isGateReversed(), PreloadedHiveAutoConfig.GATE_REVERSED);
    }
  }

  @Test public void backupEntriesKeepLockedAlliancesAndSharedLiveMovementSettings() {
    BackupHiveAutoBase blue = new AutoBBackup(), red = new AutoRBackup();
    assertEquals(Alliance.BLUE,blue.initialAlliance());
    assertEquals(Alliance.RED,red.initialAlliance());
    for (BackupHiveAutoBase backup : new BackupHiveAutoBase[] {blue,red}) {
      assertFalse(backup.allowAllianceSelection());
      assertFalse(backup.requiresPlacementConfirmation());
      assertTrue(backup.canRunRoute());
      assertTrue(backup.mechanismsEnabled());
      assertTrue(backup.usesSingleShooter()); assertTrue(backup.usesGateFeeder());
      assertTrue(backup.continueAfterStageErrors());
      assertTrue(backup.recoverPinpoint());
      assertEquals(Double.POSITIVE_INFINITY,backup.autoBudgetSeconds(),0);
      assertEquals(Double.POSITIVE_INFINITY,backup.legTimeoutSeconds(),0);
      assertEquals(3,backup.positionToleranceInches(),0);
      assertEquals(1,backup.pickupPositionToleranceInches(),0);
      assertEquals(5,backup.createRoute(backup.initialAlliance()).stages().size());
    }
  }
  @Test public void redAndBlueEnableLiveSingleShooterAndGateWhileLegacyRemainsDrivingOnly() {
    for (BiobuzzHiveAuto auto : new BiobuzzHiveAuto[] {new BluePreloadedHiveAuto(), new RedPreloadedHiveAuto()}) {
      assertTrue(auto.mechanismsEnabled());
      assertTrue(auto.usesGateFeeder());
      assertTrue(auto.usesSingleShooter());
      assertTrue(auto.skipStalledSteps());
      assertTrue(auto.recoverPinpoint());
      assertEquals(0.70, auto.pickupDrivePower(), 0);
      assertTrue(auto.canRunRoute());
    }
    assertFalse(new BiobuzzHiveAuto().mechanismsEnabled());
    assertFalse(new BiobuzzHiveAuto().usesGateFeeder());
    assertFalse(new BiobuzzHiveAuto().recoverPinpoint());
  }
  @Test public void practicePathsHaveNoPedroEndCorrectionTimerButOldAutoRemainsTimed() {
    for (BiobuzzHiveAuto auto : new BiobuzzHiveAuto[] {new BluePreloadedHiveAuto(), new RedPreloadedHiveAuto()}) {
      Path path = new Path(new BezierLine(new Pose(0, 0, 0), new Pose(12, 0, 0)));
      auto.configureMovementPath(path);
      assertEquals(Double.POSITIVE_INFINITY, path.getPathEndTimeoutConstraint(), 0);
    }
    Path original = new Path(new BezierLine(new Pose(0, 0, 0), new Pose(12, 0, 0)));
    double timeout = original.getPathEndTimeoutConstraint();
    new BiobuzzHiveAuto().configureMovementPath(original);
    assertTrue(Double.isFinite(timeout));
    assertEquals(timeout, original.getPathEndTimeoutConstraint(), 0);
  }

  @Test public void pickupArrivalIsTighterThanOrdinaryThreeInchWaypointArrival() {
    for (BiobuzzHiveAuto auto : new BiobuzzHiveAuto[] {new BluePreloadedHiveAuto(), new RedPreloadedHiveAuto()}) {
      assertEquals(1, auto.pickupPositionToleranceInches(), 0);
      assertTrue(auto.positionWithinTolerance(1, auto.pickupPositionToleranceInches()));
      assertFalse(auto.positionWithinTolerance(3, auto.pickupPositionToleranceInches()));
      assertTrue(auto.positionWithinTolerance(3));
    }
  }

  @Test public void bothPracticeRoutesAcceptThreeInchErrorsButRejectSix() {
    for (BiobuzzHiveAuto auto : new BiobuzzHiveAuto[] {new BluePreloadedHiveAuto(), new RedPreloadedHiveAuto()}) {
      assertEquals(3, auto.positionToleranceInches(), 0);
      assertTrue(auto.positionWithinTolerance(3));
      assertFalse(auto.positionWithinTolerance(3.01));
      assertFalse(auto.positionWithinTolerance(6));
      assertFalse(auto.positionWithinTolerance(Double.NaN));
      assertFalse(auto.positionWithinTolerance(Double.POSITIVE_INFINITY));
    }
  }

  @Test public void originalAutoRetainsTightPositionTolerance() {
    BiobuzzHiveAuto auto = new BiobuzzHiveAuto();
    assertEquals(1.5, auto.positionToleranceInches(), 0);
    assertTrue(auto.positionWithinTolerance(1.5));
    assertFalse(auto.positionWithinTolerance(6));
  }

  @Test public void blueAndRedUsePlayConfirmationAndKeepTheirAllianceLocked() {
    BiobuzzHiveAuto blue = new BluePreloadedHiveAuto();
    BiobuzzHiveAuto red = new RedPreloadedHiveAuto();
    assertFalse(blue.requiresPlacementConfirmation());
    assertFalse(red.requiresPlacementConfirmation());
    assertFalse(blue.allowAllianceSelection());
    assertFalse(red.allowAllianceSelection());
    assertEquals(Alliance.BLUE, blue.initialAlliance());
    assertEquals(Alliance.RED, red.initialAlliance());
    assertTrue(blue.canRunRoute());
    assertTrue(red.canRunRoute());
    assertEquals(Double.POSITIVE_INFINITY, blue.autoBudgetSeconds(), 0);
    assertEquals(Double.POSITIVE_INFINITY, red.autoBudgetSeconds(), 0);
    assertEquals(Double.POSITIVE_INFINITY, blue.legTimeoutSeconds(), 0);
    assertEquals(Double.POSITIVE_INFINITY, red.legTimeoutSeconds(), 0);
  }

  @Test public void originalHiveAutoStillRequiresExplicitPlacementConfirmation() {
    assertTrue(new BiobuzzHiveAuto().requiresPlacementConfirmation());
    assertEquals(28, new BiobuzzHiveAuto().autoBudgetSeconds(), 0);
    assertEquals(5, new BiobuzzHiveAuto().legTimeoutSeconds(), 0);
  }
}
