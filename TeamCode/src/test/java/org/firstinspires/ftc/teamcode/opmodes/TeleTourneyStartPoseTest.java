package org.firstinspires.ftc.teamcode.opmodes;

import static org.junit.Assert.*;
import com.pedropathing.geometry.Pose;
import org.firstinspires.ftc.teamcode.localization.AutoPoseHandoff;
import org.firstinspires.ftc.teamcode.navigation.BiobuzzFieldMap.Alliance;
import org.firstinspires.ftc.teamcode.navigation.Waypoint;
import org.junit.Before;
import org.junit.After;
import org.junit.Test;

public final class TeleTourneyStartPoseTest {
  @Before public void startClean() { AutoPoseHandoff.clear(); }
  @After public void clearHandoff() { AutoPoseHandoff.clear(); }

  @Test public void bothAlliancesUseActualAutoEndPoseAndKeepFieldFrameAfterHandoffConsumption() {
    for (Alliance alliance : Alliance.values()) {
      double sign = alliance == Alliance.BLUE ? 1 : -1;
      double heading = alliance == Alliance.BLUE ? 2 : 178;
      // Actual end is deliberately different from nominal parking coordinates.
      AutoPoseHandoff.save(new Waypoint(60.3 * sign, -47.4 * sign, heading), alliance);
      TeleTourney auto = new TeleTourney();
      Pose start = auto.selectDefaultStartingPose();
      assertEquals(60.3 * sign, start.getX(), 1e-9);
      assertEquals(-47.4 * sign, start.getY(), 1e-9);
      assertEquals(Math.toRadians(heading), start.getHeading(), 1e-9);
      assertTrue(auto.usesFieldFramePose());
      assertEquals(alliance, auto.getNavigationAlliance());
      AutoPoseHandoff.clear(); // Same consumption performed at Play.
      assertTrue(auto.usesFieldFramePose());
      assertEquals(alliance, auto.getNavigationAlliance());
      assertEquals(.35, auto.getDrivePowerLimit(), 0);
      assertFalse(auto.createMechanismControls().isIntakeEnabled());
    }
  }

  @Test public void noAutoPoseKeepsLocalOriginAndNavigationRequiresAReset() {
    TeleTourney auto = new TeleTourney();
    Pose start = auto.selectDefaultStartingPose();
    assertEquals(0, start.getX(), 0); assertEquals(0, start.getY(), 0);
    assertEquals(0, start.getHeading(), 0);
    assertFalse(auto.usesFieldFramePose());
    assertNull(auto.getNavigationAlliance());
  }

  @Test public void outOfFieldHandoffIsRejectedInsteadOfEnablingNavigation() {
    AutoPoseHandoff.save(new Waypoint(100, 48, 0), Alliance.BLUE);
    TeleTourney auto = new TeleTourney();
    assertEquals(0, auto.selectDefaultStartingPose().getX(), 0);
    assertFalse(auto.usesFieldFramePose());
    assertNull(auto.getNavigationAlliance());
  }

  @Test public void robotControllerRestartOrInvalidHandoffDoesNotAssumeParking() {
    AutoPoseHandoff.save(new Waypoint(61, -48, 0), Alliance.BLUE);
    AutoPoseHandoff.clear(); // Emulates loss of static state on app restart.
    TeleTourney auto = new TeleTourney();
    assertEquals(0, auto.selectDefaultStartingPose().getY(), 0);
    assertFalse(auto.usesFieldFramePose());
  }
}
