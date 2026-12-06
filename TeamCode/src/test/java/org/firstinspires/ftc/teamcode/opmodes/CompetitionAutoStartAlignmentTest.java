package org.firstinspires.ftc.teamcode.opmodes;

import static org.junit.Assert.*;
import org.junit.Test;
import org.firstinspires.ftc.teamcode.navigation.BiobuzzFieldMap;
import org.firstinspires.ftc.teamcode.navigation.BiobuzzFieldMap.Alliance;
import org.firstinspires.ftc.teamcode.navigation.Waypoint;

public final class CompetitionAutoStartAlignmentTest {
  @Test public void allSixDriverStationEntriesUseRightAlignedStartingPose() {
    BiobuzzFieldMap field = new BiobuzzFieldMap(18, 18);
    for (BiobuzzHiveAuto auto : new BiobuzzHiveAuto[] {
        new BluePreloadedHiveAuto(), new RedPreloadedHiveAuto(),
        new OneTipBlueAuto(), new OneTipRedAuto(), new AutoBBackup(), new AutoRBackup()}) {
      Alliance alliance = auto.initialAlliance();
      Waypoint start = auto.createRoute(alliance).startingPose(field);
      assertEquals(alliance == Alliance.BLUE ? 33 : -33, start.getX(), 0);
      assertEquals(alliance == Alliance.BLUE ? 63 : -63, start.getY(), 0);
      assertEquals(alliance == Alliance.BLUE ? -90 : 90, start.getHeadingDegrees(), 0);
    }
  }
}
