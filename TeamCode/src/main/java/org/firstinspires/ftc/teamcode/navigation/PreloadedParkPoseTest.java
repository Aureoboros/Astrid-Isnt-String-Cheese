package org.firstinspires.ftc.teamcode.navigation;

import static org.junit.Assert.*;
import org.junit.Test;
import org.firstinspires.ftc.teamcode.navigation.BiobuzzFieldMap.Alliance;

public final class PreloadedParkPoseTest {
  @Test public void bluePreloadedParkPoseIsTheRedPoseRotated180() {
    Waypoint blue = new PreloadedHiveAutoRoute(Alliance.BLUE).parkPose();
    assertEquals(61, blue.getX(), 1e-9);
    assertEquals(-48, blue.getY(), 1e-9);
    assertEquals(0, blue.getHeadingDegrees(), 1e-9);
    Waypoint red = new PreloadedHiveAutoRoute(Alliance.RED).parkPose();
    assertEquals(-61, red.getX(), 1e-9);
    assertEquals(48, red.getY(), 1e-9);
    assertEquals(180, red.getHeadingDegrees(), 1e-9);
  }
}
