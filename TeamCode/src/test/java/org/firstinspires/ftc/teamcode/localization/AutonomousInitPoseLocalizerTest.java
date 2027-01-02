package org.firstinspires.ftc.teamcode.localization;

import static org.junit.Assert.*;
import org.junit.Test;

public final class AutonomousInitPoseLocalizerTest {
  private static PoseEstimate pose(double x, double y, double heading) {
    return new PoseEstimate(x, y, heading);
  }

  @Test public void stableMappedFramesReplaceConfiguredStart() {
    AutonomousInitPoseLocalizer init = new AutonomousInitPoseLocalizer(5, 4, 2, 5, 72);
    init.reset(0);
    PoseEstimate correction = null;
    for (int frame = 1; frame <= 5; frame++) {
      correction = init.update(frame * .1, true, true, true, frame,
          pose(-60, 0, 0), pose(-39, 7, 0));
    }
    assertNotNull(correction);
    assertEquals(-39, correction.getX(), 1e-9);
    assertEquals(7, correction.getY(), 1e-9);
    assertTrue(init.hasAbsolutePose());
    assertTrue(init.getStatus().contains("FINALIZED"));
  }

  @Test public void measuredAutoInitOffsetCorrectsMinus69ToPhysicalMinus63() {
    AutonomousInitPoseLocalizer init = new AutonomousInitPoseLocalizer(2, 4, 2, 5, 72,
        0, 6);
    init.reset(0);
    assertNull(init.update(.1, true, true, true, 1,
        pose(-33, -63, 90), pose(-33, -69, 90)));
    PoseEstimate correction = init.update(.2, true, true, true, 2,
        pose(-33, -63, 90), pose(-33, -69, 90));
    assertNotNull(correction);
    assertEquals(-33, correction.getX(), 1e-9);
    assertEquals(-63, correction.getY(), 1e-9);
    assertEquals(90, correction.getHeadingDegrees(), 1e-9);
  }

  @Test public void firstAcceptedPoseIsLatchedWithoutFurtherSampling() {
    AutonomousInitPoseLocalizer init = new AutonomousInitPoseLocalizer(2, 4, 2, 5, 72);
    init.reset(0);
    assertFalse(init.useLiveOdometryAtPlay());
    assertNull(init.update(.1, true, true, true, 1,
        pose(-60, 0, 0), pose(-39, 7, 0)));
    PoseEstimate accepted = init.update(.2, true, true, true, 2,
        pose(-60, 0, 0), pose(-39, 7, 0));
    assertNotNull(accepted);
    assertTrue(init.useLiveOdometryAtPlay());
    int finalizedFrames = init.getFrameCount();
    double finalizedAt = init.getLastAppliedSeconds();

    for (int frame = 3; frame <= 20; frame++) {
      assertNull(init.update(frame * .1, true, true, true, frame,
          pose(-60, 0, 0), pose(25, -30, 90)));
    }
    assertSame(accepted, init.getLastApplied());
    assertEquals(finalizedFrames, init.getFrameCount());
    assertEquals(finalizedAt, init.getLastAppliedSeconds(), 0);
  }

  @Test public void unavailableSensorsPreserveFallbackAndRetry() {
    AutonomousInitPoseLocalizer init = new AutonomousInitPoseLocalizer(5, .5, 2, 5, 72);
    init.reset(0);
    assertNull(init.update(.1, false, true, true, 1, pose(-60, 0, 0), pose(-39, 7, 0)));
    assertFalse(init.hasAbsolutePose());
    for (int frame = 1; frame <= 5; frame++) {
      double now = .4 + frame * .1;
      assertEquals(frame == 5, init.update(now, true, true, true, frame,
          pose(-60, 0, 0), pose(-39, 7, 0)) != null);
    }
  }

  @Test public void resetAfterAllianceChangeDiscardsOldAbsolutePose() {
    AutonomousInitPoseLocalizer init = new AutonomousInitPoseLocalizer(2, 4, 2, 5, 72);
    init.reset(0);
    init.update(.1, true, true, true, 1, pose(0, 0, 0), pose(-39, 7, 0));
    assertNotNull(init.update(.2, true, true, true, 2, pose(0, 0, 0), pose(-39, 7, 0)));
    init.reset(.3);
    assertFalse(init.hasAbsolutePose());
    assertFalse(init.useLiveOdometryAtPlay());
    assertNull(init.getLastApplied());
  }
}
