package org.firstinspires.ftc.teamcode.localization;

import static org.junit.Assert.*;
import org.junit.Test;

public final class TagPoseCorrectorTest {
  private final TagPoseCorrector c = new TagPoseCorrector(0.5, 0, 0.25, 12, 3, 10, 72);
  private static PoseEstimate pose(double x, double y, double h) { return new PoseEstimate(x, y, h); }

  @Test public void movesPositionByTheGainFractionAndLeavesHeadingToTheImu() {
    PoseEstimate p = c.update(0, 1, pose(0, 0, 10), pose(4, 2, 90), true);
    assertEquals(2, p.getX(), 1e-9);
    assertEquals(1, p.getY(), 1e-9);
    assertEquals(10, p.getHeadingDegrees(), 1e-9);
    assertEquals(TagPoseCorrector.Result.APPLIED, c.getResult());
  }

  @Test public void aRepeatedFrameIsJudgedOnlyOnce() {
    assertNotNull(c.update(0, 1, pose(0, 0, 0), pose(4, 0, 0), true));
    assertNull(c.update(0.1, 1, pose(0, 0, 0), pose(4, 0, 0), true));
    assertEquals(TagPoseCorrector.Result.STALE_FRAME, c.getResult());
    assertNull(c.update(0.2, Double.NaN, pose(0, 0, 0), pose(4, 0, 0), true));
  }

  @Test public void ignoresAMovingRobot() {
    c.update(0, 1, pose(0, 0, 0), null, true);
    assertNull(c.update(0.1, 2, pose(5, 0, 0), pose(5, 3, 0), true));
    assertEquals(TagPoseCorrector.Result.MOVING, c.getResult());
  }

  @Test public void rejectsHugeDisagreementAndOffFieldPoses() {
    assertNull(c.update(0, 1, pose(0, 0, 0), pose(30, 0, 0), true));
    assertEquals(TagPoseCorrector.Result.TOO_FAR, c.getResult());
    assertNull(c.update(0.1, 2, pose(0, 0, 0), pose(80, 0, 0), true));
    assertEquals(TagPoseCorrector.Result.OUTSIDE_FIELD, c.getResult());
  }

  @Test public void smallDisagreementIsLeftAlone() {
    assertNull(c.update(0, 1, pose(0, 0, 0), pose(0.1, 0.1, 0), true));
    assertEquals(TagPoseCorrector.Result.IN_AGREEMENT, c.getResult());
  }

  @Test public void doesNothingWhileAnotherSourceOwnsThePose() {
    assertNull(c.update(0, 1, pose(0, 0, 0), pose(4, 0, 0), false));
    assertEquals(TagPoseCorrector.Result.NO_VISION, c.getResult());
    // The withheld frame was not consumed.
    assertNotNull(c.update(0.1, 1, pose(0, 0, 0), pose(4, 0, 0), true));
  }

  @Test public void appliedCorrectionIsNotMistakenForRobotMotion() {
    assertNotNull(c.update(0, 1, pose(0, 0, 0), pose(8, 0, 0), true));
    assertNotNull(c.update(0.02, 2, pose(4, 0, 0), pose(8, 0, 0), true));
    assertEquals(0, c.getSpeedInchesPerSecond(), 1e-9);
  }

  @Test public void headingCorrectionIsOptionalAndWrapsCorrectly() {
    TagPoseCorrector withHeading = new TagPoseCorrector(0.5, 1, 0.25, 12, 3, 10, 72);
    PoseEstimate p = withHeading.update(0, 1, pose(0, 0, 179), pose(0, 0, -179), true);
    assertEquals(-179, p.getHeadingDegrees(), 1e-9);
  }

  @Test(expected = IllegalArgumentException.class) public void rejectsNonsenseLimits() {
    new TagPoseCorrector(0, 0, 0.25, 12, 3, 10, 72);
  }
}
