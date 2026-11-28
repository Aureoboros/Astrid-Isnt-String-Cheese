package org.firstinspires.ftc.teamcode.localization;
import static org.junit.Assert.*;
import org.junit.Test;
public final class TagPoseCorrectorTest {
  private TagPoseCorrector corrector() { return new TagPoseCorrector(.2,.1,.5,6,.5,5,72,5); }
  private PoseEstimate pose(double x,double y,double h) { return new PoseEstimate(x,y,h); }
  private PoseEstimate collect(TagPoseCorrector c,PoseEstimate odo,PoseEstimate vision) {
    c.update(0,0,odo,vision,false);
    PoseEstimate correction=null;
    for(int i=1;i<=5;i++) { correction=c.update(i*.1,i,odo,vision,true); if(i<5) assertNull(correction); }
    return correction;
  }
  @Test public void fiveConsistentDistinctFramesApplySmallCorrection() {
    TagPoseCorrector c=corrector(); PoseEstimate fix=collect(c,pose(20,10,0),pose(24,12,5));
    assertEquals(20.8,fix.getX(),1e-9); assertEquals(10.4,fix.getY(),1e-9); assertEquals(.5,fix.getHeadingDegrees(),1e-9);
    assertEquals(TagPoseCorrector.Result.APPLIED,c.getResult());
  }
  @Test public void duplicatesDoNotCountAsMultipleSamplesOrApplyMultipleCorrections() {
    TagPoseCorrector c=corrector(); c.update(0,0,pose(0,0,0),null,false);
    for(int i=1;i<=20;i++) assertNull(c.update(i*.05,1,pose(0,0,0),pose(2,0,0),true));
    assertEquals(TagPoseCorrector.Result.DUPLICATE,c.getResult());
  }
  @Test public void blockedDriverResetGateOrNavigationNeverReceivesPoseCorrection() {
    TagPoseCorrector c=corrector();
    for(int i=0;i<20;i++) assertNull(c.update(i*.1,i,pose(0,0,0),pose(2,0,0),false));
    assertEquals(TagPoseCorrector.Result.BLOCKED,c.getResult());
  }
  @Test public void actualMotionDespiteNeutralCommandsBlocksCorrections() {
    TagPoseCorrector c=corrector(); c.update(0,0,pose(0,0,0),null,false);
    assertNull(c.update(.1,1,pose(1,0,0),pose(2,0,0),true)); assertEquals(TagPoseCorrector.Result.MOVING,c.getResult());
    assertNull(c.update(.2,2,pose(1,0,5),pose(2,0,5),true)); assertEquals(TagPoseCorrector.Result.MOVING,c.getResult());
  }
  @Test public void largeAndOutOfFieldFixesAreRejectedInFavorOfManualA() {
    TagPoseCorrector c=corrector(); c.update(0,0,pose(0,0,0),null,false);
    assertNull(c.update(.1,1,pose(0,0,0),pose(20,0,0),true)); assertEquals(TagPoseCorrector.Result.OUTLIER,c.getResult());
    assertNull(c.update(.2,2,pose(0,0,0),pose(0,0,40),true)); assertEquals(TagPoseCorrector.Result.OUTLIER,c.getResult());
    assertNull(c.update(.3,3,pose(70,0,0),pose(73,0,0),true));
  }
  @Test public void agreementRequiresFiveFreshFramesAndDoesNotMoveOdometry() {
    TagPoseCorrector c=corrector(); assertNull(collect(c,pose(20,10,0),pose(20.1,10,0)));
    assertEquals(TagPoseCorrector.Result.IN_AGREEMENT,c.getResult());
    assertNull(c.update(.6,5,pose(20,10,0),pose(20.1,10,0),true));
    assertEquals(TagPoseCorrector.Result.DUPLICATE,c.getResult());
  }
  @Test public void noisyFramesCannotBeApplied() {
    TagPoseCorrector c=corrector(); c.update(0,0,pose(0,0,0),null,false);
    for(int i=1;i<=5;i++) assertNull(c.update(i*.1,i,pose(0,0,0),pose(i==5?-4:4,0,0),true));
    assertEquals(TagPoseCorrector.Result.UNSTABLE,c.getResult());
  }
  @Test public void interruptionClearsPartiallyCollectedFrames() {
    TagPoseCorrector c=corrector(); c.update(0,0,pose(0,0,0),null,false);
    for(int i=1;i<=4;i++) c.update(i*.1,i,pose(0,0,0),pose(2,0,0),true);
    c.update(.5,5,pose(0,0,0),pose(2,0,0),false);
    assertNull(c.update(.6,6,pose(0,0,0),pose(2,0,0),true));
    assertEquals(TagPoseCorrector.Result.COLLECTING,c.getResult());
  }
  @Test public void missingOrNonfiniteDataDoesNotBecomeOriginCorrection() {
    TagPoseCorrector c=corrector(); c.update(0,0,pose(0,0,0),null,false);
    assertNull(c.update(.1,1,pose(0,0,0),null,true)); assertEquals(TagPoseCorrector.Result.NO_DATA,c.getResult());
    assertNull(c.update(.2,2,pose(0,0,0),pose(Double.NaN,0,0),true));
  }
  @Test public void headingWrapIsSmallAndMovingDetectionDoesNotMisreadFullRotation() {
    TagPoseCorrector c=corrector(); PoseEstimate fix=collect(c,pose(0,0,179),pose(2,0,-179));
    assertEquals(179.2,fix.getHeadingDegrees(),1e-9);
  }
}
