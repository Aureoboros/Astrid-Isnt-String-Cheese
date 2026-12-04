package org.firstinspires.ftc.teamcode.localization;

import static org.junit.Assert.*;
import org.firstinspires.ftc.teamcode.navigation.Waypoint;
import org.junit.Test;

public final class FieldHeadingTest {
  @Test public void measuredRightAndLeftQuarterTurnsHaveExpectedSigns() {
    assertEquals(0,FieldHeading.degrees(0),0);
    assertEquals(-90,FieldHeading.fromRadians(-Math.PI/2),1e-9);
    assertEquals(90,FieldHeading.fromRadians(Math.PI/2),1e-9);
    assertEquals(-90,FieldHeading.fromRadians(3*Math.PI/2),1e-9);
    assertEquals(90,FieldHeading.fromRadians(-3*Math.PI/2),1e-9);
  }

  @Test public void wrappingPreservesPhysicalDirectionForMultiTurnHeadings() {
    for (double angle : new double[] {-1080,-540,-450,-270,-180,-90,0,90,180,270,359,450,540,1080}) {
      double signed=FieldHeading.degrees(angle);
      assertTrue(signed>=-180&&signed<=180);
      assertEquals(Math.cos(Math.toRadians(angle)),Math.cos(Math.toRadians(signed)),1e-9);
      assertEquals(Math.sin(Math.toRadians(angle)),Math.sin(Math.toRadians(signed)),1e-9);
    }
  }

  @Test public void waypointAndMeasuredPoseUseSameSignedHeadingWithoutMovingCoordinates() {
    Waypoint target=new Waypoint(29,42,270);
    PoseEstimate measured=new PoseEstimate(29,42,270);
    assertEquals(-90,target.getHeadingDegrees(),0);
    assertEquals(-90,measured.getHeadingDegrees(),0);
    assertEquals(29,target.getX(),0); assertEquals(42,target.getY(),0);
    assertEquals(29,measured.getX(),0); assertEquals(42,measured.getY(),0);
  }

  @Test public void limelightResetUsesFixedHeadingIncludingClockwiseTurnAndWrap() {
    for (double[] turn : new double[][] {{0,0},{90,90},{270,-90},{359,-1}}) {
      AbsolutePoseReset reset=new AbsolutePoseReset(5,4,2,5,72);
      reset.begin(0);
      PoseEstimate vision=LimelightFieldPose.fromMeters(1,-1.0668,.2794,0,0,0,turn[0]);
      for(int frame=1;frame<=5;frame++) {
        reset.update(frame*.1,true,true,false,frame,new PoseEstimate(0,0,0),vision);
      }
      PoseEstimate corrected=reset.takeCorrection();
      assertNotNull(corrected);
      assertEquals(-42,corrected.getX(),1e-9); assertEquals(11,corrected.getY(),1e-9);
      assertEquals(turn[1],corrected.getHeadingDegrees(),1e-9);
    }
  }

  @Test public void invalidHeadingsRemainInvalidForExistingPoseGuards() {
    assertTrue(Double.isNaN(FieldHeading.degrees(Double.NaN)));
    assertEquals(Double.POSITIVE_INFINITY,FieldHeading.degrees(Double.POSITIVE_INFINITY),0);
    assertTrue(Double.isNaN(new Waypoint(0,0,Double.NaN).getHeadingDegrees()));
  }
}
