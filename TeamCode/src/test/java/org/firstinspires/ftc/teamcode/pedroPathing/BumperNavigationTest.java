package org.firstinspires.ftc.teamcode.pedroPathing;
import static org.junit.Assert.*;
import com.pedropathing.geometry.Pose;
import org.junit.Test;
import org.firstinspires.ftc.teamcode.navigation.HiveAutoRoute;
import org.firstinspires.ftc.teamcode.navigation.BiobuzzFieldMap.Alliance;
public final class BumperNavigationTest {
  private static final class FakeDrive implements BumperNavigation.DriveIO {
    Pose pose = new Pose(0,0,.4), target, lastFrom;
    boolean ready = true, faultDuringUpdate;
    int starts, cancels, updates;
    public void updatePose() {}
    public Pose getPose() { return pose; }
    public boolean ready() { return ready; }
    public void start(Pose from, Pose to) { lastFrom=from; target=to; starts++; }
    public void update() { updates++; if(faultDuringUpdate) ready=false; }
    public void cancel() { cancels++; }
  }
  private final FakeDrive io=new FakeDrive();
  // Synthetic direct-target adapter fixtures; competition routes are tested below.
  private final BumperNavigation nav=new BumperNavigation(io,29,42,29,-42,1.5,8);
  private void update(boolean left, boolean right, boolean driver, boolean reset, boolean field, double time) {
    nav.update(left,right,driver,reset,field,time);
  }
  @Test public void directTargetAdapterHoldsInitialHeading() {
    update(true,false,false,false,true,0); assertTrue(nav.isActive());
    assertEquals(29,io.target.getX(),0); assertEquals(42,io.target.getY(),0); assertEquals(.4,io.target.getHeading(),0);
    update(false,false,true,false,true,.1); update(false,true,false,false,true,.2);
    assertEquals(-42,io.target.getY(),0); assertEquals(2,io.starts);
  }
  @Test public void localOriginCannotNavigateUntilFieldPoseEstablished() {
    update(true,false,false,false,false,0); assertFalse(nav.isActive()); assertEquals(0,io.starts);
    update(false,false,false,false,true,.1); update(true,false,false,false,true,.2); assertTrue(nav.isActive());
  }
  @Test public void driverCancellationReturnsManualControlInSameLoopAndHeldBumperDoesNotRestart() {
    update(true,false,false,false,true,0); update(true,false,true,false,true,.1);
    assertFalse(nav.isActive()); assertEquals(1,io.cancels); assertEquals(0,io.updates);
    update(true,false,false,false,true,.2); assertEquals(1,io.starts);
  }
  @Test public void poseResetCancelsActiveRouteAndWinsOverSimultaneousNewBumper() {
    update(true,false,false,false,true,0); update(false,false,false,true,true,.1);
    assertFalse(nav.isActive()); assertEquals(1,io.cancels);
    update(false,true,false,true,true,.2); assertEquals(1,io.starts);
  }
  @Test public void arrivingReleasesPathAndRequiresNewPressToStartAgain() {
    update(true,false,false,false,true,0); io.pose=new Pose(29,41,.4);
    update(true,false,false,false,true,.1); assertFalse(nav.isActive()); assertEquals("ARRIVED",nav.getStatus());
    update(true,false,false,false,true,.2); assertEquals(1,io.starts);
  }
  @Test public void timeoutStopsRatherThanLeavingFollowerHoldingRoute() {
    update(true,false,false,false,true,0); update(false,false,false,false,true,8);
    assertFalse(nav.isActive()); assertEquals(1,io.cancels); assertEquals("TIMED OUT",nav.getStatus());
  }
  @Test public void sensorFaultAfterHardwareUpdateCannotCountAsArrival() {
    update(true,false,false,false,true,0); io.pose=new Pose(29,42,.4); io.faultDuringUpdate=true;
    update(false,false,false,false,true,.1); assertFalse(nav.isActive()); assertTrue(nav.getStatus().startsWith("ABORTED"));
  }
  @Test public void invalidPoseAndNotReadyCannotStartAndStopActiveRoute() {
    io.pose=new Pose(Double.NaN,0,0); update(true,false,false,false,true,0); assertEquals(0,io.starts);
    io.pose=new Pose(0,0,0); io.ready=false; update(false,true,false,false,true,.1); assertEquals(0,io.starts);
    io.ready=true; update(false,false,false,false,true,.2); update(true,false,false,false,true,.3);
    io.pose=new Pose(0,0,Double.NaN); update(false,false,false,false,true,.4); assertFalse(nav.isActive());
  }
  @Test public void bothBumpersIncludingOverlappingPressesAreIgnored() {
    update(true,true,false,false,true,0); assertEquals(0,io.starts);
    update(true,false,false,false,true,.1); update(true,true,false,false,true,.2); assertEquals(0,io.starts);
  }
  @Test public void stickInputBlocksNewRouteAndAlreadyAtTargetDoesNotDrive() {
    update(true,false,true,false,true,0); assertEquals(0,io.starts);
    io.pose=new Pose(29,42,.4); update(false,false,false,false,true,.1);
    update(true,false,false,false,true,.2); assertEquals(0,io.starts); assertEquals("ALREADY AT TARGET",nav.getStatus());
  }
  @Test(expected=IllegalArgumentException.class) public void outOfFieldTargetIsRejected() {
    new BumperNavigation(io,100,42,29,-42,1.5,8);
  }

  @Test public void atBlueApproachStartsFinalLegFromMeasuredPose() {
    io.pose = new Pose(44,-51,Math.PI/2);
    BumperNavigation waypointNav = new BumperNavigation(io, new HiveAutoRoute(Alliance.BLUE), 1.5, 8);
    waypointNav.update(true,false,false,false,true,0);
    assertTrue(waypointNav.isActive());
    assertSame(io.pose, io.lastFrom);
    assertEquals(16, io.target.getX(), 0);
    assertEquals(-45, io.target.getY(), 0);
    assertEquals(Math.PI/2, io.target.getHeading(), 1e-9);
    io.pose = new Pose(16,-45,0);
    waypointNav.update(false,false,false,false,true,.1);
    assertTrue(waypointNav.isActive()); // Position alone cannot complete the commanded turn.
    io.pose = io.target;
    waypointNav.update(false,false,false,false,true,.2);
    assertFalse(waypointNav.isActive());
    assertEquals("ARRIVED", waypointNav.getStatus());
  }

  @Test public void dynamicRoutesUseCurrentAllianceAndMeasuredCorridorWaypoints() {
    for (Alliance a : Alliance.values()) {
      for (boolean left : new boolean[] {true, false}) {
        FakeDrive drive = new FakeDrive();
        double sign = a == Alliance.BLUE ? 1 : -1;
        drive.pose = new Pose(12.75 * sign, 40 * sign, a == Alliance.BLUE ? 3*Math.PI/2 : Math.PI/2);
        BumperNavigation waypointNav = new BumperNavigation(drive, null, 1.5, 8);
        waypointNav.update(left,!left,false,false,true,0);
        assertSame(drive.pose, drive.lastFrom);
        assertEquals(44*sign, drive.target.getX(), 0);
        assertEquals(40*sign, drive.target.getY(), 0);
        int started = drive.starts;
        double time = 0;
        while (waypointNav.isActive() && time < 2) {
          drive.pose = drive.target;
          waypointNav.update(false,false,false,false,true,time += .1);
          if (waypointNav.isActive()) { assertSame(drive.pose, drive.lastFrom); }
        }
        assertFalse(waypointNav.isActive());
        assertEquals("ARRIVED", waypointNav.getStatus());
        assertTrue(drive.starts > started);
        assertEquals(16*sign, drive.pose.getX(), 0);
        assertEquals((left?-45:45)*sign, drive.pose.getY(), 0);
      }
    }
  }

  @Test public void savedAllianceRoutesStartFromVariousCurrentLocationsAndHeadings() {
    for (Alliance alliance : Alliance.values()) {
      double sign = alliance == Alliance.BLUE ? 1 : -1;
      for (double[] location : new double[][] {
          {61,-48,0}, {60,57,90}, {54,24,0}, {24,-58,270},
          {12.75,40,270}, {29,-42,90}, {29,42,270}, {44,0,180}}) {
        for (boolean left : new boolean[] {true,false}) {
          FakeDrive drive = new FakeDrive();
          drive.pose = new Pose(location[0]*sign,location[1]*sign,
              Math.toRadians((location[2]+(alliance==Alliance.RED?180:0))%360));
          Pose initial = drive.pose;
          BumperNavigation waypointNav = new BumperNavigation(drive,new HiveAutoRoute(alliance),1.5,8);
          waypointNav.update(left,!left,false,false,true,0);
          if (waypointNav.isActive()) { assertSame(initial,drive.lastFrom); }
          double time = 0;
          while (waypointNav.isActive() && time < 2) {
            drive.pose=drive.target;
            waypointNav.update(false,false,false,false,true,time+=.1);
            if (waypointNav.isActive()) { assertSame(drive.pose,drive.lastFrom); }
          }
          assertFalse(waypointNav.isActive());
          assertEquals(16*sign,drive.pose.getX(),1e-9);
          assertEquals((left?-45:45)*sign,drive.pose.getY(),1e-9);
        }
      }
    }
  }

  @Test public void repeatedBumperMovesAfterManualDrivingUseNewPoseAndNewTimeout() {
    for (Alliance alliance : Alliance.values()) {
      double sign = alliance==Alliance.BLUE?1:-1;
      FakeDrive drive = new FakeDrive();
      BumperNavigation waypointNav = new BumperNavigation(drive,new HiveAutoRoute(alliance),1.5,8);
      double now=0;
      for (int move=0;move<4;move++) {
        drive.pose=new Pose(54*sign,(move%2==0?24:-24)*sign,.3);
        Pose actual=drive.pose;
        boolean left=move%2==0;
        waypointNav.update(false,false,true,false,true,now+=10); // Manual movement between requests.
        waypointNav.update(left,!left,false,false,true,now+=.1);
        assertTrue(waypointNav.isActive());
        assertSame(actual,drive.lastFrom);
        for (int leg=0;waypointNav.isActive()&&leg<10;leg++) {
          drive.pose=drive.target;
          waypointNav.update(false,false,false,false,true,now+=.1);
        }
        assertFalse(waypointNav.isActive());
        assertEquals("ARRIVED",waypointNav.getStatus());
        assertEquals((left?-45:45)*sign,drive.pose.getY(),1e-9);
      }
    }
  }

  @Test public void aRouteCanRestartFromCurrentPoseAfterTimeout() {
    io.pose=new Pose(60,57,Math.PI/2);
    BumperNavigation waypointNav=new BumperNavigation(io,new HiveAutoRoute(Alliance.BLUE),1.5,8);
    waypointNav.update(true,false,false,false,true,0);
    waypointNav.update(false,false,false,false,true,8);
    assertFalse(waypointNav.isActive()); assertEquals("TIMED OUT",waypointNav.getStatus());
    io.pose=new Pose(54,24,.7);
    waypointNav.update(false,true,false,false,true,20);
    assertTrue(waypointNav.isActive()); assertSame(io.pose,io.lastFrom);
  }

  @Test public void selectedAllianceDestinationsStayFixedOnEitherFieldHalfAndCenter() {
    for (Alliance alliance : Alliance.values()) {
      for (double x : new double[] {-54,0,54}) {
        for (boolean left : new boolean[] {true,false}) {
          FakeDrive drive=new FakeDrive(); drive.pose=new Pose(x,0,.7);
          BumperNavigation selected=new BumperNavigation(drive,new HiveAutoRoute(alliance),1.5,8);
          double sign=alliance==Alliance.BLUE?1:-1;
          assertEquals(16*sign,selected.getDestination(left).getX(),0);
          assertEquals((left?-45:45)*sign,selected.getDestination(left).getY(),0);
          selected.update(left,!left,false,false,true,0);
          for(int leg=0;selected.isActive()&&leg<10;leg++) {
            drive.pose=drive.target;
            selected.update(false,false,false,false,true,(leg+1)*.1);
          }
          assertEquals("ARRIVED",selected.getStatus());
          assertEquals(16*sign,drive.pose.getX(),0);
          assertEquals((left?-45:45)*sign,drive.pose.getY(),0);
        }
      }
    }
  }

  @Test public void completedSegmentsGetFreshBudgetForLongTrips() {
    for (Alliance alliance : Alliance.values()) {
      double sign=alliance==Alliance.BLUE?1:-1;
      FakeDrive drive=new FakeDrive(); drive.pose=new Pose(54*sign,24*sign,0);
      BumperNavigation route=new BumperNavigation(drive,new HiveAutoRoute(alliance),1.5,8);
      route.update(true,false,false,false,true,0);
      double now=0;
      while(route.isActive()&&now<50) {
        now+=6; // Every segment succeeds within 8s; the full route takes longer.
        drive.pose=drive.target;
        route.update(false,false,false,false,true,now);
      }
      assertTrue(now>8);
      assertEquals("ARRIVED",route.getStatus());
    }
  }

  @Test public void crossFieldBumperSegmentsUseOuterYBeforeChangingXSides() {
    for(Alliance alliance:Alliance.values()) {
      for(boolean left:new boolean[]{true,false}) {
        FakeDrive drive=new FakeDrive();
        double sign=alliance==Alliance.BLUE?1:-1;
        drive.pose=new Pose(-54*sign,16*sign,.2);
        BumperNavigation route=new BumperNavigation(drive,new HiveAutoRoute(alliance),1.5,8);
        route.update(left,!left,false,false,true,0);
        int crossFieldSegments=0;
        double now=0;
        while(route.isActive()&&now<2) {
          if(drive.lastFrom.getX()*drive.target.getX()<0) {
            crossFieldSegments++;
            assertEquals((left?-51:51)*sign,drive.lastFrom.getY(),0);
            assertEquals(drive.lastFrom.getY(),drive.target.getY(),0);
          }
          drive.pose=drive.target;
          route.update(false,false,false,false,true,now+=.1);
        }
        assertEquals("ARRIVED",route.getStatus());
        assertEquals(1,crossFieldSegments);
      }
    }
  }

  @Test public void atFinalPositionWithWrongHeadingTurnsWithoutCorridorDetour() {
    for(Alliance alliance:Alliance.values()) {
      for(boolean left:new boolean[]{true,false}) {
        FakeDrive drive=new FakeDrive();
        BumperNavigation route=new BumperNavigation(drive,new HiveAutoRoute(alliance),1.5,8);
        org.firstinspires.ftc.teamcode.navigation.Waypoint end=route.getDestination(left);
        drive.pose=new Pose(end.getX(),end.getY(),Math.toRadians(end.getHeadingDegrees()+90));
        route.update(left,!left,false,false,true,0);
        assertEquals(1,drive.starts);
        assertEquals(end.getX(),drive.target.getX(),0);
        assertEquals(end.getY(),drive.target.getY(),0);
        assertEquals(Math.toRadians(end.getHeadingDegrees()),drive.target.getHeading(),1e-9);
        drive.pose=drive.target;
        route.update(false,false,false,false,true,.1);
        assertEquals("ARRIVED",route.getStatus());
      }
    }
  }

  @Test public void sixInchesShortCannotCountAsCurrentArrival() {
    FakeDrive drive=new FakeDrive(); drive.pose=new Pose(44,-51,Math.PI/2);
    BumperNavigation route=new BumperNavigation(drive,new HiveAutoRoute(Alliance.BLUE),1.5,8);
    route.update(true,false,false,false,true,0);
    drive.pose=new Pose(16,-39,Math.PI/2);
    route.update(false,false,false,false,true,.1);
    assertTrue(route.isActive());
    assertFalse(route.getStatus().contains("ARRIVED"));
    assertNull(route.getLastArrivalPose());
  }

  @Test public void arrivalMessageRechecksLivePoseAndKeepsCompletionSnapshot() {
    FakeDrive drive=new FakeDrive(); drive.pose=new Pose(44,-51,Math.PI/2);
    BumperNavigation route=new BumperNavigation(drive,new HiveAutoRoute(Alliance.BLUE),1.5,8);
    route.update(true,false,false,false,true,0);
    drive.pose=new Pose(16,-45,Math.PI/2);
    route.update(false,false,false,false,true,.1);
    assertEquals("ARRIVED",route.getStatus());
    int starts=drive.starts;
    drive.pose=new Pose(16,-39,Math.PI/2); // A pose correction or movement after completion.
    // Telemetry must reflect the new pose even before the next navigation update.
    assertTrue(route.getStatus().startsWith("OFF TARGET"));
    assertTrue(route.getStatus().contains("6.0 in"));
    assertEquals(-45,route.getLastArrivalPose().getY(),0);
    assertEquals(-45,route.getLastArrivalTarget().getY(),0);
    assertFalse(route.isActive()); assertEquals(starts,drive.starts);
    assertNotSame(drive.pose,route.getLastArrivalPose());
    assertNotSame(route.getLastArrivalPose(),route.getLastArrivalPose());
    drive.pose=new Pose(16,-45,Math.PI/2);
    assertEquals("ARRIVED",route.getStatus());
  }

  @Test public void alreadyAtTargetStatusAlsoStopsClaimingArrivalAfterPoseChanges() {
    FakeDrive drive=new FakeDrive(); drive.pose=new Pose(16,-45,Math.PI/2);
    BumperNavigation route=new BumperNavigation(drive,new HiveAutoRoute(Alliance.BLUE),1.5,8);
    route.update(true,false,false,false,true,0);
    assertEquals("ALREADY AT TARGET",route.getStatus());
    assertEquals(0,drive.starts);
    drive.pose=new Pose(16,-45,0);
    assertTrue(route.getStatus().startsWith("OFF TARGET"));
    assertEquals(0,drive.starts);
    drive.ready=false;
    assertTrue(route.getStatus().startsWith("POSE UNAVAILABLE"));
  }

  @Test public void officialAxesBumperTripsFromPickupParkAndOtherHalfAvoidNominalFrame() {
    org.firstinspires.ftc.teamcode.navigation.BiobuzzFieldMap field =
        new org.firstinspires.ftc.teamcode.navigation.BiobuzzFieldMap(18,18);
    double radius=Math.hypot(9,9);
    for(Alliance alliance:Alliance.values()) {
      double sign=alliance==Alliance.BLUE?1:-1;
      for(double[] location:new double[][]{{61,-48,0},{60,57,90},{58.43,24,0},
          {24,-58.43,-90},{16,45,-90},{16,-45,90},{44,0,0},{-54,0,0}}) {
        for(boolean left:new boolean[]{true,false}) {
          FakeDrive drive=new FakeDrive();
          drive.pose=new Pose(location[0]*sign,location[1]*sign,
              Math.toRadians(location[2]+(alliance==Alliance.RED?180:0)));
          BumperNavigation route=new BumperNavigation(drive,new HiveAutoRoute(alliance),1.5,8);
          route.update(left,!left,false,false,true,0);
          double now=0;
          while(route.isActive()&&now<3) {
            Pose from=drive.lastFrom, to=drive.target;
            double turn=Math.atan2(Math.sin(to.getHeading()-from.getHeading()),
                Math.cos(to.getHeading()-from.getHeading()));
            for(int sample=0;sample<=100;sample++) {
              double t=sample/100.0;
              double x=from.getX()+t*(to.getX()-from.getX());
              double y=from.getY()+t*(to.getY()-from.getY());
              org.firstinspires.ftc.teamcode.navigation.Waypoint p=
                  new org.firstinspires.ftc.teamcode.navigation.Waypoint(x,y,
                      Math.toDegrees(from.getHeading()+t*turn));
              assertTrue("Bumper footprint outside field",field.footprintInsideField(p));
              assertFalse("Bumper corridor crosses nominal hive frame",x>-49.46/2-radius
                  &&x<49.46/2+radius&&y>-38.95/2-radius&&y<38.95/2+radius);
            }
            drive.pose=drive.target;
            route.update(false,false,false,false,true,now+=.1);
          }
          assertFalse(route.isActive());
          assertEquals(16*sign,drive.pose.getX(),1e-9);
          assertEquals((left?-45:45)*sign,drive.pose.getY(),1e-9);
        }
      }
    }
  }
}
