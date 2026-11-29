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
  private final BumperNavigation nav=new BumperNavigation(io,29,42,29,-42,1.5,8);
  private void update(boolean left, boolean right, boolean driver, boolean reset, boolean field, double time) {
    nav.update(left,right,driver,reset,field,time);
  }
  @Test public void targetsMatchPulledBumpersAndHoldInitialHeading() {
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

  @Test public void parkedBlueRobotStartsAtMeasuredPoseWithoutReturningToPark() {
    io.pose = new Pose(61,-48,0);
    BumperNavigation waypointNav = new BumperNavigation(io, new HiveAutoRoute(Alliance.BLUE), 1.5, 8);
    waypointNav.update(true,false,false,false,true,0);
    assertTrue(waypointNav.isActive());
    assertSame(io.pose, io.lastFrom);
    assertEquals(29, io.target.getX(), 0);
    assertEquals(-42, io.target.getY(), 0);
    assertEquals(Math.PI / 2, io.target.getHeading(), 1e-9);
    io.pose = new Pose(29,-42,0);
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
        assertEquals(29*sign, drive.pose.getX(), 0);
        assertEquals((left ? -42 : 42)*sign, drive.pose.getY(), 0);
      }
    }
  }
}
