package org.firstinspires.ftc.teamcode.pedroPathing;
import static org.junit.Assert.*;
import com.pedropathing.geometry.Pose;
import org.junit.Test;
public final class BumperNavigationTest {
  private static final class FakeDrive implements BumperNavigation.DriveIO {
    Pose pose = new Pose(0,0,.4), target;
    boolean ready = true, faultDuringUpdate;
    int starts, cancels, updates;
    public void updatePose() {}
    public Pose getPose() { return pose; }
    public boolean ready() { return ready; }
    public void start(Pose from, Pose to) { target=to; starts++; }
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
}
