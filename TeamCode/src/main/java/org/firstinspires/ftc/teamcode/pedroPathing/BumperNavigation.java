package org.firstinspires.ftc.teamcode.pedroPathing;

import com.pedropathing.follower.Follower;
import com.pedropathing.geometry.BezierLine;
import com.pedropathing.geometry.Pose;
import com.pedropathing.paths.Path;
import com.pedropathing.ftc.localization.localizers.PinpointLocalizer;
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import org.firstinspires.ftc.teamcode.config.RobotConfig;

/** One-shot bumper routes; field pose required, driver/reset/fault cancellation is immediate. */
public final class BumperNavigation {
  interface DriveIO {
    void updatePose();
    Pose getPose();
    boolean ready();
    void start(Pose from, Pose target);
    void update();
    void cancel();
  }
  private final DriveIO io;
  private final double leftX, leftY, rightX, rightY, tolerance, timeout;
  private boolean active, previousLeft, previousRight;
  private Pose target;
  private double started;
  private String status = "IDLE";

  public BumperNavigation(Follower follower, PushTunaFinal manual) {
    this(new DriveIO() {
      private final GoBildaPinpointDriver pinpoint =
          ((PinpointLocalizer) follower.getPoseTracker().getLocalizer()).getPinpoint();
      public void updatePose() { follower.updatePose(); }
      public Pose getPose() { return follower.getPose(); }
      public boolean ready() { return pinpoint.getDeviceStatus() == GoBildaPinpointDriver.DeviceStatus.READY; }
      public void start(Pose from, Pose to) {
        manual.reset();
        Path path = new Path(new BezierLine(from, to));
        path.setConstantHeadingInterpolation(from.getHeading());
        follower.followPath(path, true);
      }
      public void update() { follower.update(); }
      public void cancel() { manual.reset(); }
    }, RobotConfig.TeleTourney.LEFT_BUMPER_TARGET_X_INCHES,
        RobotConfig.TeleTourney.LEFT_BUMPER_TARGET_Y_INCHES,
        RobotConfig.TeleTourney.RIGHT_BUMPER_TARGET_X_INCHES,
        RobotConfig.TeleTourney.RIGHT_BUMPER_TARGET_Y_INCHES,
        RobotConfig.TeleTourney.BUMPER_NAV_ARRIVE_INCHES,
        RobotConfig.TeleTourney.BUMPER_NAV_TIMEOUT_SECONDS);
  }

  BumperNavigation(DriveIO io, double leftX, double leftY, double rightX, double rightY,
      double tolerance, double timeout) {
    for (double value : new double[] {leftX, leftY, rightX, rightY}) {
      if (!Double.isFinite(value) || Math.abs(value) > 72) {
        throw new IllegalArgumentException("Bumper target outside field");
      }
    }
    if (!Double.isFinite(tolerance) || tolerance <= 0 || !Double.isFinite(timeout) || timeout <= 0) {
      throw new IllegalArgumentException("Invalid navigation limits");
    }
    this.io = io; this.leftX = leftX; this.leftY = leftY; this.rightX = rightX; this.rightY = rightY;
    this.tolerance = tolerance; this.timeout = timeout;
  }

  public void update(boolean left, boolean right, boolean driverActive, boolean resetBusy,
      boolean fieldFrameKnown, double now) {
    boolean pressed = (left && !previousLeft) || (right && !previousRight);
    previousLeft = left; previousRight = right;
    io.updatePose();
    Pose pose = io.getPose();
    if (active) {
      if (driverActive) { finish("CANCELLED: driver input"); return; }
      if (resetBusy) { finish("CANCELLED: A pose reset"); return; }
      if (!fieldFrameKnown || !io.ready() || !finite(pose)) { finish("ABORTED: invalid field pose / Pinpoint"); return; }
      if (!Double.isFinite(now) || now < started || now - started >= timeout) { finish("TIMED OUT"); return; }
      io.update();
      pose = io.getPose();
      // Check again after updating hardware: an in-flight sensor fault must not count as arrival.
      if (!io.ready() || !finite(pose)) { finish("ABORTED: invalid field pose / Pinpoint"); return; }
      double error = Math.hypot(target.getX() - pose.getX(), target.getY() - pose.getY());
      if (error <= tolerance) { finish("ARRIVED"); }
      else { status = String.format("Driving to (%.0f, %.0f), %.1f in away", target.getX(), target.getY(), error); }
      return;
    }
    if (!pressed) { return; }
    if (left && right) { status = "NOT STARTED: both bumpers held"; return; }
    if (!fieldFrameKnown) { status = "NOT STARTED: establish field pose with A or use TeleOpTourney"; return; }
    if (resetBusy) { status = "NOT STARTED: A pose reset"; return; }
    if (driverActive) { status = "NOT STARTED: release sticks/triggers"; return; }
    if (!io.ready() || !finite(pose) || !Double.isFinite(now)) { status = "NOT STARTED: invalid field pose / Pinpoint"; return; }
    target = new Pose(left ? leftX : rightX, left ? leftY : rightY, pose.getHeading());
    if (Math.hypot(target.getX() - pose.getX(), target.getY() - pose.getY()) <= tolerance) {
      status = "ALREADY AT TARGET"; return;
    }
    io.start(new Pose(pose.getX(), pose.getY(), pose.getHeading()), target);
    active = true; started = now;
    status = String.format("Driving to (%.0f, %.0f)", target.getX(), target.getY());
  }
  private void finish(String reason) { io.cancel(); active = false; status = reason; }
  public boolean isActive() { return active; }
  public String getStatus() { return status; }
  private static boolean finite(Pose p) {
    return p != null && Double.isFinite(p.getX()) && Double.isFinite(p.getY()) && Double.isFinite(p.getHeading())
        && Math.abs(p.getX()) <= 72 && Math.abs(p.getY()) <= 72;
  }
}
