package org.firstinspires.ftc.teamcode.pedroPathing;

import org.firstinspires.ftc.teamcode.localization.FieldHeading;
import com.pedropathing.follower.Follower;
import com.pedropathing.geometry.BezierLine;
import com.pedropathing.geometry.Pose;
import com.pedropathing.paths.Path;
import com.pedropathing.ftc.localization.localizers.PinpointLocalizer;
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import java.util.ArrayList;
import java.util.Arrays;
import java.util.List;
import org.firstinspires.ftc.teamcode.config.RobotConfig;
import org.firstinspires.ftc.teamcode.navigation.HiveAutoRoute;
import org.firstinspires.ftc.teamcode.navigation.Waypoint;
import org.firstinspires.ftc.teamcode.navigation.BiobuzzFieldMap.Alliance;

/** Bumper waypoint navigation from the measured field pose; driver/reset/fault cancels immediately. */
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
  private final HiveAutoRoute fixedRoute;
  private final List<Waypoint> directLeft, directRight;
  private final double tolerance, timeout;
  private final boolean waypointHeadings;
  private boolean active, previousLeft, previousRight;
  private List<Waypoint> activeRoute;
  private int waypointIndex;
  private Pose target;
  private Pose arrivalPose, arrivalTarget;
  private boolean showLiveArrival;
  private double started;
  private String status = "IDLE";

  /** Infer alliance from the known current field half each time a bumper is pressed. */
  public BumperNavigation(Follower follower, PushTunaFinal manual) {
    this(follower, manual, null);
  }

  public BumperNavigation(Follower follower, PushTunaFinal manual, Alliance alliance) {
    this(driveIO(follower, manual), alliance == null ? null : new HiveAutoRoute(alliance),
        RobotConfig.TeleTourney.BUMPER_NAV_ARRIVE_INCHES,
        RobotConfig.TeleTourney.BUMPER_NAV_TIMEOUT_SECONDS);
  }

  private static DriveIO driveIO(Follower follower, PushTunaFinal manual) {
    return new DriveIO() {
      private final GoBildaPinpointDriver pinpoint =
          ((PinpointLocalizer) follower.getPoseTracker().getLocalizer()).getPinpoint();
      public void updatePose() { follower.updatePose(); }
      public Pose getPose() { return follower.getPose(); }
      public boolean ready() { return pinpoint.getDeviceStatus() == GoBildaPinpointDriver.DeviceStatus.READY; }
      public void start(Pose from, Pose to) {
        manual.reset();
        // from is measured odometry, never an assumed waypoint or a forced pose reset.
        if (Math.hypot(to.getX() - from.getX(), to.getY() - from.getY()) < 0.1) {
          follower.holdPoint(to, false);
        } else {
          Path path = new Path(new BezierLine(from, to));
          path.setLinearHeadingInterpolation(from.getHeading(), to.getHeading());
          follower.followPath(path, true);
        }
      }
      public void update() { follower.update(); }
      public void cancel() { manual.reset(); }
    };
  }

  BumperNavigation(DriveIO io, HiveAutoRoute route, double tolerance, double timeout) {
    this(io, route, null, null, tolerance, timeout, true);
  }

  /** Retain the direct-target adapter and its constant-heading behavior for existing callers. */
  BumperNavigation(DriveIO io, double leftX, double leftY, double rightX, double rightY,
      double tolerance, double timeout) {
    this(io, null, Arrays.asList(new Waypoint(leftX, leftY, 0)),
        Arrays.asList(new Waypoint(rightX, rightY, 0)), tolerance, timeout, false);
  }

  private BumperNavigation(DriveIO io, HiveAutoRoute route, List<Waypoint> left, List<Waypoint> right,
      double tolerance, double timeout, boolean headings) {
    if (!Double.isFinite(tolerance) || tolerance <= 0 || !Double.isFinite(timeout) || timeout <= 0) {
      throw new IllegalArgumentException("Invalid navigation limits");
    }
    if (left != null) { validate(left); validate(right); }
    if (route != null) { validate(route.leftHiveApproach()); validate(route.rightHiveApproach()); }
    this.io = io; fixedRoute = route; directLeft = left; directRight = right;
    this.tolerance = tolerance; this.timeout = timeout; waypointHeadings = headings;
  }

  private static void validate(List<Waypoint> points) {
    if (points == null || points.isEmpty()) { throw new IllegalArgumentException("Empty bumper route"); }
    for (Waypoint p : points) {
      if (!finite(toPose(p))) { throw new IllegalArgumentException("Bumper target outside field"); }
    }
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
      io.update(); pose = io.getPose();
      if (!io.ready() || !finite(pose)) { finish("ABORTED: invalid field pose / Pinpoint"); return; }
      if (arrived(pose, target)) {
        waypointIndex++;
        startNext(pose, false, now);
      } else {
        double headingError = Math.toDegrees(Math.atan2(Math.sin(target.getHeading()-pose.getHeading()),
            Math.cos(target.getHeading()-pose.getHeading())));
        status = String.format("Waypoint %d/%d (%.0f, %.0f), %.1f in / %.1f deg away; %.1fs left",
            waypointIndex + 1, activeRoute.size(), target.getX(), target.getY(),
            Math.hypot(target.getX() - pose.getX(), target.getY() - pose.getY()),
            headingError, Math.max(0,timeout-(now-started)));
      }
      return;
    }
    if (!pressed) { return; }
    showLiveArrival = false;
    if (left && right) { status = "NOT STARTED: both bumpers held"; return; }
    if (!fieldFrameKnown) { status = "NOT STARTED: establish field pose with A or use TeleOpTourney"; return; }
    if (resetBusy) { status = "NOT STARTED: A pose reset"; return; }
    if (driverActive) { status = "NOT STARTED: release sticks/triggers"; return; }
    if (!io.ready() || !finite(pose) || !Double.isFinite(now)) { status = "NOT STARTED: invalid field pose / Pinpoint"; return; }

    List<Waypoint> approach = approach(left, pose);
    if (arrived(pose, targetPose(approach.get(approach.size() - 1), pose))) {
      recordArrival(pose,targetPose(approach.get(approach.size()-1),pose));
      status = "ALREADY AT TARGET"; return;
    }
    activeRoute = new ArrayList<>();
    Waypoint destination = approach.get(approach.size()-1);
    if (Math.hypot(destination.getX()-pose.getX(),destination.getY()-pose.getY()) <= tolerance) {
      // At the final XY: turn in place rather than leaving for a corridor detour.
      activeRoute.add(destination);
    } else {
      if (waypointHeadings && !arrived(pose, targetPose(approach.get(0), pose))) {
        // First reach the current side's outer X lane, then the approach Y lane.
        // Cross to the destination side only at that outer Y, before final approach.
        double lane = Math.abs(approach.get(0).getX());
        double corridorX = pose.getX() < 0 ? -lane
            : pose.getX() > 0 ? lane : approach.get(0).getX();
        activeRoute.add(new Waypoint(corridorX, pose.getY(), FieldHeading.fromRadians(pose.getHeading())));
        activeRoute.add(new Waypoint(corridorX, approach.get(0).getY(), FieldHeading.fromRadians(pose.getHeading())));
      }
      activeRoute.addAll(approach);
    }
    waypointIndex = 0; started = now; active = true;
    startNext(pose, true, now);
  }

  private void startNext(Pose pose, boolean initial, double now) {
    while (waypointIndex < activeRoute.size()) {
      target = targetPose(activeRoute.get(waypointIndex), pose);
      if (!arrived(pose, target)) {
        // Each segment has its own budget; a completed segment must not consume
        // the time needed for later corridor travel and the final heading turn.
        started = now;
        io.start(pose, target);
        status = String.format("Driving to waypoint %d/%d", waypointIndex + 1, activeRoute.size());
        return;
      }
      waypointIndex++;
    }
    finish(initial ? "ALREADY AT TARGET" : "ARRIVED");
  }

  private Pose targetPose(Waypoint point, Pose from) {
    return new Pose(point.getX(), point.getY(), waypointHeadings
        ? Math.toRadians(point.getHeadingDegrees()) : from.getHeading());
  }
  private boolean arrived(Pose from, Pose to) {
    double angle = to.getHeading() - from.getHeading();
    return Math.hypot(to.getX() - from.getX(), to.getY() - from.getY()) <= tolerance
        && (!waypointHeadings || Math.abs(Math.atan2(Math.sin(angle), Math.cos(angle))) <= Math.toRadians(5));
  }
  private static Pose toPose(Waypoint p) { return new Pose(p.getX(), p.getY(), Math.toRadians(p.getHeadingDegrees())); }
  private void finish(String reason) {
    showLiveArrival = "ARRIVED".equals(reason) || "ALREADY AT TARGET".equals(reason);
    if (showLiveArrival) { recordArrival(io.getPose(),target); }
    // Capture the completed pose before returning control to manual driving.
    io.cancel(); active = false; activeRoute = null; status = reason;
  }
  private void recordArrival(Pose pose,Pose destination) {
    arrivalPose = copy(pose); arrivalTarget = copy(destination); showLiveArrival = true;
  }
  private static Pose copy(Pose pose) {
    return pose == null ? null : new Pose(pose.getX(),pose.getY(),pose.getHeading());
  }
  public boolean isActive() { return active; }
  public String getStatus() {
    if (showLiveArrival && arrivalTarget != null) {
      Pose current = io.getPose();
      if (!io.ready() || !finite(current)) { return "POSE UNAVAILABLE: previous move arrived"; }
      if (!arrived(current,arrivalTarget)) {
        double error = FieldHeading.fromRadians(arrivalTarget.getHeading()-current.getHeading());
        return String.format("OFF TARGET: previous move arrived; now %.1f in / %.1f deg away",
            Math.hypot(arrivalTarget.getX()-current.getX(),arrivalTarget.getY()-current.getY()),error);
      }
    }
    return status;
  }
  public Pose getLastArrivalPose() { return copy(arrivalPose); }
  public Pose getLastArrivalTarget() { return copy(arrivalTarget); }
  /** Operator-visible destinations use exactly the same route selection as a bumper press. */
  public Waypoint getDestination(boolean left) {
    List<Waypoint> points = approach(left, io.getPose());
    return points.get(points.size()-1);
  }
  private List<Waypoint> approach(boolean left, Pose pose) {
    if (directLeft != null) { return left ? directLeft : directRight; }
    HiveAutoRoute route = fixedRoute != null ? fixedRoute
        : new HiveAutoRoute(pose != null && pose.getX() < 0 ? Alliance.RED : Alliance.BLUE);
    return left ? route.leftHiveApproach() : route.rightHiveApproach();
  }
  private static boolean finite(Pose p) {
    return p != null && Double.isFinite(p.getX()) && Double.isFinite(p.getY())
        && Double.isFinite(p.getHeading()) && Math.abs(p.getX()) <= 72 && Math.abs(p.getY()) <= 72;
  }
}
