
package org.firstinspires.ftc.teamcode.pedroPathing;

import com.pedropathing.follower.Follower;
import com.pedropathing.geometry.BezierLine;
import com.pedropathing.geometry.Pose;
import com.pedropathing.paths.Path;
import com.pedropathing.ftc.localization.localizers.PinpointLocalizer;
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;

import java.util.ArrayList;
import java.util.List;

import org.firstinspires.ftc.teamcode.config.RobotConfig;
import org.firstinspires.ftc.teamcode.navigation.HiveAutoRoute;
import org.firstinspires.ftc.teamcode.navigation.Waypoint;
import org.firstinspires.ftc.teamcode.navigation.BiobuzzFieldMap.Alliance;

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

  private final List<Waypoint> leftRoute;
  private final List<Waypoint> rightRoute;

  private final double leftX, leftY, rightX, rightY;
  private final double tolerance, timeout;

  private boolean active, previousLeft, previousRight;

  private List<Waypoint> activeRoute;
  private int waypointIndex;

  private Pose target;
  private double started;

  private String status = "IDLE";

  public BumperNavigation(
          Follower follower,
          PushTunaFinal manual,
          Alliance alliance) {

    this(new DriveIO() {

           private final GoBildaPinpointDriver pinpoint =
                   ((PinpointLocalizer) follower.getPoseTracker()
                           .getLocalizer()).getPinpoint();

           public void updatePose() {
             follower.updatePose();
           }

           public Pose getPose() {
             return follower.getPose();
           }

           public boolean ready() {
             return pinpoint.getDeviceStatus()
                     == GoBildaPinpointDriver.DeviceStatus.READY;
           }

           public void start(Pose from, Pose to) {
             manual.reset();

             // Force the robot's estimated position to waypoint 1.
             follower.setPose(from);

             Path path = new Path(new BezierLine(from, to));
             path.setConstantHeadingInterpolation(to.getHeading());

             follower.followPath(path, true);
           }

           public void update() {
             follower.update();
           }

           public void cancel() {
             manual.reset();
           }

         },
            new HiveAutoRoute(alliance),
            RobotConfig.TeleTourney.LEFT_BUMPER_TARGET_X_INCHES,
            RobotConfig.TeleTourney.LEFT_BUMPER_TARGET_Y_INCHES,
            RobotConfig.TeleTourney.RIGHT_BUMPER_TARGET_X_INCHES,
            RobotConfig.TeleTourney.RIGHT_BUMPER_TARGET_Y_INCHES,
            RobotConfig.TeleTourney.BUMPER_NAV_ARRIVE_INCHES,
            RobotConfig.TeleTourney.BUMPER_NAV_TIMEOUT_SECONDS);
  }

  BumperNavigation(
          DriveIO io,
          HiveAutoRoute route,
          double leftX,
          double leftY,
          double rightX,
          double rightY,
          double tolerance,
          double timeout) {

    this.io = io;

    this.leftX = leftX;
    this.leftY = leftY;
    this.rightX = rightX;
    this.rightY = rightY;

    this.tolerance = tolerance;
    this.timeout = timeout;

    this.leftRoute = route.leftHiveApproach();
    this.rightRoute = route.rightHiveApproach();

    for (double value : new double[] {
            leftX, leftY, rightX, rightY}) {

      if (!Double.isFinite(value) || Math.abs(value) > 72) {
        throw new IllegalArgumentException(
                "Bumper target outside field"
        );
      }
    }

    if (!Double.isFinite(tolerance) || tolerance <= 0
            || !Double.isFinite(timeout) || timeout <= 0) {
      throw new IllegalArgumentException(
              "Invalid navigation limits"
      );
    }
  }

  private List<Waypoint> buildRoute(
          List<Waypoint> approach,
          double finalX,
          double finalY) {

    List<Waypoint> route = new ArrayList<>(approach);

    Waypoint last = route.get(route.size() - 1);

    route.add(new Waypoint(
            finalX,
            finalY,
            last.getHeadingDegrees()
    ));

    return route;
  }

  private Pose toPose(Waypoint waypoint) {
    return new Pose(
            waypoint.getX(),
            waypoint.getY(),
            Math.toRadians(waypoint.getHeadingDegrees())
    );
  }

  public void update(
          boolean left,
          boolean right,
          boolean driverActive,
          boolean resetBusy,
          boolean fieldFrameKnown,
          double now) {

    boolean pressed =
            (left && !previousLeft) || (right && !previousRight);

    previousLeft = left;
    previousRight = right;

    io.updatePose();
    Pose pose = io.getPose();

    if (active) {

      if (driverActive) {
        finish("CANCELLED: driver input");
        return;
      }

      if (resetBusy) {
        finish("CANCELLED: A pose reset");
        return;
      }

      if (!fieldFrameKnown || !io.ready() || !finite(pose)) {
        finish("ABORTED: invalid field pose / Pinpoint");
        return;
      }

      if (!Double.isFinite(now) || now < started
              || now - started >= timeout) {
        finish("TIMED OUT");
        return;
      }

      io.update();
      pose = io.getPose();

      if (!io.ready() || !finite(pose)) {
        finish("ABORTED: invalid field pose / Pinpoint");
        return;
      }

      double error = Math.hypot(
              target.getX() - pose.getX(),
              target.getY() - pose.getY()
      );

      if (error <= tolerance) {

        if (waypointIndex + 1 < activeRoute.size()) {

          waypointIndex++;

          target = toPose(activeRoute.get(waypointIndex));

          io.start(pose, target);

          status = String.format(
                  "Driving to waypoint %d/%d",
                  waypointIndex + 1,
                  activeRoute.size()
          );

        } else {
          finish("ARRIVED");
        }

      } else {
        status = String.format(
                "Driving to waypoint %d/%d, %.1f in away",
                waypointIndex + 1,
                activeRoute.size(),
                error
        );
      }

      return;
    }

    if (!pressed) return;

    if (left && right) {
      status = "NOT STARTED: both bumpers held";
      return;
    }

    if (!fieldFrameKnown) {
      status = "NOT STARTED: establish field pose with A or use TeleOpTourney";
      return;
    }

    if (resetBusy) {
      status = "NOT STARTED: A pose reset";
      return;
    }

    if (driverActive) {
      status = "NOT STARTED: release sticks/triggers";
      return;
    }

    if (!io.ready() || !finite(pose) || !Double.isFinite(now)) {
      status = "NOT STARTED: invalid field pose / Pinpoint";
      return;
    }

    // LEFT BUMPER ONLY calls leftHiveApproach().
    // RIGHT BUMPER ONLY calls rightHiveApproach().
    activeRoute = left ? leftRoute : rightRoute;

// Assume the robot is already at waypoint 1.
    waypointIndex = 1;

    Pose startPose = toPose(activeRoute.get(0));
    target = toPose(activeRoute.get(1));

// Navigate directly from waypoint 1 to waypoint 2.
    io.start(startPose, target);

    active = true;
    started = now;

    status = String.format(
            "Driving to waypoint 1/%d",
            activeRoute.size()
    );
  }

  private void finish(String reason) {
    io.cancel();
    active = false;
    activeRoute = null;
    status = reason;
  }

  public boolean isActive() {
    return active;
  }

  public String getStatus() {
    return status;
  }

  private static boolean finite(Pose p) {
    return p != null
            && Double.isFinite(p.getX())
            && Double.isFinite(p.getY())
            && Double.isFinite(p.getHeading())
            && Math.abs(p.getX()) <= 72
            && Math.abs(p.getY()) <= 72;
  }
}
