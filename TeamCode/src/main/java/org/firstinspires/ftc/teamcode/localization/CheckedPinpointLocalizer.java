package org.firstinspires.ftc.teamcode.localization;

import com.pedropathing.ftc.localization.constants.PinpointConstants;
import com.pedropathing.ftc.localization.localizers.PinpointLocalizer;
import com.pedropathing.geometry.Pose;
import com.pedropathing.geometry.PedroCoordinates;
import com.pedropathing.ftc.PoseConverter;
import com.pedropathing.math.Vector;
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.robotcore.hardware.HardwareMap;
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;

/** Rejects bad sensor updates before Pedro can calculate motor powers from them. */
public final class CheckedPinpointLocalizer extends PinpointLocalizer {
  private boolean checksEnabled;
  private Pose checkedPose, checkedVelocity;
  private double totalHeading;
  public static final class ReadFailure extends RuntimeException {
    ReadFailure(String reason, Throwable cause) { super(reason, cause); }
  }

  public CheckedPinpointLocalizer(HardwareMap map, PinpointConstants constants) { super(map, constants); }
  public void enableChecks() { checksEnabled = true; }

  @Override public void setPose(Pose pose) {
    super.setPose(pose);
    checkedPose = pose;
    checkedVelocity = new Pose();
  }
  @Override public Pose getPose() { return checkedPose == null ? super.getPose() : checkedPose; }
  @Override public Pose getVelocity() { return checkedVelocity == null ? new Pose() : checkedVelocity; }
  @Override public Vector getVelocityVector() { return getVelocity().getAsVector(); }
  @Override public double getTotalHeading() { return totalHeading; }

  @Override public void update() {
    try {
      getPinpoint().update();
      Pose p = PoseConverter.pose2DToPose(getPinpoint().getPosition(), PedroCoordinates.INSTANCE);
      Pose v = new Pose(getPinpoint().getVelX(DistanceUnit.INCH), getPinpoint().getVelY(DistanceUnit.INCH),
          getPinpoint().getHeadingVelocity(AngleUnit.RADIANS.getUnnormalized()));
      if (checksEnabled && (getPinpoint().getDeviceStatus() != GoBildaPinpointDriver.DeviceStatus.READY
          || getPinpoint().getLoopTime() <= 0 || !finite(p) || !finite(v))) {
        throw new ReadFailure("Pinpoint status/pose/velocity invalid: " + getPinpoint().getDeviceStatus(), null);
      }
      // Reject a bad sample before changing pose or heading history. INIT permits calibration status.
      if (finite(p) && finite(v)) {
        double delta = p.getHeading() - getPose().getHeading();
        totalHeading += Math.atan2(Math.sin(delta), Math.cos(delta));
        checkedPose = p; checkedVelocity = v;
      }
    } catch (ReadFailure fault) { throw fault; }
    catch (RuntimeException fault) { throw new ReadFailure("Pinpoint I2C read failed", fault); }
  }

  private static boolean finite(Pose p) {
    return Double.isFinite(p.getX()) && Double.isFinite(p.getY()) && Double.isFinite(p.getHeading());
  }
}
