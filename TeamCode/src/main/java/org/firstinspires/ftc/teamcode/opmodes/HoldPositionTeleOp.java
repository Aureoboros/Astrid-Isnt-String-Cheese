package org.firstinspires.ftc.teamcode.opmodes;

import org.firstinspires.ftc.teamcode.localization.FieldHeading;
import com.pedropathing.follower.Follower;
import com.pedropathing.geometry.Pose;
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.util.ElapsedTime;
import org.firstinspires.ftc.teamcode.config.RobotConfig;
import org.firstinspires.ftc.teamcode.control.DualGamepadDriveControls;
import org.firstinspires.ftc.teamcode.control.DualGamepadDriveControls.DriveCommand;
import org.firstinspires.ftc.teamcode.control.PositionHoldControls;
import org.firstinspires.ftc.teamcode.control.PositionHoldControls.Transition;
import org.firstinspires.ftc.teamcode.pedroPathing.Constants;
import org.firstinspires.ftc.teamcode.telemetry.OdometryTelemetry;

// Hey it's me it's Verity. No actually it's Eshanvi on her other acct. So you see i was a bit of a bum and was very confused by the current organization of the files so to get the code sorted in the right way i unfortunately had to employ claude. Sigh... 
// But for future reference, this will likely not happen again once i get used to not just dumping everything in teamcode and hoping for the best. Which will be soon... ish...
// For context all of the code i just pushed started in the claude thing, then i edited it in the claude thing, then i got too lazy to copypasta it here so i just sorta let claude do it. I swear i can at least write import statements.
// Anyways this is for the thing where it tries to resist movement. I unfortunately do not have the robot and hence cannot test it. I pray that it does some good.

@TeleOp(name = "TeleOp: Hold Position", group = "Competition")
public final class HoldPositionTeleOp extends LinearOpMode {
  @Override
  public void runOpMode() {
    Follower follower = Constants.createFollower(hardwareMap);
    GoBildaPinpointDriver pinpoint =
        hardwareMap.get(GoBildaPinpointDriver.class, RobotConfig.Hardware.PINPOINT);
    PositionHoldControls hold =
        new PositionHoldControls(
            RobotConfig.PositionHold.SETTLED_SPEED_INCHES_PER_SECOND,
            Math.toRadians(RobotConfig.PositionHold.SETTLED_TURN_DEGREES_PER_SECOND),
            RobotConfig.PositionHold.SETTLE_TIMEOUT_SECONDS);
    ElapsedTime clock = new ElapsedTime();

    telemetry.setMsTransmissionInterval(50);
    telemetry.addLine("Keep still during Pinpoint calibration.");
    telemetry.addLine("Left stick: drive/strafe | Triggers: rotate");
    telemetry.addLine("Release all drive inputs: robot holds its position against pushes");
    OdometryTelemetry.add(telemetry);
    telemetry.update();
    waitForStart();

    try {
      if (isStopRequested()) {
        return;
      }
      follower.setStartingPose(new Pose(0, 0, 0));
      follower.setPose(new Pose(0, 0, 0));
      follower.startTeleopDrive(true);
      clock.reset();

      while (opModeIsActive()) {
        DriveCommand command = DualGamepadDriveControls.read(gamepad1, gamepad2);
        Pose pose = follower.getPose();
        Transition transition =
            hold.update(
                command.isActive(), pose.getX(), pose.getY(), pose.getHeading(), clock.seconds());

        if (transition == Transition.START_HOLD) {
          // Pedro's translational and heading PIDs drive the robot back to this pose when pushed.
          follower.holdPoint(new Pose(hold.getHoldX(), hold.getHoldY(), hold.getHoldHeading()));
        } else if (transition == Transition.START_DRIVER) {
          follower.startTeleopDrive(true);
        }

        if (hold.getMode() != PositionHoldControls.Mode.HOLDING) {
          // Zero input while settling brakes the drivetrain until the robot stops.
          // Pedro uses positive left strafe and counterclockwise turn; the mapper uses right/CW.
          follower.setTeleOpDrive(
              command.getDrive(), -command.getStrafe(), -command.getRotate(), true);
        }
        follower.update();

        pose = follower.getPose();
        telemetry.addData("Mode", hold.getMode());
        telemetry.addData("Active Driver", "Gamepad %d", command.getGamepadNumber());
        telemetry.addData(
            "Drive / Strafe / Rotate",
            "%.2f / %.2f / %.2f",
            command.getDrive(),
            command.getStrafe(),
            command.getRotate());
        telemetry.addData("Field Position", "X %.2f in, Y %.2f in", pose.getX(), pose.getY());
        telemetry.addData("Heading", "%.1f°", FieldHeading.fromRadians(pose.getHeading()));
        if (hold.getMode() == PositionHoldControls.Mode.HOLDING) {
          telemetry.addData(
              "Hold Target",
              "X %.2f in, Y %.2f in, %.1f°",
              hold.getHoldX(),
              hold.getHoldY(),
              Math.toDegrees(hold.getHoldHeading()));
          telemetry.addData(
              "Pushed Off By",
              "%.2f in, %.1f°",
              hold.distanceFromHold(pose.getX(), pose.getY()),
              Math.toDegrees(hold.headingErrorFromHold(pose.getHeading())));
        }
        telemetry.addData("Pinpoint Status", pinpoint.getDeviceStatus());
        OdometryTelemetry.add(telemetry);
        telemetry.update();
        idle();
      }
    } finally {
      follower.breakFollowing();
    }
  }
}
