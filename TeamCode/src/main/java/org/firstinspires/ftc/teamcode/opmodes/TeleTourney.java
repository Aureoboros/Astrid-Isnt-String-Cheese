package org.firstinspires.ftc.teamcode.opmodes;

import org.firstinspires.ftc.teamcode.localization.FieldHeading;
import org.firstinspires.ftc.teamcode.pedroPathing.PushTunaFinal;
import org.firstinspires.ftc.teamcode.pedroPathing.BumperNavigation;
import org.firstinspires.ftc.teamcode.telemetry.OdometryTelemetry;
import org.firstinspires.ftc.teamcode.telemetry.PowerTelemetry;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.pedropathing.follower.Follower;
import com.pedropathing.geometry.Pose;
import java.util.List;
import org.firstinspires.ftc.teamcode.config.RobotConfig;
import org.firstinspires.ftc.teamcode.control.DualGamepadDriveControls;
import org.firstinspires.ftc.teamcode.control.DualGamepadDriveControls.DriveCommand;
import org.firstinspires.ftc.teamcode.localization.AprilTagObservation;
import org.firstinspires.ftc.teamcode.localization.AprilTagTracker;
import org.firstinspires.ftc.teamcode.localization.AutoPoseHandoff;
import org.firstinspires.ftc.teamcode.localization.AbsolutePoseReset;
import org.firstinspires.ftc.teamcode.localization.PoseEstimate;
import org.firstinspires.ftc.teamcode.localization.TagPoseCorrector;
import org.firstinspires.ftc.teamcode.pedroPathing.Constants;
import org.firstinspires.ftc.teamcode.pedroPathing.PedroAprilTagValidation;
import org.firstinspires.ftc.teamcode.telemetry.PedroValidationTelemetry;
import org.firstinspires.ftc.teamcode.telemetry.CameraPanTelemetry;
import org.firstinspires.ftc.teamcode.control.LimelightPanController;
import org.firstinspires.ftc.teamcode.control.TeleTourneyMechanismControls;
import org.firstinspires.ftc.teamcode.subsystems.IntakeSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.SingleShooterSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.GateMotorSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.FlowerServoSubsystem;
import org.firstinspires.ftc.teamcode.control.GateJamRecoveryController;
import org.firstinspires.ftc.teamcode.navigation.BiobuzzFieldMap.Alliance;
import org.firstinspires.ftc.teamcode.navigation.Waypoint;
import org.firstinspires.ftc.teamcode.config.CameraPanConfig;
/** Competition drive TeleOp with live two-wheel odometry and Limelight AprilTag telemetry. */
@TeleOp(name = "TeleTourney", group = "Competition")
public class TeleTourney extends LinearOpMode {
  private boolean startingFieldFrameKnown;
  private Alliance handoffAlliance;
  protected double getDrivePowerLimit() { return RobotConfig.TeleTourney.MAX_DRIVE_POWER; }
  protected TeleTourneyMechanismControls createMechanismControls() { return new TeleTourneyMechanismControls(); }
  protected boolean gateHoldsWhenIdle() { return true; }
  protected Pose awaitStartingPose() {
    Pose start = selectDefaultStartingPose();
    while (opModeInInit()) {
      selectNavigationAlliance(gamepad1.dpad_left || gamepad2.dpad_left,
          gamepad1.dpad_right || gamepad2.dpad_right);
      telemetry.addData("Starting pose source", startingFieldFrameKnown ? "Autonomous end pose" : "Local origin");
      telemetry.addData("Navigation alliance", "%s (INIT: D-pad left RED, right BLUE)", handoffAlliance);
      telemetry.addData("Starting pose", "X %.2f, Y %.2f in; heading %.1f deg",
          start.getX(), start.getY(), FieldHeading.fromRadians(start.getHeading()));
      telemetry.addLine(startingFieldFrameKnown
          ? "Bumpers ready after Play: saved auto pose and alliance retained"
          : "No saved auto pose: manual drive available; A mapped-tag reset enables bumpers");
      if (!startingFieldFrameKnown) {
        telemetry.addLine("Before Play: physically face field +X (0 deg); A uses MegaTag2 X/Y + Pinpoint heading");
      }
      telemetry.addData("Drive power limit", "%.0f%%", getDrivePowerLimit() * 100);
      telemetry.update();
      idle();
    }
    return start;
  }

  /** Snapshot the handoff before it is consumed; do not assume a nominal park when none exists. */
  protected Pose selectDefaultStartingPose() {
    Waypoint saved = AutoPoseHandoff.getPose();
    Alliance alliance = AutoPoseHandoff.getAlliance();
    startingFieldFrameKnown = saved != null && alliance != null
        && Double.isFinite(saved.getX()) && Double.isFinite(saved.getY())
        && Double.isFinite(saved.getHeadingDegrees())
        && Math.abs(saved.getX()) <= 72 && Math.abs(saved.getY()) <= 72;
    handoffAlliance = startingFieldFrameKnown ? alliance : Alliance.RED;
    return startingFieldFrameKnown
        ? new Pose(saved.getX(), saved.getY(), Math.toRadians(saved.getHeadingDegrees()))
        : new Pose(0, 0, Math.toRadians(RobotConfig.TeleTourney.STANDALONE_FIELD_HEADING_DEGREES));
  }
  protected Alliance getNavigationAlliance() { return handoffAlliance; }
  /** Alliance chooses destinations; it does not change the absolute field pose or its validity. */
  protected void selectNavigationAlliance(boolean red, boolean blue) {
    if (red == blue) { return; }
    handoffAlliance = red ? Alliance.RED : Alliance.BLUE;
  }
  /** True when odometry is in the field-center frame, so AprilTag field poses may correct it. */
  protected boolean usesFieldFramePose() { return startingFieldFrameKnown; }

  @Override
  public void runOpMode() {
    Follower follower = Constants.createFollower(hardwareMap);
    double drivePowerLimit = getDrivePowerLimit();
    follower.setMaxPower(drivePowerLimit);
    PushTunaFinal pushTuna = new PushTunaFinal(follower);
    GoBildaPinpointDriver pinpoint = hardwareMap.get(GoBildaPinpointDriver.class, RobotConfig.Hardware.PINPOINT);
    AprilTagTracker aprilTags = new AprilTagTracker(hardwareMap);
    LimelightPanController pan = new LimelightPanController(hardwareMap, aprilTags);
    PedroAprilTagValidation validation = new PedroAprilTagValidation(
        RobotConfig.Localization.VALIDATION_POSITION_TOLERANCE_INCHES,
        RobotConfig.Localization.VALIDATION_HEIGHT_TOLERANCE_INCHES, true);

    SingleShooterSubsystem shooter = null;
    IntakeSubsystem intake = null;
    GateMotorSubsystem gateMotor = null;
    FlowerServoSubsystem flowerServo = null;
    TeleTourneyMechanismControls mechanisms = createMechanismControls();
    AbsolutePoseReset poseReset = new AbsolutePoseReset(RobotConfig.TeleTourney.POSE_RESET_FRAMES,
        RobotConfig.TeleTourney.POSE_RESET_TIMEOUT_SECONDS, RobotConfig.TeleTourney.POSE_RESET_SPREAD_INCHES,
        RobotConfig.TeleTourney.POSE_RESET_HEADING_SPREAD_DEGREES, 72);
    try {
      shooter = new SingleShooterSubsystem(hardwareMap);
      shooter.setState(false, mechanisms.isShooterReversed(), mechanisms.getShooterRpm());
      intake = new IntakeSubsystem(hardwareMap, true);
      gateMotor = new GateMotorSubsystem(hardwareMap, gateHoldsWhenIdle());
      flowerServo = new FlowerServoSubsystem(hardwareMap);
      PowerTelemetry power = new PowerTelemetry(hardwareMap);
      telemetry.setMsTransmissionInterval(50);
      telemetry.addData("Status", "Drive, intake, Shoot1, gateMotor, odometry, and Limelight initialized");
      telemetry.addLine("Left stick: drive/strafe | Triggers: rotate");
      telemetry.addLine("Strafe heading hold: automatic; triggers override immediately");
      telemetry.addData("Drive power limit", "%.0f%%", drivePowerLimit * 100);
      telemetry.addLine("Y: intake START/HOLD (preserves selected direction)");
      telemetry.addLine("Intake HOLD requires its encoder | B: reverse intake | A: absolute LL pose reset");
      telemetry.addLine("Back: Shoot1 ON/OFF (starts ON at Play) | D-pad up/down: +/-50 RPM");
      telemetry.addData("X: gateMotor START/" + (gateMotor.holdsWhenIdle() ? "HOLD" : "STOP"), "%s | Either gamepad",
          mechanisms.isGateReversed() ? "REVERSE" : "FORWARD");
      telemetry.addLine("D-pad left/right: turret pan left/right | Release: automatic tag tracking");
      telemetry.addLine("Flower servo: holds 0.83 throughout teleop after Play");
      telemetry.addLine("Bumpers: Red L (-27,46,-90), R (-27,-46,90); Blue L (27,-46,90), R (27,46,-90)");
      telemetry.addData("Required LL map", RobotConfig.Localization.FIELD_MAP_FILE);
      telemetry.addLine("Turret presets: left bumper 0.16 | right bumper 0.24 | D-pad clears preset");
      telemetry.addLine("Known field pose required | Any stick/trigger input cancels");
      telemetry.addLine("A reset requires a mapped tag and neutral drive");
      telemetry.addLine("Camera pan: horizontal image tracking; robot-space poses need calibration");
      telemetry.addData("Intake / Shoot1", "OFF / OFF");
      telemetry.addData("GateMotor", "OFF / %.0f RPM selected", mechanisms.getGateRpm());
      telemetry.addData("Shoot1 Direction", shooter.isReversed() ? "REVERSE" : "FORWARD");
      telemetry.addData("Shoot1 Selected RPM", "%.0f", mechanisms.getShooterRpm());
      telemetry.addData("Shoot1 Encoder ticks/rev", "%.0f", shooter.getEncoderTicksPerRevolution());
      CameraPanTelemetry.add(telemetry, pan, aprilTags);
      OdometryTelemetry.add(telemetry);
      telemetry.update();
      Pose startingPose = awaitStartingPose();

      if (isStopRequested()) {
        return;
      }

      AutoPoseHandoff.clear();
      flowerServo.stow(); // PWM stays enabled at 0.83 throughout both tournament TeleOps.

      follower.setStartingPose(startingPose);
      follower.setPose(startingPose);
      follower.startTeleopDrive(true);

      aprilTags.updateFieldHeading(FieldHeading.fromRadians(follower.getPose().getHeading()));
      aprilTags.start();
      pan.start();

      shooter.setState(mechanisms.isShooterEnabled(),
              mechanisms.isShooterReversed(), mechanisms.getShooterRpm());
      intake.setState(mechanisms.isIntakeEnabled(), IntakeSubsystem.Direction.FORWARD);
      gateMotor.setState(false, mechanisms.isGateReversed(), mechanisms.getGateRpm());

      long lastTelemetryNanos = 0;
      long previousLoopNanos = System.nanoTime();

      BumperNavigation bumperNavigation =
              new BumperNavigation(follower, pushTuna, getNavigationAlliance());

      boolean fieldFrameKnown = usesFieldFramePose();
      TagPoseCorrector tagCorrector = new TagPoseCorrector(RobotConfig.TeleTourney.TAG_RELOCALIZE_GAIN,
          RobotConfig.TeleTourney.TAG_RELOCALIZE_HEADING_GAIN,
          RobotConfig.TeleTourney.TAG_RELOCALIZE_DEADBAND_INCHES,
          RobotConfig.TeleTourney.TAG_RELOCALIZE_MAX_CORRECTION_INCHES,
          RobotConfig.TeleTourney.TAG_RELOCALIZE_MAX_SPEED_INCHES_PER_SECOND,
          RobotConfig.TeleTourney.TAG_RELOCALIZE_MAX_TURN_DEGREES_PER_SECOND, 72,
          RobotConfig.TeleTourney.TAG_RELOCALIZE_MEASURE_FRAMES);
      boolean tagMeasuring = false;
      double tagMeasureStartedSeconds = 0;
      double tagNextMeasureSeconds = 0;
      int tagMeasureAccepted = 0;
      PoseEstimate lastAbsoluteReset = null;
      double lastAbsoluteResetSeconds = Double.NaN;
      while (opModeIsActive()) {
        long loopNanos = System.nanoTime();
        double loopMilliseconds = (loopNanos - previousLoopNanos) / 1e6;
        previousLoopNanos = loopNanos;
        DriveCommand command = DualGamepadDriveControls.read(gamepad1, gamepad2);
        mechanisms.update(gamepad1, gamepad2);
        pan.requestPreset(mechanisms.getTurretPresetRequested());
       
boolean wasBumperNavActive = bumperNavigation.isActive();

// Update manual driving and odometry BEFORE starting a new navigation path.
if (!wasBumperNavActive) {
    pushTuna.update(
        command.getDrive(),
        -command.getStrafe(),
        -command.getRotate()
    );
}

// Now navigation reads the latest available Pinpoint position.
bumperNavigation.update(
    gamepad1.left_bumper || gamepad2.left_bumper,
    gamepad1.right_bumper || gamepad2.right_bumper,
    command.isActive(),
    poseReset.isActive() || mechanisms.isOdometryResetRequested(),
    fieldFrameKnown,
    loopNanos / 1e9
);

// If navigation was cancelled by driver input, immediately return control.
if (wasBumperNavActive && !bumperNavigation.isActive()) {
    pushTuna.update(
        command.getDrive(),
        -command.getStrafe(),
        -command.getRotate()
    );
}

boolean bumperNavActive = bumperNavigation.isActive();

        aprilTags.updateFieldHeading(pinpoint.getDeviceStatus() == GoBildaPinpointDriver.DeviceStatus.READY
            ? FieldHeading.fromRadians(follower.getPose().getHeading()) : Double.NaN);
        aprilTags.update();
        intake.setState(mechanisms.isIntakeEnabled(), mechanisms.isIntakeReversed()
            ? IntakeSubsystem.Direction.REVERSE : IntakeSubsystem.Direction.FORWARD);
        shooter.setState(mechanisms.isShooterEnabled(), mechanisms.isShooterReversed(), mechanisms.getShooterRpm());
        gateMotor.setState(mechanisms.isGateEnabled(), mechanisms.isGateReversed(), mechanisms.getGateRpm());
        if (mechanisms.isOdometryResetRequested() && tagMeasuring) {
          pan.endFieldPoseMeasurement(); // A runs its own centered measurement below.
          tagMeasuring = false;
          tagNextMeasureSeconds = loopNanos / 1e9 + RobotConfig.TeleTourney.TAG_RELOCALIZE_INTERVAL_SECONDS;
        }
        if (mechanisms.isOdometryResetRequested() && !poseReset.isActive() && !bumperNavActive) {
          if (pinpoint.getDeviceStatus() != GoBildaPinpointDriver.DeviceStatus.READY) {
            poseReset.unavailable("Pinpoint not READY");
          } else if (!aprilTags.isConnected()) { poseReset.unavailable("Limelight disconnected"); }
          else if (pan.beginFieldPoseMeasurement()) { poseReset.begin(System.nanoTime() / 1e9); }
          else { poseReset.unavailable("camera cannot provide a centered field measurement"); }
        }
        // A needs a stationary centered camera; manual panning resumes after that attempt.
        pan.update(!poseReset.isActive() && mechanisms.isTurretLeftRequested(),
            !poseReset.isActive() && mechanisms.isTurretRightRequested());
        Pose pose = follower.getPose();
        List<AprilTagObservation> visibleTags = aprilTags.getObservations();
        AprilTagObservation nearestTag = aprilTags.getNearestObservation();
        if (poseReset.isActive() && pinpoint.getDeviceStatus() != GoBildaPinpointDriver.DeviceStatus.READY) {
          poseReset.unavailable("Pinpoint not READY");
        }
        poseReset.update(System.nanoTime() / 1e9, aprilTags.isConnected(), pan.isFieldPoseMeasurementReady(),
            command.isActive(), aprilTags.getResultTimestamp(),
            new PoseEstimate(pose.getX(), pose.getY(), FieldHeading.fromRadians(pose.getHeading())), aprilTags.getFieldPose());
        PoseEstimate corrected = poseReset.takeCorrection();
        if (corrected != null) {
          pushTuna.reset();
          follower.setPose(new Pose(corrected.getX(), corrected.getY(), Math.toRadians(corrected.getHeadingDegrees())));
          pose = follower.getPose();
          validation.resetBaseline();
          fieldFrameKnown = true;
          lastAbsoluteReset = corrected;
          lastAbsoluteResetSeconds = System.nanoTime()/1e9;
        }
        boolean tagRelocalize = RobotConfig.TeleTourney.TAG_RELOCALIZE_ENABLED && fieldFrameKnown;
        if (tagRelocalize) {
          double nowSeconds = loopNanos / 1e9;
          boolean resetBusy = poseReset.isActive() || corrected != null;
          PoseEstimate odometryEstimate = new PoseEstimate(
              pose.getX(), pose.getY(), FieldHeading.fromRadians(pose.getHeading()));
          // getFieldPose() is null unless the camera's mount yaw is known, so a panned turret is never used.
          PoseEstimate tagFix = tagCorrector.update(nowSeconds, aprilTags.getResultTimestamp(),
              odometryEstimate, aprilTags.getFieldPose(), tagMeasuring && !resetBusy && !bumperNavActive
                  && nowSeconds - tagMeasureStartedSeconds < RobotConfig.TeleTourney.TAG_RELOCALIZE_MEASURE_TIMEOUT_SECONDS
                  && aprilTags.isConnected()
                  && !command.isActive() && !mechanisms.isGateEnabled() && !pushTuna.isRecovering()
                  && !pan.isPresetHolding()
                  && !mechanisms.isTurretLeftRequested() && !mechanisms.isTurretRightRequested()
                  && pinpoint.getDeviceStatus() == GoBildaPinpointDriver.DeviceStatus.READY);
          TagPoseCorrector.Result tagResult = tagCorrector.getResult();
          if (tagFix != null) {
            pushTuna.reset(); // A held position target belongs to the old pose.
            follower.setPose(new Pose(tagFix.getX(), tagFix.getY(), Math.toRadians(tagFix.getHeadingDegrees())));
            pose = follower.getPose();
            validation.resetBaseline();
          }
          if (tagMeasuring && (tagResult == TagPoseCorrector.Result.APPLIED
              || tagResult == TagPoseCorrector.Result.IN_AGREEMENT)) {
            tagMeasureAccepted++;
          }
          if (tagMeasuring) {
            boolean enough = tagMeasureAccepted > 0; // The corrector already requires five distinct stable frames.
            boolean timedOut = nowSeconds - tagMeasureStartedSeconds
                >= RobotConfig.TeleTourney.TAG_RELOCALIZE_MEASURE_TIMEOUT_SECONDS;
            boolean interrupted = command.isActive() || mechanisms.isTurretLeftRequested()
                || mechanisms.isTurretRightRequested() || mechanisms.isGateEnabled()
                || resetBusy || bumperNavActive || pushTuna.isRecovering() || !aprilTags.isConnected()
                || pan.isPresetHolding()
                || pinpoint.getDeviceStatus() != GoBildaPinpointDriver.DeviceStatus.READY;
            if (enough || timedOut || interrupted) {
              pan.endFieldPoseMeasurement(); // Resumes automatic tag tracking.
              tagMeasuring = false;
              tagNextMeasureSeconds = nowSeconds + (timedOut && tagMeasureAccepted == 0
                  ? RobotConfig.TeleTourney.TAG_RELOCALIZE_FAILURE_BACKOFF_SECONDS
                  : RobotConfig.TeleTourney.TAG_RELOCALIZE_INTERVAL_SECONDS);
            }
          } else if (!resetBusy && !bumperNavActive && !command.isActive() && !mechanisms.isGateEnabled()
              && !pan.isPresetHolding()
              && !mechanisms.isTurretLeftRequested() && !mechanisms.isTurretRightRequested()
              && !pushTuna.isRecovering()
              && pinpoint.getDeviceStatus() == GoBildaPinpointDriver.DeviceStatus.READY
              && nowSeconds >= tagNextMeasureSeconds && aprilTags.isConnected()
              && !aprilTags.isRobotPoseReady() && !aprilTags.getAimTargets().isEmpty()) {
            // Poses are withheld while the turret tracks, so briefly center it to take a measurement.
            if (pan.beginFieldPoseMeasurement()) {
              tagMeasuring = true;
              tagMeasureStartedSeconds = nowSeconds;
              tagMeasureAccepted = 0;
            } else {
              tagNextMeasureSeconds = nowSeconds + RobotConfig.TeleTourney.TAG_RELOCALIZE_FAILURE_BACKOFF_SECONDS;
            }
          }
        }
        if (!poseReset.isActive() && !tagMeasuring) { pan.endFieldPoseMeasurement(); }
        validation.update(pose, visibleTags, aprilTags.isConnected(),
            false, false);

        // Control and aiming run every loop; expensive telemetry reads/formatting run at 10 Hz.
        if (loopNanos - lastTelemetryNanos >= 100_000_000L) {
          lastTelemetryNanos = loopNanos;
          telemetry.addData("Control loop", "%.1f ms (drive + camera active)", loopMilliseconds);
          telemetry.addData("Active Driver", "Gamepad %d", command.getGamepadNumber());
          telemetry.addData("Drive power limit", "%.0f%%", drivePowerLimit * 100);
          telemetry.addData("Position recovery", pushTuna.getState());
          telemetry.addData("Bumper hive navigation", bumperNavigation.getStatus());
          telemetry.addData("Bumper navigation alliance", getNavigationAlliance());
          Waypoint leftTarget = bumperNavigation.getDestination(true);
          Waypoint rightTarget = bumperNavigation.getDestination(false);
          telemetry.addData("LB final target", "X %.1f Y %.1f in, %.0f deg; turret %.2f",
              leftTarget.getX(), leftTarget.getY(), leftTarget.getHeadingDegrees(),
              CameraPanConfig.LEFT_BUMPER_POSITION);
          telemetry.addData("RB final target", "X %.1f Y %.1f in, %.0f deg; turret %.2f",
              rightTarget.getX(), rightTarget.getY(), rightTarget.getHeadingDegrees(),
              CameraPanConfig.RIGHT_BUMPER_POSITION);
          telemetry.addData("LB current position / heading error", "%.1f in / %.1f deg",
              Math.hypot(leftTarget.getX()-pose.getX(),leftTarget.getY()-pose.getY()),
              FieldHeading.degrees(leftTarget.getHeadingDegrees()-FieldHeading.fromRadians(pose.getHeading())));
          telemetry.addData("RB current position / heading error", "%.1f in / %.1f deg",
              Math.hypot(rightTarget.getX()-pose.getX(),rightTarget.getY()-pose.getY()),
              FieldHeading.degrees(rightTarget.getHeadingDegrees()-FieldHeading.fromRadians(pose.getHeading())));
          Pose arrivalPose = bumperNavigation.getLastArrivalPose();
          Pose arrivalTarget = bumperNavigation.getLastArrivalTarget();
          if (arrivalPose != null && arrivalTarget != null) {
            telemetry.addData("Last bumper arrival pose", "X %.2f Y %.2f in, %.1f deg",
                arrivalPose.getX(),arrivalPose.getY(),FieldHeading.fromRadians(arrivalPose.getHeading()));
            telemetry.addData("Last bumper arrival target", "X %.2f Y %.2f in, %.1f deg",
                arrivalTarget.getX(),arrivalTarget.getY(),FieldHeading.fromRadians(arrivalTarget.getHeading()));
          }
          telemetry.addData("Field frame known", fieldFrameKnown);
          telemetry.addData("Field axes", RobotConfig.Localization.FIELD_FRAME_DESCRIPTION);
          telemetry.addData("Required LL field map", RobotConfig.Localization.FIELD_MAP_FILE);
          telemetry.addData("Tag relocalization", !tagRelocalize ? "OFF (local-origin OpMode)"
              : String.format("%s%s | tag vs odometry %s", tagMeasuring ? "MEASURING " : "",
                  tagCorrector.getResult(), Double.isFinite(tagCorrector.getErrorInches())
                      ? String.format("%.1f in", tagCorrector.getErrorInches()) : "n/a"));
          telemetry.addData("Strafe heading hold", pushTuna.isStrafeHeadingHolding() ? "ACTIVE" : "INACTIVE");
          if (pushTuna.isStrafeHeadingHolding()) {
            telemetry.addData("Heading target / error", "%.1f / %.1f deg",
                pushTuna.getStrafeHeadingTargetDegrees(), pushTuna.getStrafeHeadingErrorDegrees());
            telemetry.addData("Heading correction", "%.3f (Pedro CCW, before drive power cap)",
                pushTuna.getStrafeHeadingCorrection());
          }
          telemetry.addData("Camera control", pan.isPresetHolding() ? "HOLD: bumper preset"
              : pan.isManualPan() ? "MANUAL: D-pad pan"
              : pan.isTracking() ? "AUTO: tag tracking" : "HOLD");
          telemetry.addData("Intake", "%s / %s", intake.isEnabled() ? "RUN" : "HOLD", intake.getDirection());
          telemetry.addData("Flower servo", "HOLD / %.3f", flowerServo.getCommandedPosition());
          telemetry.addData("Intake target / actual RPM", "%.0f / %.0f (signed)",
              intake.getCommandedRpm(), intake.getActualRpm());
          telemetry.addData("Intake selected RPM / ticks per rev", "%.0f / %.1f",
              intake.getTargetRpm(), intake.getEncoderTicksPerRevolution());
          if (intake.isHolding()) {
            telemetry.addData("Intake hold target / error", "%d / %d ticks",
                intake.getHoldPositionTicks(), intake.getHoldErrorTicks());
          }
          String gateIdleLabel = gateMotor.holdsWhenIdle() ? "HOLD" : "STOP";
          telemetry.addData("Gate requested", "%s / %s", mechanisms.isGateEnabled() ? "RUN" : gateIdleLabel,
              mechanisms.isGateReversed() ? "REVERSE" : "FORWARD");
          telemetry.addData("Gate mode", gateMotor.isHolding() ? "HOLD POSITION"
              : (!gateMotor.holdsWhenIdle() && !gateMotor.isActive() ? "STOP" : "VELOCITY / RECOVERY"));
          telemetry.addData("Gate hub mode", gateMotor.getRunMode());
          if (gateMotor.isHolding()) {
            telemetry.addData("Gate hold target / error", "%d / %d ticks",
                gateMotor.getHoldPositionTicks(), gateMotor.getHoldErrorTicks());
          }
          telemetry.addData("Gate target / actual RPM", "%.0f / %.0f", gateMotor.getTargetRpm(), gateMotor.getActualRpm());
          telemetry.addData("Gate raw encoder speed", "%.1f ticks/s (signed)", gateMotor.getRawEncoderTicksPerSecond());
          telemetry.addData("Gate encoder position", "%d ticks (accumulated)", gateMotor.getPositionTicks());
          telemetry.addData("Gate encoder resolution", "%.1f ticks/rev (fixed)", gateMotor.getEncoderTicksPerRevolution());
          telemetry.addData("Gate applied RPM", "%.0f", gateMotor.getOutputRpm());
          telemetry.addData("Gate recovery / retries", "%s / %d", gateMotor.getRecoveryState(), gateMotor.getRecoveryAttempts());
          if (gateMotor.getRecoveryState() == GateJamRecoveryController.State.FAULT) {
            telemetry.addLine("Gate jam fault: clear obstruction, then X " + gateIdleLabel + " and X START to retry");
          }
          telemetry.addLine("Y: intake START/HOLD | X: gate START/" + gateIdleLabel
              + " | B: intake reverse | Back: shooter ON/OFF");
          telemetry.addData("A: absolute pose reset", poseReset.getStatus());
          if (lastAbsoluteReset != null) {
            telemetry.addData("Last applied A pose", "X %.2f Y %.2f in; heading %.1f deg; %.1f s ago",
                lastAbsoluteReset.getX(), lastAbsoluteReset.getY(), lastAbsoluteReset.getHeadingDegrees(),
                System.nanoTime()/1e9-lastAbsoluteResetSeconds);
          } else { telemetry.addData("Last applied A pose", "None this run"); }
          telemetry.addData("Mapped tags for field pose", aprilTags.getMappedTagCount());
          telemetry.addData("Limelight field pose data", aprilTags.getFieldPoseStatus());
          telemetry.addData("Field pose source", "MegaTag2 X/Y; independent Pinpoint heading");
          telemetry.addData("Limelight heading input", "%.1f deg", FieldHeading.fromRadians(pose.getHeading()));
          telemetry.addData("A reset frames", "%d / %d", poseReset.getFrameCount(), RobotConfig.TeleTourney.POSE_RESET_FRAMES);
          telemetry.addData("Camera field measurement", pan.getFieldPoseMeasurementStatus());
          telemetry.addLine("D-pad L/R: turret left/right | D-pad U/D: shooter +/-50 RPM");
          telemetry.addData("Shoot1", shooter.isActive() ? "ON" : "OFF");
          telemetry.addData("Shoot1 Direction", shooter.isReversed() ? "REVERSE" : "FORWARD");
          telemetry.addData("Shoot1 Selected RPM", "%.0f", shooter.getTargetRpm());
          double actualRpm = shooter.getActualRpm();
          telemetry.addData("Shoot1 Signed target RPM", "%.0f", shooter.getCommandedRpm());
          telemetry.addData("Shoot1 Actual speed RPM", "%.0f", Math.abs(actualRpm));
          telemetry.addData("Shoot1 Signed actual RPM", "%.0f", actualRpm);
          telemetry.addData("Shoot1 Encoder ticks/rev", "%.0f", shooter.getEncoderTicksPerRevolution());
          telemetry.addData("Shoot1 Encoder ticks/s", "%.1f", shooter.getRawEncoderTicksPerSecond());
          telemetry.addData("Shoot1 Error", "%.0f RPM", shooter.getCommandedRpm() - actualRpm);
          telemetry.addData("Push recovery state", pushTuna.getState());
          power.add(telemetry, "Drive " + pushTuna.getState() + "; bumper nav " + bumperNavActive
              + "; shooter " + shooter.isActive() + "; intake " + (intake.isHolding() ? "HOLD" : "RUN")
              + "; gate " + (gateMotor.isHolding() ? "HOLD" : gateMotor.getRecoveryState()));
          telemetry.addData(
              "Drive / Strafe / Rotate",
              "%.2f / %.2f / %.2f",
              command.getDrive(),
              command.getStrafe(),
              command.getRotate());
          telemetry.addData("Field Position", "X %.2f in, Y %.2f in", pose.getX(), pose.getY());
          telemetry.addData("Heading", "%.1f°", FieldHeading.fromRadians(pose.getHeading()));
          telemetry.addData("Forward Odo", "%d ticks", pinpoint.getEncoderX());
          telemetry.addData("Strafe Odo", "%d ticks", pinpoint.getEncoderY());
          telemetry.addData("Pinpoint Status", pinpoint.getDeviceStatus());
          telemetry.addData("Pose Source", "Pedro: Pinpoint (2 pods + onboard IMU)");
          telemetry.addData("Limelight", aprilTags.isConnected() ? "CONNECTED" : "DISCONNECTED");
          telemetry.addData("AprilTags detected", aprilTags.getAimTargets().size());
          telemetry.addData("Tags with robot pose", visibleTags.size());
          if (nearestTag == null) {
            telemetry.addData("Nearest Tag", aprilTags.getAimTargets().isEmpty()
                ? "None visible" : "Robot-space measurements withheld");
          } else {
            telemetry.addData("Nearest Tag", "ID %d", nearestTag.getId());
            telemetry.addData(
                "Tag Position",
                "forward %.1f in, left %.1f in",
                nearestTag.getForwardInches(),
                nearestTag.getLeftInches());
            telemetry.addData(
                "Tag Distance",
                "horizontal %.1f in, range %.1f in",
                nearestTag.getHorizontalDistanceInches(),
                nearestTag.getRangeInches());
            telemetry.addData("Tag Height", "%.1f in", nearestTag.getHeightInches());
          }
          PedroValidationTelemetry.add(telemetry, validation);
          CameraPanTelemetry.add(telemetry, pan, aprilTags);
          OdometryTelemetry.add(telemetry);
          telemetry.update();
        }
        idle();
      }
    } finally {
      try {
        if (shooter != null) { shooter.stop(); }
      } finally {
        try {
          if (intake != null) { intake.stop(); }
        } finally {
          try {
            if (gateMotor != null) { gateMotor.stop(); }
          } finally {
            try {
              if (flowerServo != null) { flowerServo.stop(); }
            } finally {
              try {
                follower.breakFollowing();
              } finally {
                try { pan.close(); } finally { aprilTags.stop(); }
              }
            }
          }
        }
      }
    }
  }
}
