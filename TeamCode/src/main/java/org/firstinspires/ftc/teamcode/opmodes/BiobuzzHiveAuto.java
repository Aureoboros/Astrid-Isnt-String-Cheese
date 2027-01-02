package org.firstinspires.ftc.teamcode.opmodes;

import org.firstinspires.ftc.teamcode.localization.FieldHeading;
import com.pedropathing.follower.Follower;
import com.pedropathing.ftc.localization.localizers.PinpointLocalizer;
import com.pedropathing.geometry.BezierLine;
import com.pedropathing.geometry.Pose;
import com.pedropathing.paths.Path;
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.ElapsedTime;
import java.util.List;
import org.firstinspires.ftc.teamcode.config.HiveAutoConfig;
import org.firstinspires.ftc.teamcode.config.RobotConfig;
import org.firstinspires.ftc.teamcode.config.PreloadedHiveAutoConfig;
import org.firstinspires.ftc.teamcode.config.CameraPanConfig;
import org.firstinspires.ftc.teamcode.control.GateFeedProgress;
import org.firstinspires.ftc.teamcode.control.AutoStageRecovery;
import org.firstinspires.ftc.teamcode.control.AutonomousDriveStop;
import org.firstinspires.ftc.teamcode.control.AutoStepProgress;
import org.firstinspires.ftc.teamcode.control.OdometryMotionWatchdog;
import org.firstinspires.ftc.teamcode.control.GateJamRecoveryController;
import org.firstinspires.ftc.teamcode.localization.CameraMountPose;
import org.firstinspires.ftc.teamcode.localization.PanPoseGate;
import org.firstinspires.ftc.teamcode.localization.LimelightPipelineConfiguration;
import org.firstinspires.ftc.teamcode.control.HiveShotController;
import org.firstinspires.ftc.teamcode.control.ContinuousAutoShot;
import org.firstinspires.ftc.teamcode.control.GardenPickupWindow;
import org.firstinspires.ftc.teamcode.control.FlowerPickupCycle;
import org.firstinspires.ftc.teamcode.control.PollenBatchInventory;
import org.firstinspires.ftc.teamcode.control.LimelightPanController;
import org.firstinspires.ftc.teamcode.telemetry.CameraPanTelemetry;
import org.firstinspires.ftc.teamcode.localization.AprilTagTracker;
import org.firstinspires.ftc.teamcode.localization.AutonomousInitPoseLocalizer;
import org.firstinspires.ftc.teamcode.localization.AutoPoseHandoff;
import org.firstinspires.ftc.teamcode.localization.HiveTagRelocalizer;
import org.firstinspires.ftc.teamcode.localization.HiveTipDetector;
import org.firstinspires.ftc.teamcode.localization.PoseEstimate;
import org.firstinspires.ftc.teamcode.navigation.BiobuzzFieldMap;
import org.firstinspires.ftc.teamcode.navigation.BiobuzzFieldMap.Alliance;
import org.firstinspires.ftc.teamcode.navigation.HiveAutoRoute;
import org.firstinspires.ftc.teamcode.navigation.HiveAutoRoute.Stage;
import org.firstinspires.ftc.teamcode.navigation.Waypoint;
import org.firstinspires.ftc.teamcode.pedroPathing.Constants;
import org.firstinspires.ftc.teamcode.subsystems.ShooterSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.SingleShooterSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.GateMotorSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.IntakeSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.FlowerServoSubsystem;
import org.firstinspires.ftc.teamcode.telemetry.FieldLocationTelemetry;
import org.firstinspires.ftc.teamcode.telemetry.OdometryTelemetry;
import org.firstinspires.ftc.teamcode.telemetry.PowerTelemetry;

/**
 * Commissioning draft: attempt two tips on OWN hive, then partially enter own loading zone.
 * After the first approach it stops in front of its own initially raised hive cell, fixes its
 * X/Y from the hive AprilTags (Limelight), then runs the rest of the route from that fix.
 */
// Listed on the Driver Station; HiveAutoConfig commissioning gates still prevent unverified operation.
@Autonomous(name = "BIOBUZZ: Two Hive Tips + Park", group = "Competition")
public class BiobuzzHiveAuto extends LinearOpMode {
  private Follower follower;
  private GoBildaPinpointDriver pinpoint;
  private AprilTagTracker tags;
  private LimelightPanController pan;
  private ShooterSubsystem shooter;
  private SingleShooterSubsystem singleShooter;
  private GateMotorSubsystem gateMotor;
  private Servo centeredCamera;
  private PanPoseGate centeredCameraGate;
  private CameraMountPose centeredMount;
  private DcMotor intakeFeeder;
  private DcMotor pickupIntake;
  private IntakeSubsystem autoIntake;
  private FlowerServoSubsystem flowerServo;
  private DcMotor[] driveMotors;
  private PowerTelemetry power;
  private final ElapsedTime clock = new ElapsedTime();
  private String status = "INIT";
  private Waypoint target;
  private int confirmedTips;
  private boolean movementFault;
  private AutoStageRecovery recovery;
  private final PollenBatchInventory inventory = new PollenBatchInventory();
  private Stage currentStage;
  private int waypointIndex, waypointCount;
  private String fixStatus = HiveAutoConfig.RELOCALIZE_AT_HIVE ? "pending" : "disabled in HiveAutoConfig";
  private AutonomousInitPoseLocalizer initLocalizer;
  private String initVisionStatus = "Starting Limelight localization";

  protected Alliance initialAlliance() { return Alliance.RED; }
  protected boolean allowAllianceSelection() { return true; }
  protected boolean requiresPlacementConfirmation() { return true; }
  protected HiveAutoRoute createRoute(Alliance alliance) { return new HiveAutoRoute(alliance); }
  protected boolean canRunRoute() { return HiveAutoConfig.canRun(); }
  protected boolean usesSingleShooter() { return false; }
  /** Primary two/three-tip routes may keep Shoot1 at target RPM from Play until final cleanup. */
  protected boolean keepShooterSpunUp() { return false; }
  protected boolean mechanismsEnabled() { return !HiveAutoConfig.DRY_RUN; }
  protected boolean usesGateFeeder() { return false; }
  protected boolean usesEncoderLimitedFlowerPickup() { return false; }
  /** Every pickup runs the intake before the final collection approach begins. */
  protected boolean intakeRunsDuringPickupApproach(Stage stage) { return stage.isPickup(); }
  protected boolean stowsFlowerServo() { return mechanismsEnabled() && usesGateFeeder(); }
  protected boolean continueAfterStageErrors() { return false; }
  protected boolean skipStalledSteps() { return false; }
  protected boolean brakeAfterMovement() { return false; }
  protected double pickupDrivePower() { return HiveAutoConfig.PICKUP_DRIVE_POWER; }
  protected double pickupDrivePower(Stage stage) {
    return FlowerServoSubsystem.isFlowerPickup(stage)
        ? PreloadedHiveAutoConfig.FLOWER_PICKUP_DRIVE_POWER : pickupDrivePower();
  }
  protected boolean skipsPickupHold(Stage stage) { return false; }
  protected double autoBudgetSeconds() { return HiveAutoConfig.AUTO_BUDGET_SECONDS; }
  protected double legTimeoutSeconds() { return HiveAutoConfig.LEG_TIMEOUT_SECONDS; }
  protected double positionToleranceInches() { return 1.5; }
  protected double pickupPositionToleranceInches() { return positionToleranceInches(); }
  protected void configureMovementPath(Path path) {
    if (Double.isInfinite(legTimeoutSeconds())) { path.setTimeoutConstraint(Double.POSITIVE_INFINITY); }
  }
  protected final boolean positionWithinTolerance(double errorInches) {
    return positionWithinTolerance(errorInches, positionToleranceInches());
  }
  protected final boolean positionWithinTolerance(double errorInches, double toleranceInches) {
    return Double.isFinite(errorInches) && errorInches >= 0 && errorInches <= toleranceInches;
  }

  @Override public void runOpMode() {
    recovery = new AutoStageRecovery(continueAfterStageErrors());
    if (!mechanismsEnabled()) { fixStatus = "DISABLED: driving-only dry run, no Limelight"; }
    AutoPoseHandoff.clear(); // Even a cancelled INIT invalidates the preceding autonomous run.
    telemetry.setMsTransmissionInterval(50);
    telemetry.addLine("Commissioning draft. Keep robot still during Pinpoint calibration.");
    OdometryTelemetry.add(telemetry);
    telemetry.update();
    BiobuzzFieldMap field = new BiobuzzFieldMap(
        RobotConfig.Autonomous.START_LENGTH_INCHES, RobotConfig.Autonomous.START_WIDTH_INCHES);
    Alliance alliance = initialAlliance();
    HiveAutoRoute route = createRoute(alliance);
    boolean confirmed = false, oldA = false, routeStarted = false;
    try {
      follower = Constants.createFollower(hardwareMap);
      driveMotors = new DcMotor[] {
          hardwareMap.get(DcMotor.class, RobotConfig.Hardware.FRONT_LEFT),
          hardwareMap.get(DcMotor.class, RobotConfig.Hardware.BACK_LEFT),
          hardwareMap.get(DcMotor.class, RobotConfig.Hardware.FRONT_RIGHT),
          hardwareMap.get(DcMotor.class, RobotConfig.Hardware.BACK_RIGHT)
      };
      power = new PowerTelemetry(hardwareMap);
      pinpoint = ((PinpointLocalizer) follower.getPoseTracker().getLocalizer()).getPinpoint();
      follower.setMaxPower(HiveAutoConfig.MAX_DRIVE_POWER);
      follower.setStartingPose(pose(route.startingPose(field)));
      initLocalizer = new AutonomousInitPoseLocalizer(RobotConfig.TeleTourney.POSE_RESET_FRAMES,
          RobotConfig.TeleTourney.POSE_RESET_TIMEOUT_SECONDS,
          RobotConfig.TeleTourney.POSE_RESET_SPREAD_INCHES,
          RobotConfig.TeleTourney.POSE_RESET_HEADING_SPREAD_DEGREES, 72,
          RobotConfig.Autonomous.INIT_LIMELIGHT_X_OFFSET_INCHES,
          RobotConfig.Autonomous.INIT_LIMELIGHT_Y_OFFSET_INCHES);
      initLocalizer.reset(System.nanoTime() / 1e9);
      if (mechanismsEnabled() && canRunRoute()) {
        if (usesSingleShooter()) {
          singleShooter = new SingleShooterSubsystem(hardwareMap);
          singleShooter.setState(false, PreloadedHiveAutoConfig.SHOOT_REVERSED,
              PreloadedHiveAutoConfig.SHOOT_RPM);
        } else {
          shooter = new ShooterSubsystem(hardwareMap);
          shooter.setTargetRpms(HiveAutoConfig.SHOOT_RPM_1, HiveAutoConfig.SHOOT_RPM_2);
        }
        if (usesGateFeeder()) {
          autoIntake = new IntakeSubsystem(hardwareMap, true); // Configure only; HOLD begins at Play.
          gateMotor = new GateMotorSubsystem(hardwareMap);
        } else {
          pickupIntake = hardwareMap.get(DcMotor.class, RobotConfig.Hardware.INTAKE);
          pickupIntake.setPower(0);
        }
        if (!usesGateFeeder() && HiveAutoConfig.FEEDER == HiveAutoConfig.Feeder.INTAKE) {
          intakeFeeder = pickupIntake;
        }
        if (!usesGateFeeder()) { setFeed(false); }
      }
      initializeInitVision();
      if (stowsFlowerServo() && canRunRoute()) { flowerServo = new FlowerServoSubsystem(hardwareMap); }
      while (opModeInInit()) {
        Alliance next = !allowAllianceSelection() ? alliance
            : (gamepad1.dpad_right || gamepad2.dpad_right) ? Alliance.BLUE
            : (gamepad1.dpad_left || gamepad2.dpad_left) ? Alliance.RED : alliance;
        boolean changed = next != alliance;
        boolean a = gamepad1.a || gamepad2.a;
        if (changed) {
          alliance = next;
          route = createRoute(alliance);
          confirmed = false;
          follower.setPose(pose(route.startingPose(field)));
          initLocalizer.reset(System.nanoTime() / 1e9);
        } else if (requiresPlacementConfirmation() && a && !oldA) {
          confirmed = true;
        }
        oldA = a;
        follower.updatePose();
        updateInitLocalization();
        telemetry.addData("Alliance / Required Start", "%s / %s", alliance, route.startLabel());
        Waypoint requiredStart = route.startingPose(field);
        telemetry.addData("Required start center pose", "X %.2f Y %.2f in; heading %.1f deg",
            requiredStart.getX(), requiredStart.getY(), requiredStart.getHeadingDegrees());
        if (requiresPlacementConfirmation()) {
          telemetry.addData("Placement Confirmed", confirmed);
        } else {
          telemetry.addData("Placement confirmation", "Play confirms the displayed start pose");
        }
        telemetry.addData("Calibration Allows Run", canRunRoute());
        telemetry.addData("INIT absolute localization", initLocalizer.getStatus());
        telemetry.addData("INIT absolute pose acquired", initLocalizer.hasAbsolutePose());
        telemetry.addData("INIT mapped tags", tags == null ? 0 : tags.getMappedTagCount());
        telemetry.addData("INIT Limelight field pose", initLocalizer.hasAbsolutePose()
            ? initVisionStatus : tags == null ? initVisionStatus : tags.getFieldPoseStatus());
        telemetry.addData("INIT vision updates", initLocalizer.hasAbsolutePose()
            ? "STOPPED: Pinpoint-only tracking until Play" : "ACQUIRING");
        Pose initPose = follower.getPose();
        telemetry.addData("INIT live Pinpoint pose", "X %.2f Y %.2f in; heading %.1f deg",
            initPose.getX(), initPose.getY(), FieldHeading.fromRadians(initPose.getHeading()));
        telemetry.addData("Play pose source", initLocalizer.hasAbsolutePose()
            ? "Finalized Limelight anchor + live Pinpoint movement"
            : "Configured Red/Blue start fallback");
        telemetry.addData("INIT pose samples", "%d / %d", initLocalizer.getFrameCount(),
            RobotConfig.TeleTourney.POSE_RESET_FRAMES);
        telemetry.addData("Mode", !mechanismsEnabled()
            ? "DRIVING ONLY: real movement, shooting/intake disabled" : "LIVE");
        telemetry.addLine(route.description());
        telemetry.addData("Shooter hardware", !mechanismsEnabled() ? "Disabled; not initialized"
            : usesSingleShooter() ? "Shoot1 only" : "Shoot1 + Shoot2");
        if (gateMotor != null) {
          telemetry.addData("Shoot1 selected RPM", "%.0f", PreloadedHiveAutoConfig.SHOOT_RPM);
          telemetry.addData("Gate selected RPM", "%.0f", PreloadedHiveAutoConfig.GATE_RPM);
          telemetry.addData("Continuous shooting feed duration", "%.1f s", route.continuousFeedSeconds());
          telemetry.addLine("LIVE: intake pickups + continuous shooting; tag/tip observations are telemetry only");
        }
        telemetry.addLine("Live pickups/counting require separate commissioning; counts are timed estimates.");
        telemetry.addLine(allowAllianceSelection()
            ? requiresPlacementConfirmation()
                ? "D-pad Left/Right: alliance | A: confirm placement | DS STOP: abort"
                : "D-pad Left/Right: alliance | Play: confirm placement and start | DS STOP: abort"
            : requiresPlacementConfirmation()
                ? "Alliance locked by OpMode | A: confirm placement | DS STOP: abort"
                : "Alliance locked by OpMode | Play: confirm placement and start | DS STOP: abort");
        telemetry.addLine(Double.isInfinite(autoBudgetSeconds())
            ? "PRACTICE ONLY: disable DS AUTO timer; runs to park or STOP/fault. Not for matches."
            : "Enable DS 30-second AUTO timer. No gamepad interaction after Play (G401).");
        show();
        idle();
      }
      if (isStopRequested()) { return; }
      // INIT ended because Play was pressed, not STOP. These entries use Play as confirmation.
      if (!requiresPlacementConfirmation()) { confirmed = true; }
      clock.reset();
      if (!confirmed || !canRunRoute()) {
        status = "NO MOVEMENT: confirm placement and verify route/mechanism config first";
        show(); return;
      }
      holdMechanisms(); // Capture intake/gate positions once before autonomous movement.
      if (flowerServo != null) { flowerServo.stow(); }
      // A finalized Limelight pose established the field anchor. Preserve all Pinpoint deltas
      // accumulated after that lock so a robot moved during INIT still begins from its real pose.
      // Without a valid vision lock, retain the configured Red/Blue placement fallback.
      if (!initLocalizer.useLiveOdometryAtPlay()) {
        follower.setPose(pose(route.startingPose(field)));
      }
      follower.updatePose();
      routeStarted = true;
      if (mechanismsEnabled() && (tags == null || !tags.isConnected()) && !continueAfterStageErrors()) {
        status = "NO MOVEMENT: Limelight is disconnected"; show(); return;
      }
      if (pan != null) { pan.endFieldPoseMeasurement(); }
      if (centeredCamera != null) {
        centeredCameraGate.beginMove(centeredMount, tags.getAimFrameTimestamp());
        centeredCamera.setPosition(CameraPanConfig.CENTER_POSITION);
        centeredCameraGate.acknowledgeUpdate(System.nanoTime() / 1e9);
      }
      for (Stage stage : route.stages()) {
        if (!validate(field, route.approach(stage))
            || (stage.isPickup() && !field.footprintInsideField(route.pickupTarget(stage)))) {
          status = "NO MOVEMENT: invalid route/pickup footprint"; show(); return;
        }
      }
      HiveTipDetector firstCell = new HiveTipDetector(route.firstTagMin());
      HiveTipDetector secondCell = new HiveTipDetector(route.secondTagMin());
      boolean previousStepFailed = false;
      for (Stage stage : route.stages()) {
        currentStage = stage;
        if (route.startsNewTipCycle(stage)) {
          if (route.tagMin(stage) == route.firstTagMin()) { firstCell = new HiveTipDetector(route.firstTagMin()); }
          else { secondCell = new HiveTipDetector(route.secondTagMin()); }
        }
        if (pan != null) {
          pan.setTrackingEnabled(!stage.isPickup());
          if (!stage.isPickup()) { pan.setTargetIdRange(route.tagMin(stage), route.tagMin(stage) + 3); }
        }
        if (clock.seconds() >= scoringDeadline()) { status = "Parking reserve reached"; break; }
        if (stage.isPickup() && !inventory.canPickup() && !recovery.allowsUnknownInventory()) {
          status = "Pickup blocked: expected inventory not empty (G407)"; break;
        }
        boolean completed = false;
        try {
          if (flowerServo != null) { flowerServo.prepareStage(stage); }
          if (!stage.isPickup() && singleShooter != null) {
            holdMechanisms();
            singleShooter.setState(true, PreloadedHiveAutoConfig.SHOOT_REVERSED, PreloadedHiveAutoConfig.SHOOT_RPM);
            if (autoIntake != null) { autoIntake.setState(true, IntakeSubsystem.Direction.FORWARD); }
          }
          completed = !previousStepFailed || !skipStalledSteps()
              || moveAll(route.recoverToApproach(waypoint(follower.getPose()), stage), false);
          if (completed && route.turnsBeforeApproach(stage)) {
            Waypoint current = waypoint(follower.getPose());
            List<Waypoint> approach = route.approach(stage);
            Waypoint destination = approach.get(approach.size() - 1);
            completed = move(new Waypoint(current.getX(), current.getY(),
                destination.getHeadingDegrees()), false, positionToleranceInches(), true);
          }
          if (completed) { completed = moveAll(route.approach(stage), false); }
          if (completed && stage == Stage.PRELOAD_SHOT && mechanismsEnabled() && HiveAutoConfig.RELOCALIZE_AT_HIVE) {
            relocalizeAtHive(alliance);
            List<Waypoint> approach = route.approach(stage);
            completed = move(approach.get(approach.size() - 1), false);
          }
          if (completed) {
            if (stage.isPickup()) { completed = pickup(route.pickupTarget(stage)); }
            else {
              HiveTipDetector detector = route.tagMin(stage) == route.firstTagMin() ? firstCell : secondCell;
              completed = shootBatch(route.tagMin(stage), route.requiresTip(stage), detector,
                  route.requiresHighTagForShot(stage), route.continuousFeedSeconds());
            }
          }
        } catch (RuntimeException error) {
          if (!skipStalledSteps()) { throw error; }
          completed = false;
          status = "Step error: " + error.getClass().getSimpleName() + ": " + error.getMessage();
        } finally {
          if (!completed) { inventory.invalidate(); }
          finishActionMechanisms();
          follower.breakFollowing();
          follower.setMaxPower(HiveAutoConfig.MAX_DRIVE_POWER);
          if (flowerServo != null && FlowerServoSubsystem.isFlowerPickup(stage)) {
            if (opModeIsActive() && !movementFault) { flowerServo.stow(); }
            else { flowerServo.stop(); }
          }
        }
        previousStepFailed = !completed;
        if (!recovery.mayContinue(completed, !movementFault && healthy(), stage.name(), status)) { break; }
      }
      finishActionMechanisms();
      if (!movementFault && healthy()) {
        List<Waypoint> parking = route.parkFrom(waypoint(follower.getPose()));
        if (validate(field, parking) && moveAll(parking, true)) {
          status = !mechanismsEnabled() ? "Driving-only route finished; parked, no tips claimed"
              : "At nominal loading-zone park pose; vision-confirmed transitions: " + confirmedTips;
        }
      }
      AutonomousDriveStop.stop(follower::breakFollowing, driveMotors);
      show();
    } finally {
      try {
        stopMechanisms();
      } finally {
        try {
          if (follower != null) {
            AutonomousDriveStop.stop(follower::breakFollowing, driveMotors);
            if (routeStarted && pinpoint != null
                && pinpoint.getDeviceStatus() == GoBildaPinpointDriver.DeviceStatus.READY) {
              AutoPoseHandoff.save(waypoint(follower.getPose()), alliance);
            } else { AutoPoseHandoff.clear(); }
          }
        } finally {
          try { if (pan != null) { pan.close(); } }
          finally { if (tags != null) { tags.stop(); } }
        }
      }
    }
  }

  private boolean moveAll(List<Waypoint> points, boolean parking) {
    waypointCount = points.size();
    waypointIndex = 0;
    Waypoint previous = null;
    boolean lastSucceeded = true;
    for (Waypoint p : points) {
      waypointIndex++;
      boolean turnInPlace = previous != null
          && Math.hypot(p.getX() - previous.getX(), p.getY() - previous.getY()) < 1e-6;
      lastSucceeded = move(p, parking, positionToleranceInches(), turnInPlace);
      if (!lastSucceeded && !(parking && skipStalledSteps() && !movementFault && healthy())) { return false; }
      previous = p;
    }
    return lastSucceeded;
  }

  /** Start read-only mapped-tag localization during INIT, independently of mechanism enablement. */
  private void initializeInitVision() {
    try {
      tags = new AprilTagTracker(hardwareMap);
      if (usesGateFeeder()) { initializeCenteredCamera(); }
      else { pan = new LimelightPanController(hardwareMap, tags); }
      tags.start();
      if (pan != null) {
        pan.start();
        if (!pan.beginFieldPoseMeasurement()) {
          initVisionStatus = "Waiting to center Limelight for INIT field pose";
        }
      }
    } catch (RuntimeException unavailable) {
      if (pan != null) { pan.close(); }
      if (tags != null) { tags.stop(); }
      pan = null;
      tags = null;
      centeredCamera = null;
      centeredCameraGate = null;
      centeredMount = null;
      initVisionStatus = "Limelight unavailable; using configured start: "
          + unavailable.getClass().getSimpleName();
    }
  }

  /** Apply stable MegaTag2 X/Y with the independent Pinpoint heading while Play is not pressed. */
  private void updateInitLocalization() {
    // The first stable mapped pose is final for this INIT placement. Do not keep consuming new
    // Limelight frames and moving the displayed pose while the driver waits to press Play.
    if (initLocalizer.hasAbsolutePose()) { return; }
    double now = System.nanoTime() / 1e9;
    boolean pinpointReady = pinpoint.getDeviceStatus() == GoBildaPinpointDriver.DeviceStatus.READY;
    Pose current = follower.getPose();
    if (tags != null) {
      tags.updateFieldHeading(pinpointReady ? FieldHeading.fromRadians(current.getHeading()) : Double.NaN);
      tags.update();
      if (pan != null) {
        pan.update();
        // beginFieldPoseMeasurement is deliberately idempotent/fail-closed while already active.
        if (!pan.isFieldPoseMeasurementReady()) { pan.beginFieldPoseMeasurement(); }
      }
    }
    boolean cameraReady = tags != null && (pan == null
        ? tags.isRobotPoseReady() : pan.isFieldPoseMeasurementReady());
    PoseEstimate corrected = initLocalizer.update(now, pinpointReady,
        tags != null && tags.isConnected(), cameraReady,
        tags == null ? Double.NaN : tags.getResultTimestamp(),
        new PoseEstimate(current.getX(), current.getY(), FieldHeading.fromRadians(current.getHeading())),
        tags == null ? null : tags.getFieldPose());
    if (corrected != null) {
      follower.setPose(new Pose(corrected.getX(), corrected.getY(),
          Math.toRadians(corrected.getHeadingDegrees())));
      if (pan != null) {
        pan.endFieldPoseMeasurement();
        pan.setTrackingEnabled(false);
      }
      initVisionStatus = String.format(java.util.Locale.US,
          "FINALIZED mapped INIT pose X %.2f Y %.2f in, heading %.1f deg; waiting for Play",
          corrected.getX(), corrected.getY(), corrected.getHeadingDegrees());
    }
  }

  /** Configure the known center mount before Play; no moving-pan geometry is assumed. */
  private void initializeCenteredCamera() {
    centeredCamera = hardwareMap.get(Servo.class, RobotConfig.Hardware.SERVO_MOTOR);
    centeredMount = new CameraMountPose(
        CameraPanConfig.PIVOT_FORWARD_METERS + CameraPanConfig.LENS_FORWARD_FROM_PIVOT_METERS,
        CameraPanConfig.PIVOT_RIGHT_METERS + CameraPanConfig.LENS_RIGHT_FROM_PIVOT_METERS,
        CameraPanConfig.PIVOT_UP_METERS + CameraPanConfig.LENS_UP_FROM_PIVOT_METERS,
        CameraPanConfig.FIXED_ROLL_DEGREES, CameraPanConfig.FIXED_PITCH_DEGREES,
        CameraPanConfig.YAW_AT_CENTER_DEGREES);
    centeredCameraGate = new PanPoseGate(CameraPanConfig.SETTLE_SECONDS);
    tags.attachPanGate(centeredCameraGate);
    centeredCameraGate.beginMove(centeredMount, tags.getAimFrameTimestamp());
    centeredCamera.setPosition(CameraPanConfig.CENTER_POSITION);
    try {
      // INIT only: bounded HTTP configuration, never during movement/feed updates.
      LimelightPipelineConfiguration.applyMount(RobotConfig.Localization.LIMELIGHT_API_HOST,
          RobotConfig.Localization.APRILTAG_PIPELINE, centeredMount);
      centeredCameraGate.acknowledgeUpdate(System.nanoTime() / 1e9);
    } catch (java.io.IOException failed) {
      throw new IllegalStateException("Cannot configure centered autonomous camera mount", failed);
    }
  }

  private boolean move(Waypoint p, boolean parking) {
    return move(p, parking, positionToleranceInches());
  }

  private boolean move(Waypoint p, boolean parking, double toleranceInches) {
    return move(p, parking, toleranceInches, false);
  }

  private boolean move(Waypoint p, boolean parking, double toleranceInches, boolean turnInPlace) {
    return move(p, parking, toleranceInches, turnInPlace, null);
  }

  private boolean move(Waypoint p, boolean parking, double toleranceInches, boolean turnInPlace,
      GardenPickupWindow gardenWindow) {
    return move(p, parking, toleranceInches, turnInPlace, gardenWindow, null);
  }

  /** A flower cycle is monitored during motion so the fast intake stops at contact four. */
  private boolean move(Waypoint p, boolean parking, double toleranceInches, boolean turnInPlace,
      GardenPickupWindow gardenWindow, FlowerPickupCycle flowerCycle) {
    target = p;
    if (!healthy()) { return false; }
    Pose from = follower.getPose();
    if (turnInPlace || Math.hypot(p.getX() - from.getX(), p.getY() - from.getY()) < 0.1) {
      follower.holdPoint(pose(p), false);
    } else {
      Path path = new Path(new BezierLine(from, pose(p)));
      path.setLinearHeadingInterpolation(from.getHeading(), Math.toRadians(p.getHeadingDegrees()));
      configureMovementPath(path);
      follower.followPath(path, true);
    }
    double started = clock.seconds(), settled = -1;
    AutoStepProgress progress = skipStalledSteps() ? new AutoStepProgress(started, PreloadedHiveAutoConfig.STEP_STUCK_SECONDS) : null;
    OdometryMotionWatchdog motion = new OdometryMotionWatchdog(
        PreloadedHiveAutoConfig.NO_POSITION_CHANGE_SECONDS,
        PreloadedHiveAutoConfig.MIN_POSITION_CHANGE_INCHES);
    int encoderXAtStart = pinpoint.getEncoderX(), encoderYAtStart = pinpoint.getEncoderY();
    boolean flowerCycleStopped = false;
    try {
      while (opModeIsActive()) {
        follower.update();
        updateTags();
        if (!flowerCycleStopped && flowerCycle != null
            && flowerCycle.complete(autoIntake.getEncoderTicks())) {
          autoIntake.setState(false, IntakeSubsystem.Direction.FORWARD);
          flowerCycleStopped = true;
        }
        if (!healthy()) { return false; }
        double now = clock.seconds();
        if (gardenWindow != null && gardenWindow.expired(now)) {
          status = "Garden pickup budget reached; continue from current pose";
          return false; // Expected partial approach, not a movement fault.
        }
        if (!parking && now >= scoringDeadline()) {
          status = "Parking reserve reached: interrupt scoring route"; return false;
        }
        Pose current = follower.getPose();
        double angle = Math.toRadians(p.getHeadingDegrees()) - current.getHeading();
        double positionError = Math.hypot(p.getX() - current.getX(), p.getY() - current.getY());
        double headingError = Math.abs(Math.atan2(Math.sin(angle), Math.cos(angle)));
        double translationPower = commandedTranslationPower();
        boolean needsTranslation = !positionWithinTolerance(positionError, toleranceInches);
        if (!skipStalledSteps() && motion.update(now, current.getX(), current.getY(), needsTranslation
            && translationPower >= PreloadedHiveAutoConfig.MIN_TRANSLATION_COMMAND)) {
          movementFault = true;
          status = String.format(java.util.Locale.US,
              "ABORTED: no position change for %.1fs while driving; pod tick delta X/Y %d/%d; no blind recovery",
              PreloadedHiveAutoConfig.NO_POSITION_CHANGE_SECONDS,
              pinpoint.getEncoderX() - encoderXAtStart, pinpoint.getEncoderY() - encoderYAtStart);
          follower.breakFollowing();
          stopMechanisms();
          show();
          return false;
        }
        if (progress != null) {
          progress.movement(now, positionError, Math.toDegrees(headingError));
          if (progress.expired(now)) {
            status = "Step skipped: no movement/heading progress for 5 seconds";
            return false;
          }
        }
        telemetry.addData("Move translation command", "%.2f", translationPower);
        telemetry.addData("Move raw pod tick delta X / Y", "%d / %d",
            pinpoint.getEncoderX() - encoderXAtStart, pinpoint.getEncoderY() - encoderYAtStart);
        telemetry.addData("Move position error / allowed", "%.2f / %.2f in", positionError, toleranceInches);
        telemetry.addData("Move heading error / allowed", "%.1f / 5 deg", Math.toDegrees(headingError));
        telemetry.addData("Move signed field error X / Y", "%.2f / %.2f in",
            p.getX() - current.getX(), p.getY() - current.getY());
        telemetry.addData("Move control", turnInPlace ? "Hold XY and turn" : "Follow approach path");
        if (flowerCycle != null) {
          telemetry.addData("Flower picker contacts", "%.2f / %d%s",
              flowerCycle.approaches(autoIntake.getEncoderTicks()), flowerCycle.getTargetApproaches(),
              flowerCycleStopped ? " (HOLD)" : "");
        }
        boolean atPose = positionWithinTolerance(positionError, toleranceInches)
            && headingError <= Math.toRadians(5);
        if (!atPose) { settled = -1; }
        else if (settled < 0) { settled = now; }
        else if (now - settled >= 0.1) { return true; }
        if (now - started >= legTimeoutSeconds()) {
          movementFault = !skipStalledSteps();
          status = String.format(java.util.Locale.US,
              "Step interrupted: movement timeout at %s; error %.1f in / %.1f deg; no blind recovery",
              currentStage, positionError, Math.toDegrees(headingError));
          return false;
        }
        status = parking ? "Driving to loading-zone park" : "Moving to " + currentStage;
        show(); idle();
      }
      return false;
    } finally {
      if (brakeAfterMovement()) { AutonomousDriveStop.stop(follower::breakFollowing, driveMotors); }
      else { follower.breakFollowing(); }
    }
  }

  /**
   * Holds position, averages several fresh Limelight frames of the measured hive tags, and if
   * they agree, overwrites Pedro/Pinpoint X/Y. Heading is kept. Any failure leaves odometry
   * unchanged and the route continues on it; the reason is shown in telemetry.
   */
  private void relocalizeAtHive(Alliance alliance) {
    HiveTagRelocalizer fix = new HiveTagRelocalizer(
        alliance == Alliance.RED ? HiveAutoConfig.RED_HIVE_TAGS : HiveAutoConfig.BLUE_HIVE_TAGS,
        HiveAutoConfig.RELOCALIZE_FRAMES, HiveAutoConfig.RELOCALIZE_MAX_SPREAD_INCHES,
        HiveAutoConfig.RELOCALIZE_MAX_CORRECTION_INCHES);
    if (tags == null) { fixStatus = "SKIPPED: Limelight not initialized"; return; }
    if (!fix.hasTagPositions()) {
      fixStatus = "SKIPPED: hive tag positions not measured (HiveAutoConfig)"; return;
    }
    follower.holdPoint(pose(target), false);
    double started = clock.seconds();
    try {
      while (opModeIsActive() && fix.getFrameCount() < HiveAutoConfig.RELOCALIZE_FRAMES
          && clock.seconds() - started < HiveAutoConfig.RELOCALIZE_TIMEOUT_SECONDS) {
        follower.update();
        updateTags();
        if (!healthy()) { fixStatus = "SKIPPED: STOP/Pinpoint fault"; return; }
        Pose p = follower.getPose();
        fix.addFrame(tags.getResultTimestamp(), p.getX(), p.getY(), p.getHeading(),
            tags.getObservations());
        fixStatus = "reading hive tags: " + fix.getFrameCount() + " / " + HiveAutoConfig.RELOCALIZE_FRAMES;
        status = "Limelight position check in front of hive";
        show(); idle();
      }
    } finally { follower.breakFollowing(); }
    HiveTagRelocalizer.Status result = fix.getStatus();
    double[] offset = fix.getOffset();
    if (result != HiveTagRelocalizer.Status.OK) {
      fixStatus = String.format(java.util.Locale.US,
          "NOT APPLIED (%s, %d frames, spread %.1f in, offset %.1f in): using odometry",
          result, fix.getFrameCount(), fix.getSpreadInches(), fix.getCorrectionInches());
      return;
    }
    Pose p = follower.getPose();
    double[] corrected = fix.corrected(p.getX(), p.getY());
    follower.setPose(new Pose(corrected[0], corrected[1], p.getHeading()));
    fixStatus = String.format(java.util.Locale.US,
        "APPLIED: dX %+.1f, dY %+.1f in (tags %s, %d frames, spread %.1f in)",
        offset[0], offset[1], fix.getUsedTagIds(), fix.getFrameCount(), fix.getSpreadInches());
  }

  private boolean shootBatch(int minTag, boolean requireTip, HiveTipDetector detector, boolean requireHighTag,
      double feedSeconds) {
    if (usesGateFeeder() && mechanismsEnabled()) { return shootContinuously(minTag, detector, feedSeconds); }
    if ((!inventory.isKnown() || inventory.getRemaining() != PollenBatchInventory.CAPACITY)
        && !recovery.allowsUnknownInventory()) {
      status = "Shot blocked: four-pollen expected batch required"; return false;
    }
    if (!mechanismsEnabled()) {
      recordCompletedFeed();
      status = "DRY RUN: simulated four-pollen batch at cluster " + minTag + "; no tip claimed";
      show(); return true;
    }
    HiveShotController shot = new HiveShotController(clock.seconds(), HiveAutoConfig.FEED_PULSE_SECONDS,
        4, requireTip, gateMotor == null ? 6 : PreloadedHiveAutoConfig.SHOOT_BATCH_TIMEOUT_SECONDS,
        requireHighTag);
    double shotTime = clock.seconds(), lastRealTime = shotTime, feedStarted = shotTime;
    boolean wasFeeding = false;
    AutoStepProgress progress = skipStalledSteps() ? new AutoStepProgress(shotTime, PreloadedHiveAutoConfig.STEP_STUCK_SECONDS) : null;
    GateFeedProgress feedProgress = gateMotor == null ? null : new GateFeedProgress(
        RobotConfig.GateMotor.TICKS_PER_REVOLUTION,
        (PreloadedHiveAutoConfig.GATE_REVERSED ? -1 : 1) * PreloadedHiveAutoConfig.GATE_RPM);
    boolean accounted = false;
    follower.holdPoint(pose(target), false);
    try {
      while (opModeIsActive() && clock.seconds() < scoringDeadline()) {
        follower.update(); // Drive/heading hold continues while the feeder waits; no sleeps/worker threads.
        if (pan != null) { pan.setTrackingEnabled(shot.getState() == HiveShotController.State.WAIT_HIGH); }
        updateTags();
        if (!healthy()) { return false; }
        double now = clock.seconds();
        if (gateMotor != null) {
          if (wasFeeding && now - feedStarted >= PreloadedHiveAutoConfig.FEED_PROGRESS_FAULT_SECONDS) {
            status = "Gate feed made insufficient progress: " + actionFailureNextStep();
            return false;
          }
          // Keep the gate's recovery state machine running throughout an interrupted feed.
          gateMotor.setState(shot.feederOn(), PreloadedHiveAutoConfig.GATE_REVERSED,
              PreloadedHiveAutoConfig.GATE_RPM);
          if (gateMotor.getRecoveryState() == GateJamRecoveryController.State.FAULT) {
            status = "Gate jam persists: " + actionFailureNextStep();
            return false;
          }
          if (wasFeeding) {
            boolean advancing = gateMotor.getRecoveryState() == GateJamRecoveryController.State.RUNNING
                && Math.abs(gateMotor.getActualRpm()) >= PreloadedHiveAutoConfig.GATE_RPM
                    * RobotConfig.GateMotor.JAM_MIN_SPEED_FRACTION;
            double advanced = feedProgress.update(gateMotor.getPositionTicks(), advancing, now - lastRealTime);
            shotTime += advanced;
            if (progress != null && advanced > 0) { progress.progress(now); }
          } else { shotTime += now - lastRealTime; }
        } else { shotTime = now; }
        lastRealTime = now;
        detector.update(now, tags.getResultTimestamp(), tags.getObservations());
        boolean rpmReady = singleShooter != null
            ? Double.isFinite(singleShooter.getActualRpm())
                && Math.abs(singleShooter.getActualRpm() - (singleShooter.isReversed() ? -1 : 1)
                    * singleShooter.getTargetRpm()) <= 150
            : Double.isFinite(shooter.getActualRpm1())
            && Double.isFinite(shooter.getActualRpm2())
            && Math.abs(shooter.getActualRpm1() - HiveAutoConfig.SHOOT_RPM_1) <= 150
            && Math.abs(shooter.getActualRpm2() - HiveAutoConfig.SHOOT_RPM_2) <= 150;
        Pose current = follower.getPose();
        double angle = Math.toRadians(target.getHeadingDegrees()) - current.getHeading();
        boolean poseReady = positionWithinTolerance(Math.hypot(target.getX() - current.getX(), target.getY() - current.getY()))
            && Math.abs(Math.atan2(Math.sin(angle), Math.cos(angle))) <= Math.toRadians(5);
        shot.update(shotTime, tags.isConnected(), detector.isHighConfirmed() && detector.isHighVisible(),
            detector.isLowCandidate(), detector.isTipped(), rpmReady, poseReady);
        if (progress != null) {
          double rpmError = Math.abs(singleShooter.getActualRpm() - singleShooter.getCommandedRpm());
          progress.shooting(now, shot.getState(), shot.getCompletedPulses(), rpmError);
          if (progress.expired(now)) {
            status = "Step skipped: shooting/tag/feed made no progress for 5 seconds";
            return false;
          }
        }
        if (singleShooter != null) { singleShooter.setActive(shot.continuousShooterOn()); }
        else { shooter.setActive(shot.shooterOn()); }
        setFeed(shot.feederOn(), shot);
        if (feedProgress != null && shot.feederOn() && !wasFeeding) {
          feedProgress.start(gateMotor.getPositionTicks());
          feedStarted = now;
        }
        wasFeeding = shot.feederOn();
        telemetry.addData("Cluster / Locked Tag", "%d-%d / %d", minTag, minTag + 3, detector.getLockedId());
        telemetry.addData("Shot State / Commanded Pulses", "%s / %d", shot.getState(), shot.getPulses());
        telemetry.addData("Completed Feed Pulses (estimated pollen)", "%d / 4", shot.getCompletedPulses());
        telemetry.addData("Tip Required After This Batch", requireTip);
        telemetry.addData("Shot tag-height gate", requireHighTag ? "HIGH tag required" : "Fixed four-feed backup batch");
        if (singleShooter != null) {
          telemetry.addData("Shoot1 target / actual RPM", "%.0f / %.0f",
              (singleShooter.isReversed() ? -1 : 1) * singleShooter.getTargetRpm(), singleShooter.getActualRpm());
        } else {
          telemetry.addData("Actual Shooter RPM", "%.0f / %.0f", shooter.getActualRpm1(), shooter.getActualRpm2());
        }
        status = "Attempting hive tip: " + shot.getState();
        show();
        if (shot.isDone()) {
          if (shot.isTipConfirmed()) { confirmedTips++; }
          if (shot.getState() == HiveShotController.State.COMPLETE && shot.getCompletedPulses() == 4
              && (!requireTip || shot.isTipConfirmed())) {
            // Only a fully completed four-pulse batch empties expected inventory.
            recordCompletedFeed();
            accounted = true;
            // Early tipping invalidates a planned refill into this cell; do not shoot into a low cell.
            if (!requireTip && shot.isTipConfirmed()) {
              status = "Unexpected partial-sequence tip: " + actionFailureNextStep(); return false;
            }
            return true;
          }
          status = "Batch interrupted or tip unconfirmed: " + actionFailureNextStep(); return false;
        }
        idle();
      }
      status = "Parking reserve reached: stop shooting"; return false;
    } finally {
      if (!accounted) { inventory.invalidate(); }
      finishActionMechanisms(); follower.breakFollowing();
    }
  }

  /** Fresh timing and gate recovery for every shooting phase, including after failed earlier phases. */
  private boolean shootContinuously(int minTag, HiveTipDetector detector, double feedSeconds) {
    holdMechanisms(); // HOLD clears a previous gate jam fault/retry latch before this new attempt.
    singleShooter.setState(true, PreloadedHiveAutoConfig.SHOOT_REVERSED, PreloadedHiveAutoConfig.SHOOT_RPM);
    double now = clock.seconds(), previousTime = now;
    ContinuousAutoShot shot = new ContinuousAutoShot(now, feedSeconds,
        PreloadedHiveAutoConfig.SHOOT_BATCH_TIMEOUT_SECONDS);
    AutoStepProgress progress = new AutoStepProgress(now, PreloadedHiveAutoConfig.STEP_STUCK_SECONDS);
    GateFeedProgress travel = new GateFeedProgress(RobotConfig.GateMotor.TICKS_PER_REVOLUTION,
        (PreloadedHiveAutoConfig.GATE_REVERSED ? -1 : 1) * PreloadedHiveAutoConfig.GATE_RPM);
    boolean wasFeeding = false, tipPreviouslyConfirmed = detector.isTipped();
    follower.holdPoint(pose(target), false);
    try {
      while (opModeIsActive() && clock.seconds() < scoringDeadline()) {
        follower.update();
        if (!healthy()) { return false; }
        try {
          updateTags();
          detector.update(clock.seconds(), tags.getResultTimestamp(), tags.getObservations());
        } catch (RuntimeException visionError) {
          telemetry.addData("Shot vision unavailable", visionError.getMessage());
        } // Vision is telemetry only for continuous batches; tag loss does not prevent feeding.
        now = clock.seconds();
        gateMotor.setState(shot.feederOn(), PreloadedHiveAutoConfig.GATE_REVERSED, PreloadedHiveAutoConfig.GATE_RPM);
        boolean running = gateMotor.getRecoveryState() == GateJamRecoveryController.State.RUNNING;
        double advance = wasFeeding ? travel.update(gateMotor.getPositionTicks(), running, now-previousTime) : 0;
        previousTime = now;
        double rpmError = Math.abs(singleShooter.getActualRpm() - singleShooter.getCommandedRpm());
        Pose current = follower.getPose();
        double angle = Math.toRadians(target.getHeadingDegrees()) - current.getHeading();
        boolean poseReady = positionWithinTolerance(Math.hypot(target.getX()-current.getX(), target.getY()-current.getY()))
            && Math.abs(Math.atan2(Math.sin(angle), Math.cos(angle))) <= Math.toRadians(5);
        shot.update(now, Double.isFinite(rpmError) && rpmError <= 150, poseReady, advance,
            gateMotor.getRecoveryState() == GateJamRecoveryController.State.FAULT);
        progress.continuousShooting(now, shot.feederOn(), shot.getFedSeconds(), rpmError);
        if (!shot.isDone() && progress.expired(now)) {
          status = "Continuous shot stalled for 5 seconds: " + actionFailureNextStep(); return false;
        }
        singleShooter.setActive(keepShooterSpunUp() || shot.shooterOn());
        if (!shot.feederOn()) {
          gateMotor.setState(false, PreloadedHiveAutoConfig.GATE_REVERSED, PreloadedHiveAutoConfig.GATE_RPM);
        }
        if (shot.feederOn() && !wasFeeding) {
          travel.start(gateMotor.getPositionTicks());
          gateMotor.setState(true, PreloadedHiveAutoConfig.GATE_REVERSED, PreloadedHiveAutoConfig.GATE_RPM);
          running = gateMotor.getRecoveryState() == GateJamRecoveryController.State.RUNNING;
        }
        autoIntake.setState(shot.intakeOn(running), IntakeSubsystem.Direction.FORWARD);
        wasFeeding = shot.feederOn();
        telemetry.addData("Shot cluster", "%d-%d", minTag, minTag+3);
        telemetry.addData("Continuous shot state", shot.getState());
        telemetry.addData("Continuous feed time / target", "%.2f / %.2f s", shot.getFedSeconds(),
            feedSeconds);
        telemetry.addData("Shot tag gate", "Disabled; tag/tip observations are telemetry only");
        telemetry.addData("Shot nectar count", "Unknown: continuous timed feed");
        status = "Continuous shooting: " + shot.getState();
        show();
        if (shot.isDone()) {
          if (!tipPreviouslyConfirmed && detector.isTipped()) { confirmedTips++; }
          return shot.getState() == ContinuousAutoShot.State.COMPLETE;
        }
        idle();
      }
      status = "STOP/parking deadline: interrupt continuous shooting"; return false;
    } finally {
      inventory.invalidate(); // Continuous feeding cannot prove that exactly four nectars were discharged.
      finishActionMechanisms();
      follower.breakFollowing();
    }
  }

  /** Intake creep and bounded dwell; updates continue without sleeps. */
  private boolean pickup(Waypoint destination) {
    if (!inventory.canPickup() && !recovery.allowsUnknownInventory()) {
      status = "Pickup blocked by four-element limit"; return false;
    }
    boolean accounted = false;
    try {
      follower.setMaxPower(pickupDrivePower(currentStage));
      GardenPickupWindow gardenWindow = currentStage == Stage.GARDEN_PICKUP && usesGateFeeder()
          ? new GardenPickupWindow(clock.seconds(), PreloadedHiveAutoConfig.GARDEN_PICKUP_MAX_SECONDS) : null;
      boolean encoderLimitedFlower = usesEncoderLimitedFlowerPickup()
          && FlowerServoSubsystem.isFlowerPickup(currentStage) && autoIntake != null;
      int flowerStartTicks = encoderLimitedFlower ? autoIntake.getEncoderTicks() : 0;
      FlowerPickupCycle flowerCycle = encoderLimitedFlower ? new FlowerPickupCycle(flowerStartTicks,
          autoIntake.getEncoderTicksPerRevolution(), PreloadedHiveAutoConfig.FLOWER_PICKUP_APPROACHES,
          PreloadedHiveAutoConfig.FLOWER_PICKER_APPROACHES_PER_REVOLUTION, clock.seconds(),
          PreloadedHiveAutoConfig.FLOWER_PICKUP_TIMEOUT_SECONDS) : null;
      if (autoIntake != null && intakeRunsDuringPickupApproach(currentStage)) {
        autoIntake.setState(true, IntakeSubsystem.Direction.FORWARD);
      }
      if (pickupIntake != null) { pickupIntake.setPower(HiveAutoConfig.PICKUP_INTAKE_POWER); }
      boolean arrived = move(destination, false, pickupPositionToleranceInches(), false, gardenWindow,
          flowerCycle);
      if (gardenWindow != null) {
        if (!healthy() || movementFault || clock.seconds() >= scoringDeadline()) { return false; }
        if (!arrived && !gardenWindow.expired(clock.seconds())) { return false; }
        if (arrived) {
          follower.holdPoint(pose(destination), false);
          while (opModeIsActive() && !gardenWindow.expired(clock.seconds())) {
            follower.update();
            updateTags();
            if (!healthy() || clock.seconds() >= scoringDeadline()) { return false; }
            telemetry.addData("Garden intake time remaining", "%.2f s", gardenWindow.remaining(clock.seconds()));
            status = "Garden pickup: collect within 2-second budget; count unmeasured";
            show(); idle();
          }
        }
        if (!healthy()) { return false; }
        // This short best-effort pickup has no counting sensor; do not claim four were collected.
        inventory.invalidate();
        accounted = true;
        status = "Garden pickup finished: continue with collected pollen; count unknown";
        return true;
      }
      if (!arrived) { return false; }
      if (mechanismsEnabled() && encoderLimitedFlower) {
        follower.holdPoint(pose(destination), false);
        // Count contacts produced during the intake-on 8-inch approach. If fewer than four
        // occurred in motion, keep running at the target for only the remaining contacts.
        if (!flowerCycle.complete(autoIntake.getEncoderTicks())) {
          autoIntake.setState(true, IntakeSubsystem.Direction.FORWARD);
        }
        while (opModeIsActive() && !flowerCycle.complete(autoIntake.getEncoderTicks())
            && !flowerCycle.expired(clock.seconds())) {
          follower.update();
          updateTags();
          if (!healthy() || clock.seconds() >= scoringDeadline()) {
            status = "Flower pickup interrupted; no refill assumed: " + actionFailureNextStep(); return false;
          }
          Pose p = follower.getPose();
          double angle = Math.toRadians(destination.getHeadingDegrees()) - p.getHeading();
          if (!positionWithinTolerance(Math.hypot(destination.getX() - p.getX(), destination.getY() - p.getY()),
              pickupPositionToleranceInches())
              || Math.abs(Math.atan2(Math.sin(angle), Math.cos(angle))) > Math.toRadians(5)) {
            status = "Flower pickup pose drift; no refill assumed: " + actionFailureNextStep(); return false;
          }
          telemetry.addData("Flower picker contacts", "%.2f / %d",
              flowerCycle.approaches(autoIntake.getEncoderTicks()), flowerCycle.getTargetApproaches());
          telemetry.addData("Flower intake revolutions", "%.2f",
              flowerCycle.revolutions(autoIntake.getEncoderTicks()));
          status = "Flower pickup: four encoder-counted picker contacts";
          show(); idle();
        }
        autoIntake.setState(false, IntakeSubsystem.Direction.FORWARD);
        if (!flowerCycle.complete(autoIntake.getEncoderTicks())) {
          status = "Flower pickup failed: intake did not complete four picker contacts before timeout";
          return false;
        }
      } else if (mechanismsEnabled() && !skipsPickupHold(currentStage)) {
        follower.holdPoint(pose(destination), false);
        double started = clock.seconds();
        while (opModeIsActive() && clock.seconds() - started < HiveAutoConfig.PICKUP_HOLD_SECONDS) {
          follower.update();
          updateTags();
          if (!healthy() || clock.seconds() >= scoringDeadline()) {
            status = "Pickup interrupted; no refill assumed: " + actionFailureNextStep(); return false;
          }
          Pose p = follower.getPose();
          double angle = Math.toRadians(destination.getHeadingDegrees()) - p.getHeading();
          if (!positionWithinTolerance(Math.hypot(destination.getX() - p.getX(), destination.getY() - p.getY()),
              pickupPositionToleranceInches())
              || Math.abs(Math.atan2(Math.sin(angle), Math.cos(angle))) > Math.toRadians(5)) {
            status = "Pickup pose drift; no refill assumed: " + actionFailureNextStep(); return false;
          }
          status = "Timed pickup: expected four pollen (not sensor counted)";
          show(); idle();
        }
      }
      if (!healthy() || clock.seconds() >= scoringDeadline()) { return false; }
      if (inventory.canPickup()) { inventory.recordPickup(); }
      else { inventory.invalidate(); } // Continuing cannot reconstruct actual contents after an error.
      accounted = true;
      status = !mechanismsEnabled() ? "DRY RUN: simulated four-pollen refill"
          : skipsPickupHold(currentStage) ? "Single-pass field pickup complete"
          : "Calibrated timed refill complete";
      return true;
    } finally {
      if (!accounted) { inventory.invalidate(); }
      finishActionMechanisms();
      follower.breakFollowing();
      follower.setMaxPower(HiveAutoConfig.MAX_DRIVE_POWER);
    }
  }

  private boolean healthy() {
    Pose p = follower.getPose();
    boolean ready = opModeIsActive() && clock.seconds() < autoBudgetSeconds()
        && pinpoint.getDeviceStatus() == GoBildaPinpointDriver.DeviceStatus.READY
        && Double.isFinite(p.getX()) && Double.isFinite(p.getY()) && Double.isFinite(p.getHeading());
    if (!ready) {
      movementFault = true;
      status = "ABORTED: STOP, time budget or Pinpoint fault";
    }
    return ready;
  }

  private void recordCompletedFeed() {
    if (inventory.isKnown() && inventory.getRemaining() == PollenBatchInventory.CAPACITY) {
      inventory.recordFed(4);
    } else { inventory.invalidate(); }
  }

  private String actionFailureNextStep() {
    return continueAfterStageErrors() ? "stop mechanisms, attempt next stage if drive healthy"
        : "stop scoring, attempt parking if drive healthy";
  }

  private double commandedTranslationPower() {
    // Motor order LF/LR/RF/RR: cancel the pure rotation component before testing translation.
    double lf = driveMotors[0].getPower(), lr = driveMotors[1].getPower();
    double rf = driveMotors[2].getPower(), rr = driveMotors[3].getPower();
    return Math.hypot((lf + lr + rf + rr) / 4, (lf - lr - rf + rr) / 4);
  }

  private static boolean validate(BiobuzzFieldMap field, List<Waypoint> points) {
    for (Waypoint p : points) { if (!field.footprintInsideField(p)) { return false; } }
    return true;
  }

  private double scoringDeadline() {
    return autoBudgetSeconds() - HiveAutoConfig.PARK_RESERVE_SECONDS;
  }

  private void setFeed(boolean on) {
    setFeed(on, null);
  }

  private void setFeed(boolean on, HiveShotController shot) {
    double power = on ? HiveAutoConfig.FEED_POWER : 0;
    boolean advancing = true;
    if (gateMotor != null) {
      gateMotor.setState(on, PreloadedHiveAutoConfig.GATE_REVERSED, PreloadedHiveAutoConfig.GATE_RPM);
      // Intake pauses while the gate clears the obstruction; keep nectar away from the shooter.
      advancing = gateMotor.getRecoveryState() == GateJamRecoveryController.State.RUNNING
          && Double.isFinite(gateMotor.getActualRpm())
          && Math.abs(gateMotor.getActualRpm()) >= PreloadedHiveAutoConfig.GATE_RPM
              * RobotConfig.GateMotor.JAM_MIN_SPEED_FRACTION;
      if (!advancing) { power = 0; }
    }
    if (autoIntake != null) {
      autoIntake.setState(shot != null && shot.intakeOn(advancing), IntakeSubsystem.Direction.FORWARD);
    }
    if (intakeFeeder != null) { intakeFeeder.setPower(power); }
  }

  private void updateTags() {
    if (tags != null) { tags.update(); }
    if (pan != null) { pan.update(); }
  }

  private void holdMechanisms() {
    if (autoIntake != null) { autoIntake.setState(false, IntakeSubsystem.Direction.FORWARD); }
    if (gateMotor != null) {
      gateMotor.setState(false, PreloadedHiveAutoConfig.GATE_REVERSED, PreloadedHiveAutoConfig.GATE_RPM);
    }
    if (intakeFeeder != null) { intakeFeeder.setPower(0); }
    if (pickupIntake != null) { pickupIntake.setPower(0); }
    if (shooter != null) { shooter.stop(); }
    if (singleShooter != null) {
      if (keepShooterSpunUp() && mechanismsEnabled() && opModeIsActive()) {
        singleShooter.setState(true, PreloadedHiveAutoConfig.SHOOT_REVERSED,
            PreloadedHiveAutoConfig.SHOOT_RPM);
      } else { singleShooter.stop(); }
    }
  }

  private void finishActionMechanisms() {
    if (opModeIsActive() && !movementFault) { holdMechanisms(); }
    else { stopMechanisms(); }
  }

  private void stopMechanisms() {
    // STOP/fault/final cleanup releases torque; never capture a new holding target here.
    if (autoIntake != null) { autoIntake.stop(); }
    if (gateMotor != null) { gateMotor.stop(); }
    if (intakeFeeder != null) { intakeFeeder.setPower(0); }
    if (pickupIntake != null) { pickupIntake.setPower(0); }
    if (shooter != null) { shooter.stop(); }
    if (singleShooter != null) { singleShooter.stop(); }
    if (flowerServo != null) { flowerServo.stop(); }
  }

  private void show() {
    telemetry.addData("Status", status);
    if (power != null) { power.add(telemetry, (currentStage == null ? "INIT/park" : currentStage.name()) + ": " + status); }
    telemetry.addData("Continue after stage errors", continueAfterStageErrors());
    if (recovery != null) {
      telemetry.addData("Failed actions / last failure", "%d / %s", recovery.getFailures(), recovery.getLastFailure());
    }
    telemetry.addData("Stage", currentStage == null ? "INIT" : currentStage);
    if (flowerServo != null) {
      telemetry.addData("Flower servo PWM", flowerServo.isEnabled() ? "ENABLED" : "DISABLED");
      telemetry.addData("Flower servo command", Double.isFinite(flowerServo.getCommandedPosition())
          ? String.format(java.util.Locale.US, "%.3f", flowerServo.getCommandedPosition()) : "None until Play");
    }
    telemetry.addData("Approach waypoint", "%d / %d", waypointIndex, waypointCount);
    telemetry.addData("Expected Pollen / Limit", inventory.isKnown()
        ? inventory.getRemaining() + " / 4 (timing model, not sensor)" : "UNKNOWN: interrupted batch/pickup");
    telemetry.addData("Completed Batch Feed Estimate", inventory.getTotalFed());
    if (singleShooter != null) {
      telemetry.addData("Auto Shoot1", singleShooter.isActive() ? "SPINNING" : "OFF");
      telemetry.addData("Auto Shoot1 target / actual RPM", "%.0f / %.0f", singleShooter.getCommandedRpm(), singleShooter.getActualRpm());
    }
    if (autoIntake != null) {
      telemetry.addData("Auto intake", autoIntake.isHolding() ? "HOLD POSITION" : autoIntake.isEnabled() ? "RUN FORWARD" : "OFF");
      telemetry.addData("Intake target / actual RPM", "%.0f / %.0f", autoIntake.getCommandedRpm(), autoIntake.getActualRpm());
      if (autoIntake.isHolding()) {
        telemetry.addData("Intake hold target / error", "%d / %d ticks", autoIntake.getHoldPositionTicks(), autoIntake.getHoldErrorTicks());
      }
    }
    if (gateMotor != null) {
      telemetry.addData("Gate recovery / retries", "%s / %d", gateMotor.getRecoveryState(), gateMotor.getRecoveryAttempts());
      telemetry.addData("Gate output / actual RPM", "%.0f / %.0f", gateMotor.getOutputRpm(), gateMotor.getActualRpm());
      telemetry.addData("Gate recovery cycles", gateMotor.getRecoveryCount());
      telemetry.addData("Camera", "Fixed at center %.3f; fresh matching mount required", CameraPanConfig.CENTER_POSITION);
    }
    if (Double.isInfinite(autoBudgetSeconds())) {
      telemetry.addData("Practice elapsed time", "%.1f s (no overall deadline)", clock.seconds());
    } else {
      telemetry.addData("AUTO Time / Budget", "%.1f / %.0f s", clock.seconds(), autoBudgetSeconds());
    }
    if (Double.isInfinite(legTimeoutSeconds())) {
      telemetry.addData("Movement leg timeout", "DISABLED for untimed field test; STOP to abort");
    } else {
      telemetry.addData("Movement leg timeout", "%.0f s", legTimeoutSeconds());
    }
    telemetry.addData("Position tolerance", "%.1f in (heading tolerance 5 deg)", positionToleranceInches());
    telemetry.addData("Pickup position tolerance", "%.1f in", pickupPositionToleranceInches());
    telemetry.addData("Vision-confirmed transitions (not official score)", confirmedTips);
    telemetry.addData("Limelight Position Fix", fixStatus);
    if (tags != null) {
      if (pan != null) { CameraPanTelemetry.add(telemetry, pan, tags); }
      telemetry.addData("Limelight Connected / Visible Tags", "%s / %d", tags.isConnected(), tags.getObservations().size());
      Pose robot = follower.getPose();
      for (org.firstinspires.ftc.teamcode.localization.AprilTagObservation tag : tags.getObservations()) {
        // "field XY" assumes the current odometry pose is right: use it when measuring the tag map.
        double[] tagXY = HiveTagRelocalizer.tagFromRobot(robot.getX(), robot.getY(),
            tag.getForwardInches(), tag.getLeftInches(), robot.getHeading());
        telemetry.addData("Tag " + tag.getId(),
            "fwd %.1f, left %.1f, height %.1f in; field XY (%.1f, %.1f)",
            tag.getForwardInches(), tag.getLeftInches(),
            tag.getHeightInches() + HiveAutoConfig.ROBOT_ORIGIN_HEIGHT_INCHES, tagXY[0], tagXY[1]);
      }
    }
    FieldLocationTelemetry.add(telemetry, follower.getPose(), pinpoint, "Hive route", target, false);
    telemetry.update();
  }

  private static Pose pose(Waypoint p) { return new Pose(p.getX(), p.getY(), Math.toRadians(p.getHeadingDegrees())); }
  private static Waypoint waypoint(Pose p) { return new Waypoint(p.getX(), p.getY(), FieldHeading.fromRadians(p.getHeading())); }
}
