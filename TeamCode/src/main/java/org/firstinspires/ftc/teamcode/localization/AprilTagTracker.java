package org.firstinspires.ftc.teamcode.localization;

import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.LLResultTypes;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.google.gson.JsonParser;
import com.google.gson.JsonObject;
import java.util.ArrayList;
import java.util.Collections;
import java.util.List;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose3D;
import org.firstinspires.ftc.robotcore.external.navigation.Position;
import org.firstinspires.ftc.teamcode.config.RobotConfig;

/** Reads robot-relative AprilTag measurements without modifying the robot's odometry pose. */
public final class AprilTagTracker {
  private final Limelight3A limelight;
  private List<AprilTagObservation> observations = Collections.emptyList();
  private List<AprilTagAim> aimTargets = Collections.emptyList();
  private CameraMountPose frameMount;
  private PanPoseGate panGate;
  private double resultTimestamp = Double.NaN;
  private PoseEstimate fieldPose;
  private int mappedTagCount;
  private String fieldPoseStatus = "No Limelight frame yet";
  private LimelightHeadingPublisher fieldHeadingPublisher;
  private final boolean pipelineSwitchSucceeded;
  private final String idFilterStatus;

  public AprilTagTracker(HardwareMap hardwareMap) {
    this(hardwareMap, RobotConfig.Hardware.LIMELIGHT);
  }

  public AprilTagTracker(HardwareMap hardwareMap, String deviceName) {
    limelight = hardwareMap.get(Limelight3A.class, deviceName);
    limelight.setPollRateHz(RobotConfig.Localization.POLL_RATE_HZ);
    pipelineSwitchSucceeded =
        limelight.pipelineSwitch(RobotConfig.Localization.APRILTAG_PIPELINE);
    idFilterStatus = !pipelineSwitchSucceeded
        ? "FAILED: pipeline switch failed"
        : LimelightPipelineConfiguration.apply(
            RobotConfig.Localization.LIMELIGHT_API_HOST,
            RobotConfig.Localization.APRILTAG_PIPELINE,
            RobotConfig.Localization.ALLOW_ALL_APRILTAG_IDS,
            RobotConfig.Localization.APRILTAG_SIZE_MM);
  }

  public void start() {
    limelight.start();
  }

  public void stop() {
    if (fieldHeadingPublisher != null) { fieldHeadingPublisher.close(); }
    limelight.stop();
    observations = Collections.emptyList();
    aimTargets = Collections.emptyList();
    frameMount = null;
    resultTimestamp = Double.NaN;
    fieldPose = null; mappedTagCount = 0;
    fieldPoseStatus = "Limelight stopped";
  }

  public void update() {
    LLResult result = limelight.getLatestResult();
    if (result == null
        || !result.isValid()
        || result.getStaleness() > RobotConfig.Localization.APRILTAG_RESULT_STALE_MS) {
      observations = Collections.emptyList();
      aimTargets = Collections.emptyList();
      frameMount = null;
      resultTimestamp = Double.NaN;
      fieldPose = null; mappedTagCount = 0;
      fieldPoseStatus = "No valid fresh Limelight frame";
      return;
    }

    List<AprilTagObservation> currentObservations = new ArrayList<>();
    List<AprilTagAim> currentAimTargets = new ArrayList<>();
    fieldPose = null;
    try {
      JsonObject frame = new JsonParser().parse(result.toString()).getAsJsonObject();
      frameMount = CameraMountPose.fromFrame(frame);
      if (fieldHeadingPublisher == null) {
        fieldPose = LimelightFieldPose.fromFrame(frame);
        fieldPoseStatus = LimelightFieldPose.describeFrame(frame);
      } else {
        double heading=fieldHeadingPublisher.headingForFrame(result.getTimestamp());
        fieldPose = LimelightFieldPose.fromMegaTag2Frame(frame, heading);
        fieldPoseStatus = Double.isFinite(heading)
            ? LimelightFieldPose.describeMegaTag2Frame(frame, heading)
            : "MegaTag2: waiting for acknowledged, fresh Pinpoint field heading and new frame";
      }
    } catch (RuntimeException malformed) {
      frameMount = null; fieldPoseStatus = "Malformed Limelight frame JSON";
    }
    for (LLResultTypes.FiducialResult fiducial : result.getFiducialResults()) {
      if (Double.isFinite(fiducial.getTargetXDegrees())) {
        currentAimTargets.add(new AprilTagAim(fiducial.getFiducialId(), fiducial.getTargetXDegrees()));
      }
      Pose3D targetPose = fiducial.getTargetPoseRobotSpace();
      if (targetPose == null) {
        continue;
      }

      Position targetPosition = targetPose.getPosition().toUnit(DistanceUnit.INCH);
      currentObservations.add(
          AprilTagObservation.fromLimelightRobotSpaceInches(
              fiducial.getFiducialId(),
              targetPosition.x,
              targetPosition.y,
              targetPosition.z,
              fiducial.getTargetXDegrees(),
              fiducial.getTargetYDegrees()));
    }
    observations = Collections.unmodifiableList(currentObservations);
    aimTargets = Collections.unmodifiableList(currentAimTargets);
    resultTimestamp = result.getTimestamp();
    mappedTagCount = result.getBotposeTagCount();
  }

  /** Limelight frame timestamp; repeated polls of one frame must not count as new evidence. */
  public double getResultTimestamp() { return isRobotPoseReady() ? resultTimestamp : Double.NaN; }

  public double getAimFrameTimestamp() { return resultTimestamp; }
  public List<AprilTagAim> getAimTargets() { return aimTargets; }
  public int getMappedTagCount() { return mappedTagCount; }
  public String getFieldPoseStatus() {
    return isRobotPoseReady() ? fieldPoseStatus
        : "Field pose withheld: camera mount is not centered, settled and verified";
  }
  public PoseEstimate getFieldPose() { return isRobotPoseReady() ? fieldPose : null; }
  /** Enables MegaTag2 using a physically initialized field heading; never use vision yaw here. */
  public void updateFieldHeading(double headingDegrees) {
    if (fieldHeadingPublisher == null) {
      fieldHeadingPublisher = new LimelightHeadingPublisher(limelight::updateRobotOrientation, () -> {
        LLResult latest=limelight.getLatestResult();
        return latest == null ? Double.NaN : latest.getTimestamp();
      });
    }
    fieldHeadingPublisher.request(headingDegrees);
  }
  public void attachPanGate(PanPoseGate gate) { panGate = gate; }
  public boolean isRobotPoseReady() {
    return panGate == null || panGate.ready(frameMount, resultTimestamp, System.nanoTime() / 1e9);
  }

  public List<AprilTagObservation> getObservations() {
    return isRobotPoseReady() ? observations : Collections.emptyList();
  }

  /** Returns the requested tag observation, or {@code null} when that tag is not visible. */
  public AprilTagObservation getObservation(int tagId) {
    for (AprilTagObservation observation : getObservations()) {
      if (observation.getId() == tagId) {
        return observation;
      }
    }
    return null;
  }

  /** Returns the nearest visible tag, or {@code null} when no tag is visible. */
  public AprilTagObservation getNearestObservation() {
    AprilTagObservation nearest = null;
    for (AprilTagObservation observation : getObservations()) {
      if (nearest == null || observation.getRangeInches() < nearest.getRangeInches()) {
        nearest = observation;
      }
    }
    return nearest;
  }

  public boolean isConnected() {
    return limelight.isConnected();
  }

  public boolean didPipelineSwitchSucceed() { return pipelineSwitchSucceeded; }

  public String getIdFilterStatus() { return idFilterStatus; }
}
