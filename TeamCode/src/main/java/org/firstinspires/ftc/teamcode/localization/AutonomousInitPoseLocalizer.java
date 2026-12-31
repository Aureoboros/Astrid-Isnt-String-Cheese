package org.firstinspires.ftc.teamcode.localization;

/**
 * Acquires one stable mapped-tag pose during the autonomous INIT phase.
 * A failed/noisy attempt never replaces the configured route start; it retries until the first
 * success. That accepted pose is then latched until Play or an explicit reset (alliance change).
 */
public final class AutonomousInitPoseLocalizer {
  private static final double RETRY_DELAY_SECONDS = 0.25;

  private final AbsolutePoseReset samples;
  private double nextAttemptSeconds;
  private double lastAppliedSeconds = Double.NaN;
  private PoseEstimate lastApplied;

  public AutonomousInitPoseLocalizer(int requiredFrames, double timeoutSeconds,
      double spreadInches, double headingSpreadDegrees, double fieldHalfSizeInches) {
    samples = new AbsolutePoseReset(requiredFrames, timeoutSeconds, spreadInches,
        headingSpreadDegrees, fieldHalfSizeInches);
  }

  /** Discard an old alliance/start solution and immediately start acquiring the new placement. */
  public void reset(double nowSeconds) {
    lastApplied = null;
    lastAppliedSeconds = Double.NaN;
    nextAttemptSeconds = nowSeconds;
    samples.begin(nowSeconds);
  }

  /**
   * Returns the first accepted correction once, or {@code null}. Once accepted, no more Limelight
   * samples are consumed until {@link #reset(double)} starts a new acquisition.
   */
  public PoseEstimate update(double nowSeconds, boolean pinpointReady, boolean limelightConnected,
      boolean cameraReady, double frameTimestamp, PoseEstimate odometry, PoseEstimate fieldPose) {
    if (!Double.isFinite(nowSeconds)) { return null; }
    if (hasAbsolutePose()) { return null; }
    if (!samples.isActive() && nowSeconds >= nextAttemptSeconds) { samples.begin(nowSeconds); }
    if (!samples.isActive()) { return null; }
    if (!pinpointReady) {
      samples.unavailable("Pinpoint not READY");
      nextAttemptSeconds = nowSeconds + RETRY_DELAY_SECONDS;
      return null;
    }
    samples.update(nowSeconds, limelightConnected, cameraReady, false,
        frameTimestamp, odometry, fieldPose);
    PoseEstimate correction = samples.takeCorrection();
    if (correction != null) {
      lastApplied = correction;
      lastAppliedSeconds = nowSeconds;
      return correction;
    }
    if (!samples.isActive()) { nextAttemptSeconds = nowSeconds + RETRY_DELAY_SECONDS; }
    return null;
  }

  public boolean hasAbsolutePose() { return lastApplied != null; }
  /** True when Play must retain the current Pinpoint pose instead of restoring a configured pose. */
  public boolean useLiveOdometryAtPlay() { return hasAbsolutePose(); }
  public PoseEstimate getLastApplied() { return lastApplied; }
  public double getLastAppliedSeconds() { return lastAppliedSeconds; }
  public int getFrameCount() { return samples.getFrameCount(); }
  public String getStatus() {
    return hasAbsolutePose() ? "ABSOLUTE POSE FINALIZED; Limelight stopped, Pinpoint live; waiting for Play"
        : "Using configured start until vision locks: " + samples.getStatus();
  }
}
