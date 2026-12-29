package org.firstinspires.ftc.teamcode.localization;

/**
 * Repeatedly acquires a stable mapped-tag pose during the autonomous INIT phase.
 * A failed/noisy attempt never replaces the configured route start; it simply retries.
 */
public final class AutonomousInitPoseLocalizer {
  private static final double RETRY_DELAY_SECONDS = 0.25;
  private static final double REFRESH_DELAY_SECONDS = 0.50;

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
   * Returns a newly accepted correction once, or {@code null}. After success it continues taking
   * fresh samples so the last stable pose before Play wins if the robot was repositioned in INIT.
   */
  public PoseEstimate update(double nowSeconds, boolean pinpointReady, boolean limelightConnected,
      boolean cameraReady, double frameTimestamp, PoseEstimate odometry, PoseEstimate fieldPose) {
    if (!Double.isFinite(nowSeconds)) { return null; }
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
      nextAttemptSeconds = nowSeconds + REFRESH_DELAY_SECONDS;
      return correction;
    }
    if (!samples.isActive()) { nextAttemptSeconds = nowSeconds + RETRY_DELAY_SECONDS; }
    return null;
  }

  public boolean hasAbsolutePose() { return lastApplied != null; }
  public PoseEstimate getLastApplied() { return lastApplied; }
  public double getLastAppliedSeconds() { return lastAppliedSeconds; }
  public int getFrameCount() { return samples.getFrameCount(); }
  public String getStatus() {
    return hasAbsolutePose() ? "ABSOLUTE POSE READY; refreshing: " + samples.getStatus()
        : "Using configured start until vision locks: " + samples.getStatus();
  }
}
