package org.firstinspires.ftc.teamcode.control;

/** Bounds waits without bounding successful travel: only meaningful progress renews the deadline. */
public final class AutoStepProgress {
  private final double maxStuckSeconds;
  private double lastProgress, bestPositionError = Double.POSITIVE_INFINITY;
  private double bestHeadingError = Double.POSITIVE_INFINITY;
  private double bestRpmError = Double.POSITIVE_INFINITY;
  private int bestShotPhase = -1, completedPulses;
  private double bestContinuousFeed;

  public AutoStepProgress(double now, double maxStuckSeconds) {
    if (!Double.isFinite(now) || !Double.isFinite(maxStuckSeconds) || maxStuckSeconds <= 0) {
      throw new IllegalArgumentException("Invalid autonomous progress deadline");
    }
    this.maxStuckSeconds = maxStuckSeconds;
    lastProgress = now;
  }
  public void progress(double now) { lastProgress = now; }
  public void movement(double now, double positionError, double headingErrorDegrees) {
    if (positionError <= bestPositionError - 0.1) { bestPositionError = positionError; progress(now); }
    if (headingErrorDegrees <= bestHeadingError - 1) { bestHeadingError = headingErrorDegrees; progress(now); }
  }
  public boolean expired(double now) { return now - lastProgress >= maxStuckSeconds; }
  public void shooting(double now, HiveShotController.State state, int pulsesCompleted, double rpmError) {
    if (pulsesCompleted > completedPulses) {
      completedPulses = pulsesCompleted; bestShotPhase = -1; progress(now);
    }
    // Flickering high-tag evidence can bounce WAIT_HIGH/SPIN_UP without advancing the batch.
    if (state.ordinal() > bestShotPhase) { bestShotPhase = state.ordinal(); progress(now); }
    if (rpmError <= bestRpmError - 50) { bestRpmError = rpmError; progress(now); }
  }

  public void continuousShooting(double now, boolean feeding, double fedSeconds, double rpmError) {
    int phase = feeding ? 1 : 0;
    if (phase > bestShotPhase) { bestShotPhase = phase; progress(now); }
    if (fedSeconds > bestContinuousFeed + .01) { bestContinuousFeed = fedSeconds; progress(now); }
    if (rpmError <= bestRpmError - 50) { bestRpmError = rpmError; progress(now); }
  }
}
