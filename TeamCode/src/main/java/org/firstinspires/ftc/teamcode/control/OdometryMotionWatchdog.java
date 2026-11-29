package org.firstinspires.ftc.teamcode.control;

/** Detects commanded translation with a frozen reported position, not general leg timeouts. */
public final class OdometryMotionWatchdog {
  private final double timeoutSeconds, minimumMotionInches;
  private double anchorX, anchorY, lastMotionTime;
  private boolean watching, fault;

  public OdometryMotionWatchdog(double timeoutSeconds, double minimumMotionInches) {
    if (!Double.isFinite(timeoutSeconds) || timeoutSeconds <= 0
        || !Double.isFinite(minimumMotionInches) || minimumMotionInches <= 0) {
      throw new IllegalArgumentException("Positive finite motion thresholds required");
    }
    this.timeoutSeconds = timeoutSeconds;
    this.minimumMotionInches = minimumMotionInches;
  }

  /** Caller enables only for substantial translation commands outside arrival tolerance. */
  public boolean update(double now, double x, double y, boolean translationCommanded) {
    if (fault) { return true; }
    if (!Double.isFinite(now) || !Double.isFinite(x) || !Double.isFinite(y)) {
      fault = true; return true;
    }
    if (!translationCommanded) { watching = false; return false; }
    if (!watching || Math.hypot(x - anchorX, y - anchorY) >= minimumMotionInches) {
      anchorX = x; anchorY = y; lastMotionTime = now; watching = true;
    } else if (now - lastMotionTime >= timeoutSeconds) { fault = true; }
    return fault;
  }
}
