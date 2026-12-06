package org.firstinspires.ftc.teamcode.control;

/** Bounded stationary read retries. Never resets the device or invents a field origin. */
public final class PinpointRecovery {
  public enum State { RETRYING, RECOVERED, FAILED, STOPPED }
  private final double started, attemptSeconds, readSeconds, stableSeconds;
  private final double referenceX, referenceY, referenceHeading, maxJump, maxHeadingJump;
  private final int maxAttempts, requiredSamples;
  private State state = State.RETRYING;
  private int attempts, samples;
  private double nextRead, stableStarted, anchorX, anchorY, anchorHeading;
  private double x, y, heading;

  public PinpointRecovery(double now, int maxAttempts, double attemptSeconds, double readSeconds,
      double stableSeconds, int requiredSamples, double x, double y, double heading,
      double maxJump, double maxHeadingJump) {
    if (maxAttempts <= 0 || !(attemptSeconds > 0) || !(readSeconds > 0)
        || !(stableSeconds > 0) || requiredSamples < 2) { throw new IllegalArgumentException("Invalid recovery limits"); }
    started = nextRead = now;
    this.maxAttempts = maxAttempts; this.attemptSeconds = attemptSeconds;
    this.readSeconds = readSeconds; this.stableSeconds = stableSeconds;
    this.requiredSamples = requiredSamples;
    referenceX = x; referenceY = y; referenceHeading = heading;
    this.maxJump = maxJump; this.maxHeadingJump = maxHeadingJump;
    if (!finite(x, y, heading)) { state = State.FAILED; }
  }

  /** Call every idle loop, including when no read is due. STOP always wins. */
  public boolean readDue(double now, boolean active) {
    if (!active) { state = State.STOPPED; return false; }
    if (state != State.RETRYING) { return false; }
    if (now - started >= maxAttempts * attemptSeconds) { state = State.FAILED; return false; }
    int attempt = 1 + (int)((now - started) / attemptSeconds);
    if (attempt != attempts) { attempts = attempt; samples = 0; }
    if (now < nextRead) { return false; }
    nextRead = now + readSeconds;
    return true;
  }

  /** ready includes a successful identity read, READY status, and valid live pose/velocity. */
  public void sample(double now, boolean ready, double x, double y, double heading) {
    if (state != State.RETRYING) { return; }
    if (now - started >= maxAttempts * attemptSeconds) { state = State.FAILED; return; }
    if (!ready || !finite(x, y, heading)
        || Math.hypot(x-referenceX, y-referenceY) > maxJump
        || angle(heading-referenceHeading) > maxHeadingJump) { samples = 0; return; }
    if (samples == 0 || Math.hypot(x-anchorX, y-anchorY) > 1
        || angle(heading-anchorHeading) > 3) {
      stableStarted = now; anchorX = x; anchorY = y; anchorHeading = heading; samples = 0;
    }
    samples++;
    this.x = x; this.y = y; this.heading = heading;
    if (samples >= requiredSamples && now - stableStarted >= stableSeconds) { state = State.RECOVERED; }
  }

  private static boolean finite(double x, double y, double h) {
    return Double.isFinite(x) && Double.isFinite(y) && Double.isFinite(h);
  }
  private static double angle(double degrees) {
    return Math.abs(Math.toDegrees(Math.atan2(Math.sin(Math.toRadians(degrees)), Math.cos(Math.toRadians(degrees)))));
  }
  public State getState() { return state; }
  public int getAttempts() { return attempts; }
  public int getStableSamples() { return samples; }
  public double getX() { return x; }
  public double getY() { return y; }
  public double getHeading() { return heading; }
}
