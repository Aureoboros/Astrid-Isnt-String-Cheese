package org.firstinspires.ftc.teamcode.control;

/** One independent continuous feed phase. Tag state and previous batch outcomes do not gate it. */
public final class ContinuousAutoShot {
  public enum State { SPIN_UP, FEED, COMPLETE, FAILED }
  private final double started, feedDuration, timeout;
  private double lastTime, readySince = -1, fedSeconds;
  private State state = State.SPIN_UP;

  public ContinuousAutoShot(double now, double feedDuration, double timeout) {
    if (!Double.isFinite(now) || !Double.isFinite(feedDuration) || feedDuration <= 0
        || !Double.isFinite(timeout) || timeout <= feedDuration) {
      throw new IllegalArgumentException("Invalid continuous shooting duration/timeout");
    }
    started = lastTime = now; this.feedDuration = feedDuration; this.timeout = timeout;
  }

  /** Advance is credited forward gate travel expressed in seconds; recovery reverse does not count. */
  public void update(double now, boolean rpmReady, boolean poseReady, double advance, boolean gateFault) {
    if (isDone()) { return; }
    if (!Double.isFinite(now) || now < lastTime || !Double.isFinite(advance) || advance < 0
        || gateFault || now-started >= timeout) { state = State.FAILED; return; }
    double elapsed = now-lastTime; lastTime = now;
    if (state == State.SPIN_UP) {
      if (!rpmReady || !poseReady) { readySince = -1; }
      else if (readySince < 0) { readySince = now; }
      else if (now-readySince >= .25) { state = State.FEED; }
    } else {
      // Once feeding begins, speed droop/tag loss does not introduce pulse gaps.
      fedSeconds += Math.min(advance, elapsed);
      if (fedSeconds + 1e-9 >= feedDuration) { state = State.COMPLETE; }
    }
  }

  public State getState() { return state; }
  public double getFedSeconds() { return fedSeconds; }
  public boolean isDone() { return state == State.COMPLETE || state == State.FAILED; }
  public boolean shooterOn() { return !isDone(); }
  public boolean feederOn() { return state == State.FEED; }
  public boolean intakeOn(boolean gateRunning) {
    return state == State.SPIN_UP || (state == State.FEED && gateRunning);
  }
}
