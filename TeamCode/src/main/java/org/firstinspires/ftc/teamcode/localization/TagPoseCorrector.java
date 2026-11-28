package org.firstinspires.ftc.teamcode.localization;

/** Periodic small field correction from multiple fresh, consistent poses while stationary. */
public final class TagPoseCorrector {
  public enum Result { BLOCKED, NO_DATA, MOVING, DUPLICATE, COLLECTING, OUTLIER, UNSTABLE, APPLIED, IN_AGREEMENT }
  private final double gain, headingGain, deadband, maxError, maxSpeed, maxTurn, fieldHalf;
  private final AbsolutePoseReset samples;
  private PoseEstimate previous;
  private double previousTime = Double.NaN, lastFrame = Double.NEGATIVE_INFINITY, error = Double.NaN;
  private Result result = Result.NO_DATA;

  public TagPoseCorrector(double gain, double headingGain, double deadband, double maxError,
      double maxSpeed, double maxTurn, double fieldHalf, int frames) {
    for (double value : new double[] {gain, headingGain}) {
      if (!Double.isFinite(value) || value < 0 || value > 1) { throw new IllegalArgumentException("Invalid correction gain"); }
    }
    for (double value : new double[] {deadband, maxError, maxSpeed, maxTurn, fieldHalf}) {
      if (!Double.isFinite(value) || value <= 0) { throw new IllegalArgumentException("Invalid correction limit"); }
    }
    this.gain = gain; this.headingGain = headingGain; this.deadband = deadband; this.maxError = maxError;
    this.maxSpeed = maxSpeed; this.maxTurn = maxTurn; this.fieldHalf = fieldHalf;
    samples = new AbsolutePoseReset(frames, 4, 2, 5, fieldHalf);
  }

  public PoseEstimate update(double now, double timestamp, PoseEstimate odo, PoseEstimate vision, boolean allowed) {
    double dt = now - previousTime;
    boolean measuredMotion = finite(odo) && finite(previous) && Double.isFinite(now) && dt > 0 && dt <= .5;
    boolean moving = measuredMotion && (Math.hypot(odo.getX() - previous.getX(), odo.getY() - previous.getY()) / dt > maxSpeed
        || Math.abs(wrap(odo.getHeadingDegrees() - previous.getHeadingDegrees())) / dt > maxTurn);
    previous = odo; previousTime = now;
    error = Double.NaN;
    if (!allowed) { return reject(Result.BLOCKED); }
    if (!measuredMotion || moving) { return reject(Result.MOVING); }
    if (!inside(odo) || !inside(vision) || !Double.isFinite(timestamp)) { return reject(Result.NO_DATA); }
    if (timestamp <= lastFrame) { result = Result.DUPLICATE; return null; }
    lastFrame = timestamp;
    error = Math.hypot(vision.getX() - odo.getX(), vision.getY() - odo.getY());
    if (error > maxError || Math.abs(wrap(vision.getHeadingDegrees() - odo.getHeadingDegrees())) > 10) {
      return reject(Result.OUTLIER);
    }
    if (!samples.isActive()) { samples.begin(now); }
    samples.update(now, true, true, false, timestamp, odo, vision);
    PoseEstimate measured = samples.takeCorrection();
    if (measured == null) {
      result = samples.isActive() ? Result.COLLECTING : Result.UNSTABLE; return null;
    }
    double dx = measured.getX() - odo.getX(), dy = measured.getY() - odo.getY();
    double dh = wrap(measured.getHeadingDegrees() - odo.getHeadingDegrees());
    error = Math.hypot(dx, dy);
    if (error <= deadband && Math.abs(dh * headingGain) <= 1) {
      result = Result.IN_AGREEMENT; return null;
    }
    result = Result.APPLIED;
    return new PoseEstimate(odo.getX() + gain * dx, odo.getY() + gain * dy,
        wrap(odo.getHeadingDegrees() + headingGain * dh));
  }
  private PoseEstimate reject(Result reason) { samples.unavailable(reason.name()); result = reason; return null; }
  public Result getResult() { return result; }
  public double getErrorInches() { return error; }
  private boolean inside(PoseEstimate p) { return finite(p) && Math.abs(p.getX()) <= fieldHalf && Math.abs(p.getY()) <= fieldHalf; }
  private static boolean finite(PoseEstimate p) {
    return p != null && Double.isFinite(p.getX()) && Double.isFinite(p.getY()) && Double.isFinite(p.getHeadingDegrees());
  }
  private static double wrap(double d) { return Math.toDegrees(Math.atan2(Math.sin(Math.toRadians(d)), Math.cos(Math.toRadians(d)))); }
}
