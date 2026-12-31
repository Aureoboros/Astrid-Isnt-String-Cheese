package org.firstinspires.ftc.teamcode.control;

/** Encoder-bounded flower collection: count output-shaft revolutions in either encoder direction. */
public final class FlowerPickupCycle {
  private final int startTicks;
  private final double ticksPerRevolution;
  private final int targetRevolutions;
  private final double startedSeconds;
  private final double timeoutSeconds;

  public FlowerPickupCycle(int startTicks, double ticksPerRevolution, int targetRevolutions,
      double startedSeconds, double timeoutSeconds) {
    if (!Double.isFinite(ticksPerRevolution) || ticksPerRevolution <= 0 || targetRevolutions <= 0
        || !Double.isFinite(startedSeconds) || !Double.isFinite(timeoutSeconds) || timeoutSeconds <= 0) {
      throw new IllegalArgumentException("Valid encoder scale, revolution count and timing required");
    }
    this.startTicks = startTicks;
    this.ticksPerRevolution = ticksPerRevolution;
    this.targetRevolutions = targetRevolutions;
    this.startedSeconds = startedSeconds;
    this.timeoutSeconds = timeoutSeconds;
  }

  public double revolutions(int currentTicks) {
    return Math.abs((long) currentTicks - startTicks) / ticksPerRevolution;
  }

  public boolean complete(int currentTicks) { return revolutions(currentTicks) >= targetRevolutions; }
  public boolean expired(double nowSeconds) { return nowSeconds - startedSeconds >= timeoutSeconds; }
  public int getTargetRevolutions() { return targetRevolutions; }
}
