package org.firstinspires.ftc.teamcode.control;

/** Encoder-bounded flower collection: convert shaft travel into physical picker contacts. */
public final class FlowerPickupCycle {
  private final int startTicks;
  private final double ticksPerRevolution;
  private final int targetApproaches;
  private final double approachesPerRevolution;
  private final double startedSeconds;
  private final double timeoutSeconds;

  public FlowerPickupCycle(int startTicks, double ticksPerRevolution, int targetApproaches,
      double approachesPerRevolution, double startedSeconds, double timeoutSeconds) {
    if (!Double.isFinite(ticksPerRevolution) || ticksPerRevolution <= 0 || targetApproaches <= 0
        || !Double.isFinite(approachesPerRevolution) || approachesPerRevolution <= 0
        || !Double.isFinite(startedSeconds) || !Double.isFinite(timeoutSeconds) || timeoutSeconds <= 0) {
      throw new IllegalArgumentException("Valid encoder scale, picker geometry, count and timing required");
    }
    this.startTicks = startTicks;
    this.ticksPerRevolution = ticksPerRevolution;
    this.targetApproaches = targetApproaches;
    this.approachesPerRevolution = approachesPerRevolution;
    this.startedSeconds = startedSeconds;
    this.timeoutSeconds = timeoutSeconds;
  }

  public double revolutions(int currentTicks) {
    return Math.abs((long) currentTicks - startTicks) / ticksPerRevolution;
  }

  public double approaches(int currentTicks) { return revolutions(currentTicks) * approachesPerRevolution; }
  public boolean complete(int currentTicks) { return approaches(currentTicks) >= targetApproaches; }
  public boolean expired(double nowSeconds) { return nowSeconds - startedSeconds >= timeoutSeconds; }
  public int getTargetApproaches() { return targetApproaches; }
}
