package org.firstinspires.ftc.teamcode.control;

/** One intake-on budget shared by the garden creep and its hold, never restarted on arrival. */
public final class GardenPickupWindow {
  private final double deadline;
  public GardenPickupWindow(double startedSeconds, double maxSeconds) {
    if (!Double.isFinite(startedSeconds) || !Double.isFinite(maxSeconds) || maxSeconds <= 0) {
      throw new IllegalArgumentException("Finite start and positive garden pickup duration required");
    }
    deadline = startedSeconds + maxSeconds;
  }
  public boolean expired(double nowSeconds) { return nowSeconds >= deadline; }
  public double remaining(double nowSeconds) { return Math.max(0, deadline - nowSeconds); }
}
