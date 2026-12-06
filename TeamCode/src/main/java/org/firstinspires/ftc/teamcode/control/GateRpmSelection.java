package org.firstinspires.ftc.teamcode.control;

/** INIT-only gate RPM selection: one step per press across either controller. */
public final class GateRpmSelection {
  private final double step, maxRpm;
  private double rpm;
  private boolean previousDecrease, previousIncrease;

  public GateRpmSelection(double initialRpm, double step, double maxRpm) {
    if (!Double.isFinite(initialRpm) || !Double.isFinite(step) || step <= 0
        || !Double.isFinite(maxRpm) || maxRpm <= 0) {
      throw new IllegalArgumentException("Invalid gate RPM selection settings");
    }
    this.step = step; this.maxRpm = maxRpm;
    rpm = Math.max(0, Math.min(maxRpm, initialRpm));
  }

  public void update(boolean decrease, boolean increase) {
    if (decrease != increase) {
      if (decrease && !previousDecrease) { rpm = Math.max(0, rpm - step); }
      if (increase && !previousIncrease) { rpm = Math.min(maxRpm, rpm + step); }
    }
    previousDecrease = decrease; previousIncrease = increase;
  }
  public double getRpm() { return rpm; }
}
