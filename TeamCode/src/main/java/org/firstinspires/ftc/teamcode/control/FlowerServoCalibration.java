package org.firstinspires.ftc.teamcode.control;

/** Records candidate limits without moving automatically when a limit or preset is edited. */
public final class FlowerServoCalibration {
  private double min, center, max, start, position;
  private boolean enabled;
  private String status = "Disabled; enable after Play to apply provisional start";

  public FlowerServoCalibration(double min, double center, double max, double start) {
    this.min=min; this.center=center; this.max=max; this.start=start; position=start;
    if (!isConsistent()) { throw new IllegalArgumentException("Invalid flower servo calibration"); }
  }
  public void toggleEnabled() { enabled=!enabled; status=enabled?"Enabled; manual position control":"PWM disabled"; }
  public boolean nudge(double delta, boolean explore) {
    if (!enabled || !Double.isFinite(delta) || delta==0) { return false; }
    double requested=position+delta;
    if (explore) { requested=Math.max(0,Math.min(1,requested)); }
    else if (position<min) {
      if (delta<0) { status="Outside window: hold left trigger to explore farther"; return false; }
      requested=Math.min(min,requested); // Return gradually; never jump on releasing exploration.
    } else if (position>max) {
      if (delta>0) { status="Outside window: hold left trigger to explore farther"; return false; }
      requested=Math.max(max,requested);
    } else { requested=Math.max(min,Math.min(max,requested)); }
    if (requested==position) { status="Position limit reached"; return false; }
    position=requested; status=explore?"Exploring 0..1 with small manual steps":"Manual step";
    return true;
  }
  public void recordMin() {
    if (!enabled) { return; }
    if (position>=max) { status="MIN rejected: record a larger MAX first"; return; }
    min=position; status="Candidate MIN recorded";
  }
  public void recordMax() {
    if (!enabled) { return; }
    if (position<=min) { status="MAX rejected: record a smaller MIN first"; return; }
    max=position; status="Candidate MAX recorded";
  }
  public void recordCenter() { if(enabled) { center=position; status="Candidate CENTER recorded"; } }
  public void recordStart() { if(enabled) { start=position; status="Candidate START recorded"; } }
  public boolean goToStart() { return goTo(start); }
  public boolean goToCenter() { return goTo(center); }
  private boolean goTo(double value) {
    if (!enabled) { return false; }
    if (value<min || value>max) { status="Preset outside recorded window; update calibration first"; return false; }
    position=value; status="Preset applied"; return true;
  }
  public boolean isConsistent() {
    return Double.isFinite(min)&&Double.isFinite(center)&&Double.isFinite(max)&&Double.isFinite(start)
        &&min>=0&&min<center&&center<max&&max<=1&&start>=min&&start<=max;
  }
  public boolean isEnabled() { return enabled; }
  public double getPosition() { return position; }
  public double getMin() { return min; }
  public double getCenter() { return center; }
  public double getMax() { return max; }
  public double getStart() { return start; }
  public String getStatus() { return status; }
}
