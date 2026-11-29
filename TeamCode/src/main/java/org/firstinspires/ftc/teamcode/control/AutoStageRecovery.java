package org.firstinspires.ftc.teamcode.control;

/** Best-effort route continuation; never overrides STOP or a drivetrain/localization fault. */
public final class AutoStageRecovery {
  private final boolean enabled;
  private int failures;
  private String lastFailure = "none";

  public AutoStageRecovery(boolean enabled) { this.enabled = enabled; }
  public boolean allowsUnknownInventory() { return enabled; }
  public boolean mayContinue(boolean completed, boolean driveHealthy, String stage, String reason) {
    if (!completed) { failures++; lastFailure = stage + ": " + reason; }
    return driveHealthy && (completed || enabled);
  }
  public int getFailures() { return failures; }
  public String getLastFailure() { return lastFailure; }
}
