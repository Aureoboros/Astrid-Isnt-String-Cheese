package org.firstinspires.ftc.teamcode.localization;

/** Fixed field heading: 0 along +X, left/CCW positive, right/CW negative. */
public final class FieldHeading {
  private FieldHeading() {}

  /** Signed degrees in [-180, 180]; preserves either equivalent endpoint and invalid inputs. */
  public static double degrees(double heading) {
    if (!Double.isFinite(heading)) { return heading; }
    double result = heading % 360;
    if (result > 180) { result -= 360; }
    if (result < -180) { result += 360; }
    return result == 0 ? 0 : result;
  }

  public static double fromRadians(double heading) { return degrees(Math.toDegrees(heading)); }
}
