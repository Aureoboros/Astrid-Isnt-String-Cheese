package org.firstinspires.ftc.teamcode.localization;

import com.google.gson.JsonObject;
import com.google.gson.JsonArray;

/** Mapped Limelight botpose in the operator-confirmed Pedro field frame. */
public final class LimelightFieldPose {
  private LimelightFieldPose() {}

  /** MegaTag2 supplies translation; its yaw is an input, not an independent measurement. */
  public static PoseEstimate fromMegaTag2Frame(JsonObject frame, double pinpointHeadingDegrees) {
    if (!Double.isFinite(pinpointHeadingDegrees)) { return null; }
    return fromFrame(megaTag2Frame(frame, pinpointHeadingDegrees));
  }

  public static String describeMegaTag2Frame(JsonObject frame, double pinpointHeadingDegrees) {
    if (!Double.isFinite(pinpointHeadingDegrees)) { return "MegaTag2: waiting for independent field heading"; }
    return "MegaTag2 + Pinpoint heading: " + describeFrame(megaTag2Frame(frame, pinpointHeadingDegrees));
  }

  private static JsonObject megaTag2Frame(JsonObject frame, double heading) {
    JsonObject selected = new JsonObject();
    try {
      selected.add("botpose_tagcount", frame.get("botpose_tagcount"));
      JsonArray raw = frame.getAsJsonArray("botpose_orb");
      if (raw == null || raw.size() != 6) { return selected; }
      JsonArray pose = new JsonArray();
      for (int i=0; i<5; i++) { pose.add(raw.get(i)); }
      pose.add(FieldHeading.degrees(heading));
      selected.add("botpose", pose);
    } catch (RuntimeException malformed) { /* Shared parser reports missing/malformed data. */ }
    return selected;
  }

  /** Explain rejection separately from visible aiming tags; never invent an absolute field pose. */
  public static String describeFrame(JsonObject frame) {
    try {
      if (!frame.has("botpose_tagcount")) { return "Missing botpose_tagcount"; }
      int count = frame.get("botpose_tagcount").getAsInt();
      if (count < 1) { return "No mapped tags: check uploaded field map and detected IDs"; }
      JsonArray pose = frame.getAsJsonArray("botpose");
      if (pose == null || pose.size() != 6) { return "Missing/malformed botpose (requires 6 values)"; }
      double[] p = new double[6];
      for (int i=0; i<6; i++) {
        p[i] = pose.get(i).getAsDouble();
        if (!Double.isFinite(p[i])) { return "Nonfinite botpose value"; }
      }
      if (Math.abs(p[2]) > .1524) {
        return String.format(java.util.Locale.US, "Robot Z %.1f in exceeds 6 in: check field map/camera mount", p[2]/.0254);
      }
      if (Math.abs(p[3]) > 15 || Math.abs(p[4]) > 15) {
        return String.format(java.util.Locale.US, "Robot roll/pitch %.1f/%.1f deg exceeds 15 deg: check map/mount", p[3], p[4]);
      }
      if (Math.abs(p[0]/.0254) > 72 || Math.abs(p[1]/.0254) > 72) {
        return String.format(java.util.Locale.US, "Field X/Y %.1f/%.1f in outside +/-72: check map origin/axes", p[0]/.0254, p[1]/.0254);
      }
      return String.format(java.util.Locale.US, "Valid raw field pose: X %.1f Y %.1f in, heading %.1f deg, %d mapped tags",
          p[0]/.0254, p[1]/.0254, FieldHeading.degrees(p[5]), count);
    } catch (RuntimeException malformed) { return "Malformed field pose JSON"; }
  }

  /** Reject missing/malformed arrays rather than accepting SDK fallback zeros as the origin. */
  public static PoseEstimate fromFrame(JsonObject frame) {
    try {
      JsonArray pose = frame.getAsJsonArray("botpose");
      if (pose == null || pose.size() != 6) { return null; }
      return fromMeters(frame.get("botpose_tagcount").getAsInt(),
          pose.get(0).getAsDouble(), pose.get(1).getAsDouble(), pose.get(2).getAsDouble(),
          pose.get(3).getAsDouble(), pose.get(4).getAsDouble(), pose.get(5).getAsDouble());
    } catch (RuntimeException malformed) { return null; }
  }

  public static PoseEstimate fromMeters(int mappedTags, double x, double y, double z,
      double roll, double pitch, double yaw) {
    if (mappedTags < 1) { return null; }
    for (double value : new double[] {x, y, z, roll, pitch, yaw}) {
      if (!Double.isFinite(value)) { return null; }
    }
    if (Math.abs(z) > 0.1524 || Math.abs(roll) > 15 || Math.abs(pitch) > 15) { return null; }
    return new PoseEstimate(x / 0.0254, y / 0.0254, yaw);
  }
}
