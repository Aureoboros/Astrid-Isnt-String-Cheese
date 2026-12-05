package org.firstinspires.ftc.teamcode.localization;
import static org.junit.Assert.*;
import com.google.gson.JsonParser;
import org.junit.Test;
public final class LimelightFieldPoseTest {
  private com.google.gson.JsonObject json(String value) {
    return new JsonParser().parse(value).getAsJsonObject();
  }
  @Test public void recordedImpossibleMt1DoesNotReplaceUsableMt2TranslationOrIndependentHeading() {
    com.google.gson.JsonObject raw=json("{\"botpose_tagcount\":4,"
        +"\"botpose\":[-2.0494021293744042,-0.12329308895704341,0.6610223800940352,2.1197,40.684,5.0367],"
        +"\"botpose_orb\":[-1.1497391051279875,0.23881110792944638,0,0,0,0]}");
    assertNull(LimelightFieldPose.fromFrame(raw));
    PoseEstimate p=LimelightFieldPose.fromMegaTag2Frame(raw,-90);
    assertEquals(-45.26531909952707,p.getX(),1e-8);
    assertEquals(0.23881110792944638/.0254,p.getY(),1e-9);
    assertEquals(-90,p.getHeadingDegrees(),0);
    assertEquals(0,raw.getAsJsonArray("botpose_orb").get(5).getAsDouble(),0);
    assertTrue(LimelightFieldPose.describeMegaTag2Frame(raw,-90).contains("MegaTag2 + Pinpoint"));
  }
  @Test public void mt2RejectsUnknownHeadingMissingPoseUnmappedAndInvalidTranslation() {
    assertNull(LimelightFieldPose.fromMegaTag2Frame(json("{\"botpose_tagcount\":1,\"botpose_orb\":[0,0,0,0,0,0]}"),Double.NaN));
    for(String raw:new String[] {"{}", "{\"botpose_tagcount\":1}",
        "{\"botpose_tagcount\":1,\"botpose_orb\":[0,0,0]}",
        "{\"botpose_tagcount\":0,\"botpose_orb\":[0,0,0,0,0,0]}",
        "{\"botpose_tagcount\":1,\"botpose_orb\":[null,0,0,0,0,0]}"}) {
      assertNull(LimelightFieldPose.fromMegaTag2Frame(json(raw),0));
    }
  }
  @Test public void aResetFromMt2PreservesPinpointHeadingWhileResettingFieldTranslation() {
    AbsolutePoseReset reset=new AbsolutePoseReset(5,4,2,5,72); reset.begin(0);
    for(int i=0;i<5;i++) {
      double heading=40+i*.2;
      com.google.gson.JsonObject raw=json("{\"botpose_tagcount\":2,\"botpose_orb\":[-0.9906,0.1778,0,0,0,0]}");
      reset.update(.1+i*.01,true,true,false,i,new PoseEstimate(0,0,heading),
          LimelightFieldPose.fromMegaTag2Frame(raw,heading));
    }
    PoseEstimate correction=reset.takeCorrection();
    assertEquals(-39,correction.getX(),1e-9); assertEquals(7,correction.getY(),1e-9);
    assertEquals(40.8,correction.getHeadingDegrees(),1e-9);
  }
  private String describe(String json) {
    return LimelightFieldPose.describeFrame(new JsonParser().parse(json).getAsJsonObject());
  }
  @Test public void visibleTagsDoNotHideMissingMapAndRejectedPoseDiagnostics() {
    assertTrue(describe("{\"Fiducial\":[{\"fID\":34},{\"fID\":35},{\"fID\":36}],\"botpose_tagcount\":0,\"botpose\":[0,0,0,0,0,0]}").contains("No mapped tags"));
    assertTrue(describe("{\"botpose_tagcount\":3,\"botpose\":[0,0,0.2,0,0,0]}").contains("Robot Z"));
    assertTrue(describe("{\"botpose_tagcount\":3,\"botpose\":[0,0,0,0,45,0]}").contains("roll/pitch"));
    assertTrue(describe("{\"botpose_tagcount\":3,\"botpose\":[2,0,0,0,0,0]}").contains("outside +/-72"));
  }
  @Test public void diagnosesMalformedAndValidMappedFramesIncludingFieldOrigin() {
    assertTrue(describe("{}").contains("Missing botpose_tagcount"));
    assertTrue(describe("{\"botpose_tagcount\":1}").contains("Missing/malformed botpose"));
    assertTrue(describe("{\"botpose_tagcount\":3,\"botpose\":[0,0,0,0,0,0]}").contains("Valid raw field pose"));
  }
  private PoseEstimate frame(String json) { return LimelightFieldPose.fromFrame(new JsonParser().parse(json).getAsJsonObject()); }
  @Test public void convertsMappedMetersToSignedFieldInchesAndKeepsYaw() {
    PoseEstimate p = LimelightFieldPose.fromMeters(1, .635, -.381, 0, 0, 0, -90);
    assertEquals(25, p.getX(), 1e-9); assertEquals(-15, p.getY(), 1e-9); assertEquals(-90, p.getHeadingDegrees(), 0);
  }
  @Test public void realMappedOriginIsAllowed() {
    assertNotNull(frame("{\"botpose_tagcount\":1,\"botpose\":[0,0,0,0,0,0]}"));
  }
  @Test public void unmappedDefaultZerosAreRejected() {
    assertNull(frame("{\"botpose_tagcount\":0,\"botpose\":[0,0,0,0,0,0]}"));
  }
  @Test public void missingAndMalformedBotposeAreRejectedInsteadOfSdkFallbackOrigin() {
    assertNull(frame("{\"botpose_tagcount\":1}"));
    assertNull(frame("{\"botpose_tagcount\":1,\"botpose\":[0,0,0]}"));
    assertNull(frame("{\"botpose_tagcount\":1,\"botpose\":null}"));
    assertNull(frame("{\"botpose_tagcount\":1,\"botpose\":[0,0,0,0,0,\"bad\"]}"));
    assertNull(frame("{\"botpose\":[0,0,0,0,0,0]}"));
  }
  @Test public void nonfiniteAndImplausibleRobotHeightOrTiltAreRejected() {
    assertNull(LimelightFieldPose.fromMeters(1, Double.NaN, 0, 0, 0, 0, 0));
    assertNull(LimelightFieldPose.fromMeters(1, 0, 0, 0, 0, 0, Double.POSITIVE_INFINITY));
    assertNull(LimelightFieldPose.fromMeters(1, 0, 0, .2, 0, 0, 0));
    assertNull(LimelightFieldPose.fromMeters(1, 0, 0, 0, 16, 0, 0));
    assertNull(LimelightFieldPose.fromMeters(1, 0, 0, 0, 0, -16, 0));
  }
}
