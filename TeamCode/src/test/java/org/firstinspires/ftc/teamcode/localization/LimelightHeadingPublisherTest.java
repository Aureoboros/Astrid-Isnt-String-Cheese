package org.firstinspires.ftc.teamcode.localization;

import static org.junit.Assert.*;
import java.util.ArrayList;
import java.util.List;
import java.util.concurrent.atomic.AtomicBoolean;
import org.junit.Test;

public final class LimelightHeadingPublisherTest {
  private final double[] now={0}, timestamp={100};
  private final List<Double> sent=new ArrayList<>();
  private LimelightHeadingPublisher publisher() {
    return new LimelightHeadingPublisher(heading -> { sent.add(heading); return true; },
        () -> timestamp[0], () -> now[0], false);
  }

  @Test public void controlLoopOnlyRequestsAndPublisherSendsLatestHeadingWithoutQueue() {
    LimelightHeadingPublisher p=publisher();
    for (int i=0;i<=270;i++) { p.request(i); }
    assertTrue(sent.isEmpty());
    p.publishOnce();
    assertEquals(1,sent.size()); assertEquals(-90,sent.get(0),0);
    assertEquals(-90,p.headingForFrame(101),0);
  }

  @Test public void poseRequiresSuccessfulSendThenANewFrame() {
    LimelightHeadingPublisher p=publisher(); p.request(0);
    assertTrue(Double.isNaN(p.headingForFrame(101)));
    p.publishOnce();
    assertTrue(Double.isNaN(p.headingForFrame(99)));
    assertTrue(Double.isNaN(p.headingForFrame(100)));
    assertEquals(0,p.headingForFrame(101),0);
  }

  @Test public void rapidTurnsBlockOldHeadingFramesAndWrappedHeadingsRemainContinuous() {
    LimelightHeadingPublisher p=publisher(); p.request(0); p.publishOnce(); p.request(30);
    assertTrue(Double.isNaN(p.headingForFrame(101)));
    timestamp[0]=101; p.publishOnce(); assertEquals(30,p.headingForFrame(102),0);
    p.request(179); p.publishOnce(); p.request(-179);
    assertEquals(-179,p.headingForFrame(102),0);
  }

  @Test public void staleAcknowledgementOrStaleControlLoopBlocksPose() {
    LimelightHeadingPublisher p=publisher(); p.request(0); p.publishOnce();
    now[0]=.251; assertTrue(Double.isNaN(p.headingForFrame(101)));
    p.request(0); assertTrue(Double.isNaN(p.headingForFrame(101)));
    p.publishOnce(); assertEquals(0,p.headingForFrame(101),0);
    now[0]=.502; p.publishOnce(); assertEquals(2,sent.size());
    assertTrue(Double.isNaN(p.headingForFrame(102)));
  }

  @Test public void networkFailureBlocksPoseAndRecoveryRequiresSuccessfulSend() {
    AtomicBoolean success=new AtomicBoolean(false);
    LimelightHeadingPublisher p=new LimelightHeadingPublisher(h -> success.get(),
        () -> timestamp[0], () -> now[0], false);
    p.request(0); p.publishOnce(); assertTrue(Double.isNaN(p.headingForFrame(101)));
    success.set(true); p.publishOnce(); assertEquals(0,p.headingForFrame(101),0);
    success.set(false); p.publishOnce(); assertTrue(Double.isNaN(p.headingForFrame(101)));
  }

  @Test public void pinpointFaultInvalidatesBothCurrentPoseAndInFlightAcknowledgement() {
    LimelightHeadingPublisher[] holder=new LimelightHeadingPublisher[1];
    holder[0]=new LimelightHeadingPublisher(h -> {
      holder[0].request(Double.NaN); holder[0].request(0); return true;
    }, () -> timestamp[0], () -> now[0], false);
    holder[0].request(0); holder[0].publishOnce();
    assertTrue(Double.isNaN(holder[0].headingForFrame(101)));
    LimelightHeadingPublisher p=publisher(); p.request(0); p.publishOnce();
    p.request(Double.NaN); assertTrue(Double.isNaN(p.headingForFrame(101)));
    p.request(0); assertTrue(Double.isNaN(p.headingForFrame(101)));
  }

  @Test public void shutdownDiscardsInFlightSendAndCannotPublishAgain() {
    LimelightHeadingPublisher[] holder=new LimelightHeadingPublisher[1];
    holder[0]=new LimelightHeadingPublisher(h -> { holder[0].close(); return true; },
        () -> timestamp[0], () -> now[0], false);
    holder[0].request(0); holder[0].publishOnce();
    assertTrue(Double.isNaN(holder[0].headingForFrame(101)));
    LimelightHeadingPublisher p=publisher(); p.request(0); p.close(); p.publishOnce();
    assertTrue(sent.isEmpty());
  }

  @Test public void senderExceptionDoesNotEscapeIntoRobotControlOrLeaveAnAcceptedPose() {
    LimelightHeadingPublisher p=new LimelightHeadingPublisher(h -> { throw new IllegalStateException(); },
        () -> timestamp[0], () -> now[0], false);
    p.request(0); p.publishOnce(); assertTrue(Double.isNaN(p.headingForFrame(101)));
  }
}
