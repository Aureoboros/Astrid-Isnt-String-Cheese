package org.firstinspires.ftc.teamcode.localization;

import java.util.concurrent.Executors;
import java.util.concurrent.ScheduledExecutorService;
import java.util.concurrent.TimeUnit;
import java.util.function.DoublePredicate;
import java.util.function.DoubleSupplier;

/** Sends the latest independent field heading off the control loop, without queuing old headings. */
public final class LimelightHeadingPublisher implements AutoCloseable {
  private static final double MAX_AGE_SECONDS = 0.25;
  private static final double MAX_HEADING_ERROR_DEGREES = 2;
  private final DoublePredicate send;
  private final DoubleSupplier frameTimestamp, clock;
  private final ScheduledExecutorService worker;
  private volatile Request requested;
  private volatile Acknowledgement acknowledged;
  private volatile boolean closed;
  private volatile long invalidation;

  private static final class Request {
    final double heading, time;
    Request(double heading, double time) { this.heading=heading; this.time=time; }
  }
  private static final class Acknowledgement {
    final double heading, oldFrame, time;
    Acknowledgement(double heading, double oldFrame, double time) {
      this.heading=heading; this.oldFrame=oldFrame; this.time=time;
    }
  }

  public LimelightHeadingPublisher(DoublePredicate send, DoubleSupplier frameTimestamp) {
    this(send, frameTimestamp, () -> System.nanoTime()/1e9, true);
  }

  LimelightHeadingPublisher(DoublePredicate send, DoubleSupplier frameTimestamp,
      DoubleSupplier clock, boolean background) {
    this.send=send; this.frameTimestamp=frameTimestamp; this.clock=clock;
    worker=background ? Executors.newSingleThreadScheduledExecutor(task -> {
      Thread thread=new Thread(task,"Limelight field heading"); thread.setDaemon(true); return thread;
    }) : null;
    if (worker != null) { worker.scheduleWithFixedDelay(this::publishOnce,0,50,TimeUnit.MILLISECONDS); }
  }

  /** Nonfinite input immediately closes the pose gate, for example on a Pinpoint fault. */
  public void request(double headingDegrees) {
    requested=new Request(FieldHeading.degrees(headingDegrees),clock.getAsDouble());
    if (!Double.isFinite(headingDegrees)) { invalidation++; acknowledged=null; }
  }

  void publishOnce() {
    Request request=requested;
    long epoch=invalidation;
    if (closed || request==null || !Double.isFinite(request.heading)
        || clock.getAsDouble()-request.time>MAX_AGE_SECONDS) { return; }
    try {
      if (!send.test(request.heading)) { acknowledged=null; return; }
      double floor=frameTimestamp.getAsDouble();
      Request latest=requested;
      if (!closed && epoch==invalidation && latest!=null && Double.isFinite(latest.heading)) {
        acknowledged=new Acknowledgement(request.heading,
            Double.isFinite(floor)?floor:Double.NEGATIVE_INFINITY,clock.getAsDouble());
      }
    } catch (RuntimeException failure) { acknowledged=null; }
  }

  /** Only a frame arriving after a successful orientation send can supply a field pose. */
  public double headingForFrame(double timestamp) {
    Request request=requested; Acknowledgement ack=acknowledged; double now=clock.getAsDouble();
    if (closed || request==null || ack==null || !Double.isFinite(request.heading)
        || !Double.isFinite(timestamp) || timestamp<=ack.oldFrame
        || now-request.time>MAX_AGE_SECONDS || now-ack.time>MAX_AGE_SECONDS
        || Math.abs(FieldHeading.degrees(request.heading-ack.heading))>MAX_HEADING_ERROR_DEGREES) {
      return Double.NaN;
    }
    return request.heading;
  }

  @Override public void close() {
    closed=true; acknowledged=null;
    if (worker!=null) { worker.shutdownNow(); }
  }
}
