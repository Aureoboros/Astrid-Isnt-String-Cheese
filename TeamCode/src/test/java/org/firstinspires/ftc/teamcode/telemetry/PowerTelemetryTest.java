package org.firstinspires.ftc.teamcode.telemetry;

import static org.junit.Assert.*;
import java.util.Collections;
import org.junit.Test;

public final class PowerTelemetryTest {
  private static final class Hub implements PowerTelemetry.HubIO {
    double volts = 14, amps = 1;
    int reads;
    boolean unavailable;
    public String name() { return "Control Hub"; }
    public double volts() { reads++; if (unavailable) { throw new IllegalStateException("disconnected"); } return volts; }
    public double amps() { reads++; return amps; }
  }
  private static final class Motor implements PowerTelemetry.MotorIO {
    double amps = 0;
    int reads;
    public String name() { return "intake"; }
    public double amps() { reads++; return amps; }
  }
  @Test public void capturesLoadAndStateAtLowestSampleEvenAfterVoltageRecovers() {
    Hub hub = new Hub(); Motor motor = new Motor(); double[] now = {0};
    PowerTelemetry power = new PowerTelemetry(Collections.singletonList(hub), Collections.singletonList(motor), () -> now[0]);
    power.sample("idle");
    now[0] = .5; hub.volts = 10; motor.amps = 7;
    power.sample("intake jammed");
    now[0] = 1; hub.volts = 13; motor.amps = .2;
    power.sample("recovered");
    assertEquals(10, power.getMinimumVoltage(), 0);
    assertEquals("intake 7.00", power.getMinimumLoad());
    assertEquals("intake jammed", power.getMinimumContext());
  }
  @Test public void hardwareReadsAreLimitedToEveryHalfSecond() {
    Hub hub = new Hub(); Motor motor = new Motor(); double[] now = {0};
    PowerTelemetry power = new PowerTelemetry(Collections.singletonList(hub), Collections.singletonList(motor), () -> now[0]);
    assertTrue(power.sample("first"));
    for (int i=1; i<10; i++) { now[0]=i*.05; assertFalse(power.sample("cached")); }
    assertEquals(2, hub.reads); assertEquals(1, motor.reads);
    now[0] = .5; assertTrue(power.sample("next"));
    assertEquals(4, hub.reads); assertEquals(2, motor.reads);
  }
  @Test public void disconnectedZeroAndNonfiniteReadingsDoNotOverwriteRealVoltageMinimum() {
    Hub hub = new Hub(); Motor motor = new Motor(); double[] now = {0};
    PowerTelemetry power = new PowerTelemetry(Collections.singletonList(hub), Collections.singletonList(motor), () -> now[0]);
    power.sample("good");
    now[0]=.5; hub.volts=0; power.sample("SDK placeholder");
    now[0]=1; hub.volts=Double.NaN; motor.amps=Double.NaN; power.sample("bad readings");
    now[0]=1.5; hub.unavailable=true; power.sample("disconnected");
    assertEquals(14, power.getMinimumVoltage(), 0);
    assertEquals("good", power.getMinimumContext());
  }
}
