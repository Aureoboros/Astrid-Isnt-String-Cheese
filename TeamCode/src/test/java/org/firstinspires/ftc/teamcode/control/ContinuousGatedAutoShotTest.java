package org.firstinspires.ftc.teamcode.control;

import static org.junit.Assert.*;
import org.junit.Test;
import org.firstinspires.ftc.teamcode.config.PreloadedHiveAutoConfig;
import org.firstinspires.ftc.teamcode.config.RobotConfig;

/** Production shot/feed/jam controllers together, using simulated motor encoder feedback. */
public final class ContinuousGatedAutoShotTest {
  private final double ticks = RobotConfig.GateMotor.TICKS_PER_REVOLUTION;
  private final double rpm = PreloadedHiveAutoConfig.GATE_REVERSED
      ? -PreloadedHiveAutoConfig.GATE_RPM : PreloadedHiveAutoConfig.GATE_RPM;
  private GateJamRecoveryController gate() {
    return new GateJamRecoveryController(ticks, .4, .5, .2, .1, .15, .1, 60, 2, 5, 3);
  }
  private ContinuousAutoShot run(GateJamRecoveryController gate, boolean temporaryJam, boolean permanentJam) {
    gate.stop(); // Same stage-boundary reset used by GateMotorSubsystem HOLD.
    ContinuousAutoShot shot = new ContinuousAutoShot(0, PreloadedHiveAutoConfig.CONTINUOUS_SHOOT_FEED_SECONDS, 20);
    GateFeedProgress travel = new GateFeedProgress(ticks, rpm);
    double position = 0, previousOutput = 0;
    boolean wasFeeding = false;
    for (int i=1; i<2100; i++) {
      double now = i*.01;
      double actual = permanentJam || (temporaryJam && now<1.8) ? 0 : previousOutput;
      position += actual*ticks/60*.01;
      int encoder = (int)Math.round(position);
      gate.update(shot.feederOn() ? rpm : 0, actual, encoder, now);
      boolean running = gate.getState() == GateJamRecoveryController.State.RUNNING;
      double advance = wasFeeding ? travel.update(encoder, running, .01) : 0;
      shot.update(now, true, true, advance, gate.getState() == GateJamRecoveryController.State.FAULT);
      if (shot.feederOn() && !wasFeeding) { travel.start(encoder); }
      previousOutput = gate.update(shot.feederOn() ? rpm : 0, actual, encoder, now);
      wasFeeding = shot.feederOn();
      if (shot.isDone()) { return shot; }
      if (running && shot.feederOn()) {
        assertTrue(shot.intakeOn(true));
        assertEquals(rpm, gate.getOutputRpm(), 0); // No scheduled pulse gaps.
      }
    }
    fail("Continuous phase must finish or fail within its deadline"); return shot;
  }
  @Test public void continuousGateAndIntakeCompleteWithoutPulseGaps() {
    GateJamRecoveryController gate = gate();
    assertEquals(ContinuousAutoShot.State.COMPLETE, run(gate, false, false).getState());
    assertEquals(0, gate.getOutputRpm(), 0);
  }
  @Test public void temporaryJamRecoversWithoutCreditingReverseOrStoppedTravel() {
    GateJamRecoveryController gate = gate();
    ContinuousAutoShot shot = run(gate, true, false);
    assertEquals(ContinuousAutoShot.State.COMPLETE, shot.getState());
    assertTrue(gate.getRecoveryCount()>0);
    assertTrue(shot.getFedSeconds()+1e-9 >= PreloadedHiveAutoConfig.CONTINUOUS_SHOOT_FEED_SECONDS);
  }
  @Test public void firstPhaseGateFaultIsClearedAndNextThreePhasesFeedNormally() {
    GateJamRecoveryController gate = gate();
    assertEquals(ContinuousAutoShot.State.FAILED, run(gate, false, true).getState());
    assertEquals(3, gate.getRecoveryCount());
    for (int phase=0; phase<3; phase++) {
      assertEquals(ContinuousAutoShot.State.COMPLETE, run(gate, false, false).getState());
    }
  }
}
