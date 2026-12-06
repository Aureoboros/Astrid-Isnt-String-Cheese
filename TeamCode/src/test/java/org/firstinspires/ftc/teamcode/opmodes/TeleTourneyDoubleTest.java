package org.firstinspires.ftc.teamcode.opmodes;

import static org.junit.Assert.*;
import com.qualcomm.robotcore.hardware.Gamepad;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import org.firstinspires.ftc.teamcode.control.TeleTourneyMechanismControls;
import org.junit.Test;

public final class TeleTourneyDoubleTest {
  @Test public void doubleModeRetainsDriveAndControlsWithOnlyGateSpeedChanged() {
    TeleTourney normal = new TeleTourney();
    TeleTourneyDouble doubled = new TeleTourneyDouble();
    assertEquals("TeleTourneyDouble", TeleTourneyDouble.class.getAnnotation(TeleOp.class).name());
    assertEquals(normal.getDrivePowerLimit(), doubled.getDrivePowerLimit(), 0);
    TeleTourneyMechanismControls standard = normal.createMechanismControls();
    TeleTourneyMechanismControls fast = doubled.createMechanismControls();
    assertEquals(40, standard.getGateRpm(), 0);
    assertEquals(80, fast.getGateRpm(), 0);
    assertEquals(standard.isShooterEnabled(), fast.isShooterEnabled());
    assertEquals(standard.isGateEnabled(), fast.isGateEnabled());
    assertEquals(standard.isIntakeEnabled(), fast.isIntakeEnabled());
    Gamepad first = new Gamepad(), second = new Gamepad();
    for (int step = 0; step < 6; step++) {
      first.x = first.y = first.b = first.back = first.a = first.dpad_up = step % 2 == 0;
      second.left_bumper = second.dpad_right = step % 2 == 0;
      standard.update(first, second);
      fast.update(first, second);
      assertEquals(standard.isIntakeEnabled(), fast.isIntakeEnabled());
      assertEquals(standard.isIntakeReversed(), fast.isIntakeReversed());
      assertEquals(standard.isShooterEnabled(), fast.isShooterEnabled());
      assertEquals(standard.isShooterReversed(), fast.isShooterReversed());
      assertEquals(standard.getShooterRpm(), fast.getShooterRpm(), 0);
      assertEquals(standard.isGateEnabled(), fast.isGateEnabled());
      assertEquals(standard.isGateReversed(), fast.isGateReversed());
      assertEquals(standard.isOdometryResetRequested(), fast.isOdometryResetRequested());
      assertEquals(standard.isTurretRightRequested(), fast.isTurretRightRequested());
      assertEquals(standard.getTurretPresetRequested(), fast.getTurretPresetRequested(), 0);
      assertEquals(2 * standard.getGateRpm(), fast.getGateRpm(), 0);
    }
  }
}
