package org.firstinspires.ftc.teamcode.opmodes;

import static org.junit.Assert.*;
import com.qualcomm.robotcore.hardware.Gamepad;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import org.firstinspires.ftc.teamcode.control.TeleTourneyMechanismControls;
import org.firstinspires.ftc.teamcode.localization.AutoPoseHandoff;
import org.firstinspires.ftc.teamcode.navigation.BiobuzzFieldMap.Alliance;
import org.firstinspires.ftc.teamcode.navigation.Waypoint;
import org.junit.Test;

public final class TeleTourneyDoubleTest {
  @Test public void initSelectionUsesEitherGamepadThenPlayControlsPanTurretWithoutChangingSelectedRpm() {
    AutoPoseHandoff.save(new Waypoint(61, -48, 0), Alliance.BLUE);
    try {
      TeleTourneyDouble auto = new TeleTourneyDouble();
      auto.gamepad1 = new Gamepad(); auto.gamepad2 = new Gamepad();
      auto.selectDefaultStartingPose();
      TeleTourneyMechanismControls active = auto.createMechanismControls(); // Parent creates these before INIT.
      auto.gamepad2.dpad_left = true; auto.updateInitControls();
      auto.gamepad1.dpad_left = true; auto.updateInitControls();
      auto.gamepad2.dpad_left = false; auto.updateInitControls();
      assertEquals(70, auto.createMechanismControls().getGateRpm(), 0);
      assertEquals(70, active.getGateRpm(), 0);
      assertEquals(80, new TeleTourney().createMechanismControls().getGateRpm(), 0);
      assertEquals(Alliance.BLUE, auto.getNavigationAlliance());
      auto.gamepad1.dpad_left = false; auto.updateInitControls();
      auto.gamepad1.dpad_right = true; auto.updateInitControls();
      assertEquals(80, auto.createMechanismControls().getGateRpm(), 0);
      auto.gamepad1.dpad_right = false; auto.updateInitControls();
      auto.gamepad2.dpad_right = true; auto.updateInitControls();
      assertEquals(90, auto.createMechanismControls().getGateRpm(), 0);
      auto.gamepad1.left_bumper = true; auto.updateInitControls();
      assertEquals(Alliance.RED, auto.getNavigationAlliance());
      auto.freezeGateRpm(); // Play freezes the same controls created before INIT.
      auto.gamepad2.dpad_right = false; active.update(auto.gamepad1, auto.gamepad2);
      auto.gamepad1.dpad_left = auto.gamepad1.x = true;
      active.update(auto.gamepad1, auto.gamepad2);
      assertTrue(active.isTurretLeftRequested()); assertTrue(active.isGateEnabled());
      assertEquals(90, active.getGateRpm(), 0);
      auto.gamepad1.dpad_left = false; auto.gamepad2.dpad_right = true;
      active.update(auto.gamepad1, auto.gamepad2);
      assertTrue(active.isTurretRightRequested());
      assertEquals(90, active.getGateRpm(), 0);
    } finally { AutoPoseHandoff.clear(); }
  }

  @Test public void adjustableModeUses80RpmStopPolicyAndRetainsDriveAndControls() {
    TeleTourney normal = new TeleTourney();
    TeleTourneyDouble doubled = new TeleTourneyDouble();
    assertEquals("TeleTourneyDouble", TeleTourneyDouble.class.getAnnotation(TeleOp.class).name());
    assertTrue(normal.gateHoldsWhenIdle());
    assertTrue(new TeleOpTourney().gateHoldsWhenIdle());
    assertFalse(doubled.gateHoldsWhenIdle());
    assertEquals(.80, normal.getDrivePowerLimit(), 0);
    assertEquals(.80, new TeleOpTourney().getDrivePowerLimit(), 0);
    assertEquals(normal.getDrivePowerLimit(), doubled.getDrivePowerLimit(), 0);
    TeleTourneyMechanismControls standard = normal.createMechanismControls();
    TeleTourneyMechanismControls fast = doubled.createMechanismControls();
    assertEquals(80, standard.getGateRpm(), 0);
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
      assertEquals(80, fast.getGateRpm(), 0);
    }
  }
}
