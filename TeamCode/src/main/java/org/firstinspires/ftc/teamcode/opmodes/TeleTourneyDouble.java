package org.firstinspires.ftc.teamcode.opmodes;

import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.pedropathing.geometry.Pose;
import org.firstinspires.ftc.teamcode.config.RobotConfig;
import org.firstinspires.ftc.teamcode.control.TeleTourneyMechanismControls;
import org.firstinspires.ftc.teamcode.control.GateRpmSelection;
import org.firstinspires.ftc.teamcode.localization.FieldHeading;

/** TeleTourney with an 80-RPM START/STOP gate, adjustable in INIT and frozen at Play. */
@TeleOp(name = "TeleTourneyDouble", group = "Competition")
public final class TeleTourneyDouble extends TeleTourney {
  private static final double INITIAL_GATE_RPM = 80;
  private final GateRpmSelection gateSelection = new GateRpmSelection(
      INITIAL_GATE_RPM, 10, RobotConfig.GateMotor.MAX_RPM);
  private double gateRpmAtPlay = Double.NaN;

  @Override protected boolean gateHoldsWhenIdle() { return false; }

  @Override protected Pose awaitStartingPose() {
    Pose start = selectDefaultStartingPose();
    while (opModeInInit()) {
      updateInitControls();
      telemetry.addData("Starting pose source", usesFieldFramePose() ? "Autonomous end pose" : "Local origin");
      telemetry.addData("Navigation alliance", getNavigationAlliance());
      addInitControlsTelemetry();
      telemetry.addData("Starting pose", "X %.2f, Y %.2f in; heading %.1f deg",
          start.getX(), start.getY(), FieldHeading.fromRadians(start.getHeading()));
      telemetry.addLine(usesFieldFramePose()
          ? "Bumpers ready after Play: saved auto pose and alliance retained"
          : "No saved auto pose: manual drive available; A mapped-tag reset enables bumpers");
      if (!usesFieldFramePose()) {
        telemetry.addLine("Before Play: physically face field +X (0 deg); A uses MegaTag2 X/Y + Pinpoint heading");
      }
      telemetry.addData("Drive power limit", "%.0f%%", getDrivePowerLimit() * 100);
      telemetry.update();
      idle();
    }
    freezeGateRpm();
    return start;
  }

  protected void updateInitControls() {
    gateSelection.update(gamepad1.dpad_left || gamepad2.dpad_left,
        gamepad1.dpad_right || gamepad2.dpad_right);
    selectNavigationAlliance(gamepad1.left_bumper || gamepad2.left_bumper,
        gamepad1.right_bumper || gamepad2.right_bumper);
  }

  private void addInitControlsTelemetry() {
    telemetry.addData("Gate selected RPM", "%.0f (frozen at Play)", gateSelection.getRpm());
    telemetry.addLine("INIT: D-pad left/right −/+10 RPM per press; left/right bumper RED/BLUE");
    telemetry.addLine("After Play: D-pad left/right pans turret; X gate START/STOP at selected RPM");
  }

  protected void freezeGateRpm() { gateRpmAtPlay = gateSelection.getRpm(); }

  @Override protected TeleTourneyMechanismControls createMechanismControls() {
    // The parent creates controls before INIT. Only this mode reads the selector until Play.
    return new TeleTourneyMechanismControls(false, gateSelection.getRpm()) {
      @Override public double getGateRpm() {
        return Double.isFinite(gateRpmAtPlay) ? gateRpmAtPlay : gateSelection.getRpm();
      }
    };
  }
}
