package org.firstinspires.ftc.teamcode.opmodes;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.ServoImplEx;
import org.firstinspires.ftc.teamcode.config.FlowerServoConfig;
import org.firstinspires.ftc.teamcode.config.RobotConfig;
import org.firstinspires.ftc.teamcode.telemetry.OdometryTelemetry;

/** Manual check of flowerServo only; Play commands start, each D-pad press moves one step. */
@TeleOp(name = "Test: Flower Servo Quick", group = "Diagnostics")
public final class FlowerServoQuickTestTeleOp extends LinearOpMode {
  private static final double MIN_POSITION = FlowerServoConfig.MIN_POSITION;
  private static final double MAX_POSITION = FlowerServoConfig.MAX_POSITION;
  private static final double START_POSITION = FlowerServoConfig.START_POSITION;
  private static final double POSITION_STEP = FlowerServoConfig.POSITION_STEP;

  @Override public void runOpMode() {
    ServoImplEx servo = hardwareMap.get(ServoImplEx.class, RobotConfig.Hardware.FLOWER_SERVO);
    servo.setPwmDisable();
    // Commands are absolute normalized servo positions; do not scale the limits a second time.
    servo.scaleRange(0.0, 1.0);
    double position = START_POSITION;
    boolean previousLeft = false, previousRight = false;
    telemetry.setMsTransmissionInterval(100);
    try {
      show(position, false);
      waitForStart();
      if (isStopRequested()) { return; }
      servo.setPosition(position);
      servo.setPwmEnable();
      while (opModeIsActive()) {
        boolean left = gamepad1.dpad_left || gamepad2.dpad_left;
        boolean right = gamepad1.dpad_right || gamepad2.dpad_right;
        int direction = left && !right && !previousLeft ? -1
            : right && !left && !previousRight ? 1 : 0;
        if (direction != 0) {
          position = Math.max(MIN_POSITION, Math.min(MAX_POSITION, position + direction * POSITION_STEP));
          servo.setPosition(position);
        }
        previousLeft = left;
        previousRight = right;
        show(position, true);
        idle();
      }
    } finally {
      servo.setPwmDisable();
    }
  }

  private void show(double position, boolean enabled) {
    telemetry.addData("Hardware", "%s | Control Hub servo port %d",
        RobotConfig.Hardware.FLOWER_SERVO, FlowerServoConfig.CONTROL_HUB_PORT);
    telemetry.addData("PWM", enabled ? "ENABLED" : "DISABLED until Play");
    telemetry.addData("Position command", "%.3f (not measured feedback)", position);
    telemetry.addData("Range / start", "%.3f–%.3f / %.3f", MIN_POSITION, MAX_POSITION, START_POSITION);
    telemetry.addLine("D-pad LEFT: decrease | RIGHT: increase | Either gamepad");
    telemetry.addLine("0.005 per press; release and press again to move another step");
    OdometryTelemetry.add(telemetry);
    telemetry.update();
  }
}
