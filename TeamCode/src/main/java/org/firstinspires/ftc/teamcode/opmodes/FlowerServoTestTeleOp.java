package org.firstinspires.ftc.teamcode.opmodes;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.ServoImplEx;
import org.firstinspires.ftc.teamcode.config.FlowerServoConfig;
import org.firstinspires.ftc.teamcode.config.RobotConfig;
import org.firstinspires.ftc.teamcode.control.FlowerServoCalibration;
import org.firstinspires.ftc.teamcode.telemetry.OdometryTelemetry;

/** Only flowerServo is initialized; positional calibration values are reported for copying to config. */
@TeleOp(name = "Test: Flower Servo", group = "Diagnostics")
public final class FlowerServoTestTeleOp extends LinearOpMode {
  @Override public void runOpMode() {
    ServoImplEx servo=hardwareMap.get(ServoImplEx.class,RobotConfig.Hardware.FLOWER_SERVO);
    servo.setPwmDisable(); // Per-port PWM; do not disable the camera servo's controller.
    FlowerServoCalibration calibration=new FlowerServoCalibration(FlowerServoConfig.MIN_POSITION,
        FlowerServoConfig.CENTER_POSITION,FlowerServoConfig.MAX_POSITION,FlowerServoConfig.START_POSITION);
    telemetry.setMsTransmissionInterval(100);
    show(calibration,false);
    boolean oldB=false,oldA=false,oldX=false,oldY=false,oldBack=false,oldUp=false,oldDown=false;
    int previousDirection=0;
    boolean previousFine=false;
    double lastStep=Double.NEGATIVE_INFINITY;
    boolean commanded=false;
    try {
      waitForStart();
      while(opModeIsActive()) {
        boolean b=gamepad1.b||gamepad2.b;
        boolean a=gamepad1.a||gamepad2.a,x=gamepad1.x||gamepad2.x,y=gamepad1.y||gamepad2.y;
        boolean back=gamepad1.back||gamepad2.back;
        boolean up=gamepad1.dpad_up||gamepad2.dpad_up,down=gamepad1.dpad_down||gamepad2.dpad_down;
        boolean fineLeft=gamepad1.left_bumper||gamepad2.left_bumper;
        boolean fineRight=gamepad1.right_bumper||gamepad2.right_bumper;
        boolean fine=fineLeft||fineRight;
        boolean left=gamepad1.dpad_left||gamepad2.dpad_left||fineLeft;
        boolean right=gamepad1.dpad_right||gamepad2.dpad_right||fineRight;
        boolean explore=gamepad1.left_trigger>.5||gamepad2.left_trigger>.5;
        int direction=(right?1:0)-(left?1:0);
        double now=System.nanoTime()/1e9;
        boolean apply=false;
        if(b&&!oldB) {
          calibration.toggleEnabled();
          if(calibration.isEnabled()) { apply=true; }
          else { servo.setPwmDisable(); }
        }
        if(calibration.isEnabled()) {
          if(direction!=0&&(direction!=previousDirection||fine!=previousFine
              ||now-lastStep>=FlowerServoConfig.REPEAT_SECONDS)) {
            apply|=calibration.nudge(direction*(fine?FlowerServoConfig.FINE_STEP:FlowerServoConfig.POSITION_STEP),explore);
            lastStep=now;
          }
          if(a&&!oldA) { calibration.recordMin(); }
          if(y&&!oldY) { calibration.recordMax(); }
          if(x&&!oldX) { calibration.recordCenter(); }
          if(back&&!oldBack) { calibration.recordStart(); }
          if(up&&!oldUp) { apply|=calibration.goToStart(); }
          else if(down&&!oldDown) { apply|=calibration.goToCenter(); }
          if(apply) { servo.setPosition(calibration.getPosition()); servo.setPwmEnable(); commanded=true; }
        }
        oldB=b;oldA=a;oldX=x;oldY=y;oldBack=back;oldUp=up;oldDown=down;
        previousDirection=calibration.isEnabled()?direction:0;previousFine=fine;
        show(calibration,commanded);
        idle();
      }
    } finally { servo.setPwmDisable(); }
  }

  private void show(FlowerServoCalibration calibration,boolean commanded) {
    telemetry.addData("Hardware","%s | Control Hub servo port %d",RobotConfig.Hardware.FLOWER_SERVO,FlowerServoConfig.CONTROL_HUB_PORT);
    telemetry.addData("PWM",calibration.isEnabled()?"ENABLED":"DISABLED");
    telemetry.addData("Commanded position",commanded?String.format("%.4f (command, not measured feedback)",calibration.getPosition()):"none");
    telemetry.addData("Status",calibration.getStatus());
    telemetry.addData("Candidate MIN / CENTER / MAX","%.4f / %.4f / %.4f",calibration.getMin(),calibration.getCenter(),calibration.getMax());
    telemetry.addData("Candidate START","%.4f",calibration.getStart());
    telemetry.addData("Candidate values consistent",calibration.isConsistent());
    telemetry.addData("Physical safe range verified",FlowerServoConfig.RANGE_VERIFIED);
    telemetry.addLine("B: PWM enable/disable (first enable applies configured start)");
    telemetry.addLine("D-pad L/R: +/-0.005 | Bumpers L/R: +/-0.001 | Either controller");
    telemetry.addLine("Hold LEFT TRIGGER + step buttons: explore beyond window, bounded 0..1");
    telemetry.addLine("A: record MIN | X: record CENTER | Y: record MAX | Back: record START");
    telemetry.addLine("D-pad UP: go to recorded START | DOWN: go to recorded CENTER");
    telemetry.addLine("Record limits inside physical stops; copy values to FlowerServoConfig.java (not auto-saved)");
    OdometryTelemetry.add(telemetry);
    telemetry.update();
  }
}
