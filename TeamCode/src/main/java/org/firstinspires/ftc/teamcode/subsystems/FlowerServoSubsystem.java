package org.firstinspires.ftc.teamcode.subsystems;

import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.ServoImplEx;
import org.firstinspires.ftc.teamcode.config.FlowerServoConfig;
import org.firstinspires.ftc.teamcode.config.RobotConfig;
import org.firstinspires.ftc.teamcode.navigation.HiveAutoRoute.Stage;

/** Autonomous flower arm: stowed for travel, deployed for flower approaches, PWM off on STOP. */
public final class FlowerServoSubsystem {
  interface ServoIO {
    void position(double value);
    void enable();
    void disable();
  }
  private final ServoIO servo;
  private double commandedPosition = Double.NaN;
  private boolean enabled;

  public FlowerServoSubsystem(HardwareMap hardwareMap) {
    this(adapter(hardwareMap.get(ServoImplEx.class, RobotConfig.Hardware.FLOWER_SERVO)));
  }

  private static ServoIO adapter(ServoImplEx device) {
    device.setPwmDisable();
    device.scaleRange(0, 1); // Absolute positions; the configured limits are not an SDK scale range.
    return new ServoIO() {
      public void position(double value) { device.setPosition(value); }
      public void enable() { device.setPwmEnable(); }
      public void disable() { device.setPwmDisable(); }
    };
  }

  FlowerServoSubsystem(ServoIO servo) {
    if (!FlowerServoConfig.autoReady()) { throw new IllegalArgumentException("Invalid flower servo auto configuration"); }
    this.servo = servo;
    servo.disable(); // INIT configures only: no position is applied until Play.
  }

  public void stow() { command(FlowerServoConfig.START_POSITION); }

  public void prepareStage(Stage stage) {
    command(isFlowerPickup(stage) ? FlowerServoConfig.AUTO_PICKUP_POSITION : FlowerServoConfig.START_POSITION);
  }

  public static boolean isFlowerPickup(Stage stage) {
    return stage == Stage.FLOWER_1_PICKUP || stage == Stage.FLOWER_2_PICKUP;
  }

  private void command(double value) {
    if (!enabled || commandedPosition != value) { servo.position(value); }
    commandedPosition = value;
    if (!enabled) { servo.enable(); }
    enabled = true;
  }

  public void stop() { servo.disable(); enabled = false; }
  public boolean isEnabled() { return enabled; }
  public double getCommandedPosition() { return commandedPosition; }
}
