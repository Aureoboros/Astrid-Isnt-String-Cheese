package org.firstinspires.ftc.teamcode.subsystems;

import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;
import org.firstinspires.ftc.teamcode.config.FlowerServoConfig;

/**
 * Flower pickup servo with two positions, stowed and deployed. Until the positions are measured
 * and FlowerServoConfig.POSITIONS_VERIFIED is true, the servo is never commanded.
 */
public final class FlowerServoSubsystem {
  private final Servo servo;
  private final boolean ready;
  private final double stowedPosition, deployedPosition;
  private boolean deployed;
  private double position = Double.NaN; // last commanded position; NaN until first command

  public FlowerServoSubsystem(HardwareMap hardwareMap) {
    this(hardwareMap.get(Servo.class, FlowerServoConfig.FLOWER_SERVO),
        FlowerServoConfig.positionsReady(), FlowerServoConfig.REVERSED,
        FlowerServoConfig.STOWED_POSITION, FlowerServoConfig.DEPLOYED_POSITION);
  }

  FlowerServoSubsystem(Servo servo, boolean ready, boolean reversed, double stowed, double deployed) {
    this.servo = servo;
    this.ready = ready;
    this.stowedPosition = stowed;
    this.deployedPosition = deployed;
    servo.setDirection(reversed ? Servo.Direction.REVERSE : Servo.Direction.FORWARD);
    if (ready) { stow(); } // known starting state; nothing moves while uncalibrated
  }

  /** Switch between stowed and deployed. Does nothing until positions are verified. */
  public void toggle() {
    if (deployed) { stow(); } else { deploy(); }
  }

  public void stow() {
    if (!ready) { return; }
    deployed = false;
    command(stowedPosition);
  }

  public void deploy() {
    if (!ready) { return; }
    deployed = true;
    command(deployedPosition);
  }

  private void command(double target) {
    position = target;
    servo.setPosition(target);
  }

  public boolean isReady() { return ready; }
  public boolean isDeployed() { return deployed; }
  /** Last commanded position (the servo has no position feedback); NaN before the first command. */
  public double getPosition() { return position; }
  public double getStowedPosition() { return stowedPosition; }
  public double getDeployedPosition() { return deployedPosition; }
}
