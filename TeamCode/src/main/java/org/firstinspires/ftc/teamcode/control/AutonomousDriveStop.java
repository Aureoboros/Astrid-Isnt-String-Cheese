package org.firstinspires.ftc.teamcode.control;

import com.qualcomm.robotcore.hardware.DcMotor;

/** Finish with passive braking, after Pedro's breakFollowing() switches motors to FLOAT. */
public final class AutonomousDriveStop {
  private AutonomousDriveStop() {}

  public static void stop(Runnable stopFollower, DcMotor[] motors) {
    try {
      stopFollower.run();
    } finally {
      if (motors != null) {
        for (DcMotor motor : motors) {
          motor.setPower(0);
          motor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        }
      }
    }
  }
}
