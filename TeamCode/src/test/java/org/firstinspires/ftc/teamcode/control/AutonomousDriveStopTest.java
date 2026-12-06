package org.firstinspires.ftc.teamcode.control;

import static org.junit.Assert.*;
import com.qualcomm.robotcore.hardware.DcMotor;
import java.lang.reflect.Proxy;
import java.util.Arrays;
import org.junit.Test;

public final class AutonomousDriveStopTest {
  private final double[] powers = {0.7, 0.7, 0.7, 0.7};
  private final DcMotor.ZeroPowerBehavior[] behaviors = new DcMotor.ZeroPowerBehavior[4];

  private DcMotor[] motors() {
    DcMotor[] motors = new DcMotor[4];
    for (int i = 0; i < motors.length; i++) {
      final int index = i;
      motors[i] = (DcMotor) Proxy.newProxyInstance(DcMotor.class.getClassLoader(),
          new Class<?>[] {DcMotor.class}, (proxy, method, args) -> {
            if (method.getName().equals("setPower")) { powers[index] = (double) args[0]; }
            else if (method.getName().equals("setZeroPowerBehavior")) {
              behaviors[index] = (DcMotor.ZeroPowerBehavior) args[0];
            } else { throw new AssertionError("Unexpected hardware call: " + method.getName()); }
            return null;
          });
    }
    return motors;
  }

  @Test public void restoresBrakeAfterPedroSetsFloatAndRepeatedCleanupKeepsItBraked() {
    DcMotor[] motors = motors();
    Runnable pedroStop = () -> {
      for (DcMotor motor : motors) {
        motor.setPower(0);
        motor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
      }
    };
    AutonomousDriveStop.stop(pedroStop, motors);
    assertStoppedAndBraked();
    AutonomousDriveStop.stop(pedroStop, motors);
    assertStoppedAndBraked();
  }

  @Test public void stillZerosAndBrakesAllWheelsIfFollowerCleanupThrows() {
    RuntimeException error = new IllegalStateException("Follower cleanup failed");
    try {
      AutonomousDriveStop.stop(() -> {
        Arrays.fill(behaviors, DcMotor.ZeroPowerBehavior.FLOAT);
        throw error;
      }, motors());
      fail("Expected original follower failure");
    } catch (RuntimeException caught) { assertSame(error, caught); }
    assertStoppedAndBraked();
  }

  private void assertStoppedAndBraked() {
    for (int i = 0; i < 4; i++) {
      assertEquals(0, powers[i], 0);
      assertEquals(DcMotor.ZeroPowerBehavior.BRAKE, behaviors[i]);
    }
  }
}
