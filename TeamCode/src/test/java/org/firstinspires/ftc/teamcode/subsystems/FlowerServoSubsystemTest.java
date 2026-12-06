package org.firstinspires.ftc.teamcode.subsystems;

import static org.junit.Assert.*;
import java.util.ArrayList;
import java.util.Arrays;
import java.util.List;
import org.junit.Test;
import org.firstinspires.ftc.teamcode.navigation.HiveAutoRoute.Stage;
import org.firstinspires.ftc.teamcode.navigation.BiobuzzFieldMap.Alliance;
import org.firstinspires.ftc.teamcode.navigation.PreloadedHiveAutoRoute;
import org.firstinspires.ftc.teamcode.navigation.BackupHiveAutoRoute;
import org.firstinspires.ftc.teamcode.navigation.HiveAutoRoute;

public final class FlowerServoSubsystemTest {
  private static final class FakeServo implements FlowerServoSubsystem.ServoIO {
    final List<String> events = new ArrayList<>();
    public void position(double value) { events.add("position:" + value); }
    public void enable() { events.add("enable"); }
    public void disable() { events.add("disable"); }
  }

  @Test public void initNeverMovesAndPlayAppliesStowBeforeEnablingPwm() {
    FakeServo io = new FakeServo();
    FlowerServoSubsystem servo = new FlowerServoSubsystem(io);
    assertEquals(Arrays.asList("disable"), io.events);
    assertFalse(servo.isEnabled());
    assertTrue(Double.isNaN(servo.getCommandedPosition()));
    servo.stow();
    assertEquals(Arrays.asList("disable", "position:0.83", "enable"), io.events);
  }

  @Test public void bothAlliancesAndBackupStagesDeployOnlyForFlowersAndRetractBeforeNextStage() {
    for (Alliance alliance : Alliance.values()) {
      for (HiveAutoRoute route : Arrays.asList(new PreloadedHiveAutoRoute(alliance), new BackupHiveAutoRoute(alliance))) {
        FakeServo io = new FakeServo();
        FlowerServoSubsystem servo = new FlowerServoSubsystem(io);
        servo.stow();
        int flowers = 0;
        for (Stage stage : route.stages()) {
          assertEquals(0.83, servo.getCommandedPosition(), 0);
          servo.prepareStage(stage); // Happens before driving any approach waypoint.
          boolean flower = stage == Stage.FLOWER_1_PICKUP || stage == Stage.FLOWER_2_PICKUP;
          assertEquals(flower ? 0.90 : 0.83, servo.getCommandedPosition(), 0);
          int events = io.events.size();
          servo.prepareStage(stage); // Repeated updates hold rather than repeatedly re-enabling PWM.
          assertEquals(events, io.events.size());
          if (flower) { flowers++; servo.stow(); }
        }
        assertEquals(route instanceof BackupHiveAutoRoute ? 1 : 2, flowers);
        assertEquals(0.83, servo.getCommandedPosition(), 0);
      }
    }
  }

  @Test public void interruptedPickupRetractsButStopOnlyReleasesTorque() {
    FakeServo io = new FakeServo();
    FlowerServoSubsystem servo = new FlowerServoSubsystem(io);
    servo.stow(); servo.prepareStage(Stage.FLOWER_1_PICKUP);
    servo.stow(); // Approach/pickup fails while drive remains healthy: retract in stage finally.
    assertEquals(0.83, servo.getCommandedPosition(), 0);
    servo.prepareStage(Stage.FLOWER_2_PICKUP);
    int events = io.events.size();
    servo.stop(); // STOP/fault: no new position command.
    assertEquals(events + 1, io.events.size());
    assertEquals("disable", io.events.get(events));
    assertFalse(servo.isEnabled());
    assertEquals(0.90, servo.getCommandedPosition(), 0);
  }
}
