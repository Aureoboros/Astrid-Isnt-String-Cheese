package org.firstinspires.ftc.teamcode.telemetry;

import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.HardwareMap;
import java.util.ArrayList;
import java.util.List;
import java.util.function.DoubleSupplier;
import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.robotcore.external.navigation.CurrentUnit;
import org.firstinspires.ftc.robotcore.external.navigation.VoltageUnit;
import org.firstinspires.ftc.teamcode.config.RobotConfig;

/** Read-only, rate-limited hub voltage/current and per-motor load diagnostics. */
public final class PowerTelemetry {
  interface HubIO { String name(); double volts(); double amps(); }
  interface MotorIO { String name(); double amps(); }
  private static final double SAMPLE_SECONDS = .5;
  private final List<HubIO> hubs;
  private final List<MotorIO> motors;
  private final List<double[]> hubReadings = new ArrayList<>(); // volts, amps, minimum volts, peak amps
  private final DoubleSupplier clock;
  private double nextSample = Double.NEGATIVE_INFINITY;
  private double minimumVoltage = Double.POSITIVE_INFINITY;
  private String currentMotors = "Not sampled", minimumLoad = "Not sampled", minimumContext = "Not sampled";

  public PowerTelemetry(HardwareMap map) {
    this(hubs(map), motors(map), () -> System.nanoTime()/1e9);
  }
  PowerTelemetry(List<HubIO> hubs, List<MotorIO> motors, DoubleSupplier clock) {
    this.hubs = hubs; this.motors = motors; this.clock = clock;
    for (HubIO ignored : hubs) { hubReadings.add(new double[] {Double.NaN, Double.NaN, Double.POSITIVE_INFINITY, 0}); }
  }
  private static List<HubIO> hubs(HardwareMap map) {
    List<HubIO> result = new ArrayList<>();
    for (LynxModule hub : map.getAll(LynxModule.class)) {
      String name = String.join(", ", map.getNamesOf(hub));
      String label = name.isEmpty() ? "Hub " + hub.getModuleAddress() : name;
      result.add(new HubIO() {
        public String name() { return label; }
        public double volts() { return hub.getInputVoltage(VoltageUnit.VOLTS); }
        public double amps() { return hub.getCurrent(CurrentUnit.AMPS); }
      });
    }
    return result;
  }
  private static List<MotorIO> motors(HardwareMap map) {
    String[] names = {RobotConfig.Hardware.FRONT_LEFT, RobotConfig.Hardware.FRONT_RIGHT,
        RobotConfig.Hardware.BACK_LEFT, RobotConfig.Hardware.BACK_RIGHT, RobotConfig.Hardware.INTAKE,
        RobotConfig.Hardware.GATE_MOTOR, RobotConfig.Hardware.SHOOTER_1};
    String[] labels = {"FL", "FR", "BL", "BR", "intake", "gate", "Shoot1"};
    List<MotorIO> result = new ArrayList<>();
    for (int i=0; i<names.length; i++) {
      DcMotorEx motor = map.tryGet(DcMotorEx.class, names[i]);
      if (motor == null) { continue; }
      String label = labels[i];
      result.add(new MotorIO() {
        public String name() { return label; }
        public double amps() { return motor.getCurrent(CurrentUnit.AMPS); }
      });
    }
    return result;
  }
  private static double read(DoubleSupplier read, boolean voltage) {
    try {
      double value = read.getAsDouble();
      return Double.isFinite(value) && (voltage ? value > 0 : value >= 0) ? value : Double.NaN;
    } catch (RuntimeException unavailable) { return Double.NaN; }
  }
  boolean sample(String context) {
    double now = clock.getAsDouble();
    if (now < nextSample) { return false; }
    nextSample = now + SAMPLE_SECONDS;
    double lowest = Double.POSITIVE_INFINITY;
    for (int i=0; i<hubs.size(); i++) {
      HubIO hub = hubs.get(i); double[] p = hubReadings.get(i);
      p[0] = read(hub::volts, true); p[1] = read(hub::amps, false);
      if (Double.isFinite(p[0])) { p[2] = Math.min(p[2], p[0]); lowest = Math.min(lowest, p[0]); }
      if (Double.isFinite(p[1])) { p[3] = Math.max(p[3], p[1]); }
    }
    StringBuilder loads = new StringBuilder();
    for (MotorIO motor : motors) {
      if (loads.length() > 0) { loads.append(" | "); }
      loads.append(motor.name()).append(' ').append(number(read(motor::amps, false)));
    }
    currentMotors = loads.length() == 0 ? "No motor current sensors" : loads.toString();
    if (lowest < minimumVoltage) {
      minimumVoltage = lowest; minimumLoad = currentMotors; minimumContext = context;
    }
    return true;
  }
  private static String number(double value) {
    return Double.isFinite(value) ? String.format(java.util.Locale.US, "%.2f", value) : "unavailable";
  }
  public void add(Telemetry telemetry, String context) {
    sample(context);
    for (int i=0; i<hubs.size(); i++) {
      double[] p = hubReadings.get(i);
      telemetry.addData("Power " + hubs.get(i).name(), "%s V / %s A; min %s V / peak %s A",
          number(p[0]), number(p[1]), number(p[2]), number(p[3]));
    }
    telemetry.addData("Motor current (A)", currentMotors);
    telemetry.addData("Lowest sampled voltage", "%s V", number(minimumVoltage));
    telemetry.addData("Motor amps near voltage minimum", minimumLoad);
    telemetry.addData("State near voltage minimum", minimumContext);
    telemetry.addData("Power sample interval", "0.5 s; short transients can be missed");
  }
  double getMinimumVoltage() { return minimumVoltage; }
  String getMinimumLoad() { return minimumLoad; }
  String getMinimumContext() { return minimumContext; }
}
