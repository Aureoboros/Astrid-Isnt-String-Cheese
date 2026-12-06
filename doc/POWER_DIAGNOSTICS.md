# Investigating voltage dips

Tournament teleops (including TeleTourneyDouble) and the shared hive/park autos
now report hub input voltage/current, minimum observed voltage, peak hub current,
and motor current for FL/FR/BL/BR, intake, gate and Shoot1. The motor readings and
operating state near the lowest voltage sample are retained until this OpMode ends.
Sampling is every 0.5 seconds and SDK reads are sequential: brief spikes can be
missed and the retained snapshot is approximate, not a simultaneous measurement.
Invalid/zero voltage reads are displayed as unavailable and do not erase a real minimum.

The source review found no duplicate motor assignments or competing mechanism
controllers in the active tournament path. Manual driving and bumper navigation
hand off the same Pedro follower. Repeated velocity commands update the hub target;
they do not add together or multiply motor power.

Current sources of demand worth measuring:

- Shooter starts ON at 3200 RPM in tournament teleop; Back turns it OFF/ON.
- Intake targets the full 435-RPM motor rating. Under load, the velocity controller
  can demand maximum power while trying to reach that unloaded rating. Y selects
  RUN/HOLD; B reverses direction.
- Intake and gate HOLD use position control capped at 0.25 power. TeleTourneyDouble
  uses gate START/STOP instead, with zero power when stopped. HOLD is powered,
  not an electrical OFF state. A ball pushing against the mechanism can cause current draw.
- FlowerServo holds 0.83 and the turret remains powered. A binding mount or servo
  against a mechanical stop can draw current even with an unchanged position command.
- Push recovery can drive toward the held pose for up to two seconds. The new
  `Push recovery state` telemetry distinguishes this from ordinary neutral driving.
- Autonomous pre-spins Shoot1 and runs intake while approaching shooting positions.
  Drive acceleration, flywheel spin-up and intake load can therefore overlap.
- TeleTourney, TeleTourneyDouble and TeleOpTourney use 80% drive power;
  hive autos retain 70%.

With empty mechanisms, record the stationary baseline with shooter OFF and intake/gate
in HOLD, then run the shooter, intake, and gate separately. Compare startup and steady
voltage, motor amps, and RPM/hold errors. Finally compare drive-only and combined loads.
If the baseline is already high-current, inspect servo binding and HOLD-position errors.
If one motor shows high current with low speed, inspect its mechanical load and encoder.

Repeat with a known-good charged battery. Compare loaded battery-terminal voltage
with hub input voltage: a large difference points toward connectors/wiring, while a
large drop at the battery itself points toward battery condition or excessive load.
A 14-to-10-V dip alone does not identify a software conflict. Actual robot readings
are needed; no speed, HOLD or startup behavior was changed during this review.

`telemetry/PowerTelemetry.java` contains the read-only diagnostics and 0.5-second
sample period. `TeleTourney.java` and `BiobuzzHiveAuto.show()` publish the readings.
