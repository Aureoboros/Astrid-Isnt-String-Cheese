package org.firstinspires.ftc.teamcode.navigation;

import java.util.ArrayList;
import java.util.List;
import org.firstinspires.ftc.teamcode.config.HiveAutoConfig;
import org.firstinspires.ftc.teamcode.config.RobotConfig;
import org.firstinspires.ftc.teamcode.config.PreloadedHiveAutoConfig;
import org.firstinspires.ftc.teamcode.control.ContinuousAutoShot;
import org.firstinspires.ftc.teamcode.control.PollenBatchInventory;
import org.firstinspires.ftc.teamcode.control.GardenPickupWindow;
import org.firstinspires.ftc.teamcode.control.AutoStepProgress;
import org.firstinspires.ftc.teamcode.navigation.BiobuzzFieldMap.Alliance;
import org.firstinspires.ftc.teamcode.navigation.HiveAutoRoute.Stage;

/**
 * Test-only kinematic approximation, NOT a Pedro/Pinpoint hardware simulator. Uses production
 * waypoints/config and the production inventory/shot controller, but ideal linear motion,
 * power-scaled speed, instantaneous acceleration, perfect pose feedback, and synthetic tags/RPM.
 * No live mechanism verification flags are changed by an offline live-timing scenario.
 */
final class HiveRouteMovementSimulator {
  private static final double DT = 0.02;
  final List<Waypoint> samples = new ArrayList<>();
  final List<String> events = new ArrayList<>();
  final List<StageTiming> stageTimings = new ArrayList<>();
  static final class StageTiming {
    final Stage stage;
    final double started, approachEnded, creepEnded, completed;
    StageTiming(Stage stage, double started, double approachEnded, double creepEnded, double completed) {
      this.stage = stage; this.started = started; this.approachEnded = approachEnded;
      this.creepEnded = creepEnded; this.completed = completed;
    }
  }
  final PollenBatchInventory inventory = new PollenBatchInventory();
  final HiveAutoRoute route;
  final BiobuzzFieldMap field = new BiobuzzFieldMap(
      RobotConfig.Autonomous.START_LENGTH_INCHES, RobotConfig.Autonomous.START_WIDTH_INCHES);
  final double fullPowerInchesPerSecond, fullPowerDegreesPerSecond;
  final boolean dryRun;
  final double budgetSeconds, legTimeoutSeconds;
  Waypoint current;
  double time, distance;
  double stopAtSeconds = Double.POSITIVE_INFINITY; // Synthetic DS STOP, not an OpMode timeout.
  int completedStages, confirmedTips;
  int attemptedStages, skippedStages;
  int shootingAttempts, completedShootingPhases;
  boolean inventoryUnknown, skipStalledSteps;
  final java.util.Set<Stage> stalledMovementStages = java.util.EnumSet.noneOf(Stage.class);
  final java.util.Set<Stage> stalledShotStages = java.util.EnumSet.noneOf(Stage.class);
  private Stage activeStage;
  private boolean previousStepFailed;
  boolean parked, movementFault, reserveReached;
  String outcome = "INIT";

  HiveRouteMovementSimulator(Alliance alliance, double linearSpeed, double angularSpeed, boolean dryRun) {
    this(alliance, linearSpeed, angularSpeed, dryRun,
        HiveAutoConfig.AUTO_BUDGET_SECONDS, HiveAutoConfig.LEG_TIMEOUT_SECONDS);
  }

  HiveRouteMovementSimulator(Alliance alliance, double linearSpeed, double angularSpeed, boolean dryRun,
      double budgetSeconds, double legTimeoutSeconds) {
    this(new PreloadedHiveAutoRoute(alliance), linearSpeed, angularSpeed, dryRun, budgetSeconds, legTimeoutSeconds);
  }

  HiveRouteMovementSimulator(HiveAutoRoute route, double linearSpeed, double angularSpeed, boolean dryRun,
      double budgetSeconds, double legTimeoutSeconds) {
    if (!Double.isFinite(linearSpeed) || linearSpeed < 0
        || !Double.isFinite(angularSpeed) || angularSpeed <= 0) {
      throw new IllegalArgumentException("Finite nonnegative speed and positive turn rate required");
    }
    this.route = route;
    fullPowerInchesPerSecond = linearSpeed;
    fullPowerDegreesPerSecond = angularSpeed;
    this.dryRun = dryRun;
    this.budgetSeconds = budgetSeconds;
    this.legTimeoutSeconds = legTimeoutSeconds;
    skipStalledSteps = (route instanceof PreloadedHiveAutoRoute || route instanceof OneTipAutoRoute || route instanceof Preloaded3tipHiveAutoRoute)
        && Double.isInfinite(budgetSeconds);
    current = route.startingPose(field);
    samples.add(current);
  }

  HiveRouteMovementSimulator run() {
    for (Stage stage : route.stages()) {
      activeStage = stage;
      if (time >= scoringDeadline()) { reserveReached = true; break; }
      attemptedStages++;
      double stageStarted = time;
      boolean arrived = true;
      if (skipStalledSteps && previousStepFailed) {
        for (Waypoint p : route.recoverToApproach(current, stage)) {
          if (!move(p, HiveAutoConfig.MAX_DRIVE_POWER, false)) { arrived = false; break; }
        }
      }
      if (!arrived) { if (skipFailedStage(stage)) { continue; } break; }
      if (route.turnsBeforeApproach(stage)) {
        List<Waypoint> approach = route.approach(stage);
        Waypoint destination = approach.get(approach.size() - 1);
        arrived = move(new Waypoint(current.getX(), current.getY(),
            destination.getHeadingDegrees()), HiveAutoConfig.MAX_DRIVE_POWER, false);
      }
      if (!arrived) { if (skipFailedStage(stage)) { continue; } break; }
      for (Waypoint p : route.approach(stage)) {
        if (!move(p, HiveAutoConfig.MAX_DRIVE_POWER, false)) { arrived = false; break; }
      }
      if (!arrived) { if (skipFailedStage(stage)) { continue; } break; }
      if (stage == Stage.PRELOAD_SHOT && !dryRun && HiveAutoConfig.RELOCALIZE_AT_HIVE) {
        // Default tag map is unmeasured: the fix is skipped; executor still re-holds this pose.
        if (!move(current, HiveAutoConfig.MAX_DRIVE_POWER, false)) { break; }
      }
      double approachEnded = time, creepEnded = time;
      if (stage.isPickup()) {
        if (!inventoryUnknown && !inventory.canPickup()) { throw new AssertionError("Pickup with nonempty inventory"); }
        GardenPickupWindow garden = stage == Stage.GARDEN_PICKUP
            && (route instanceof PreloadedHiveAutoRoute || route instanceof BackupHiveAutoRoute || route instanceof OneTipAutoRoute || route instanceof Preloaded3tipHiveAutoRoute)
            ? new GardenPickupWindow(time, PreloadedHiveAutoConfig.GARDEN_PICKUP_MAX_SECONDS) : null;
        double pickupPower = route instanceof Preloaded3tipHiveAutoRoute && stage == Stage.FIELD_PICKUP
            ? org.firstinspires.ftc.teamcode.config.Preloaded3tipHiveAutoConfig.FIELD_PICKUP_DRIVE_POWER
            : stage == Stage.FLOWER_1_PICKUP || stage == Stage.FLOWER_2_PICKUP
                ? PreloadedHiveAutoConfig.FLOWER_PICKUP_DRIVE_POWER
            : route instanceof PreloadedHiveAutoRoute || route instanceof BackupHiveAutoRoute
                || route instanceof OneTipAutoRoute || route instanceof Preloaded3tipHiveAutoRoute
                ? HiveAutoConfig.MAX_DRIVE_POWER : HiveAutoConfig.PICKUP_DRIVE_POWER;
        boolean reached = move(route.pickupTarget(stage), pickupPower, false, garden);
        if (!reached && (garden == null || !garden.expired(time) || movementFault || reserveReached)) {
          if (skipFailedStage(stage)) { continue; } break;
        }
        creepEnded = time;
        if (garden != null) {
          if (!dwell(garden.remaining(time))) { inventory.invalidate(); break; }
        } else if (!dryRun) {
          boolean fourCycleFlower = (route instanceof PreloadedHiveAutoRoute
              || route instanceof Preloaded3tipHiveAutoRoute)
              && (stage == Stage.FLOWER_1_PICKUP || stage == Stage.FLOWER_2_PICKUP);
          double pickupSeconds = fourCycleFlower
              ? 60.0 * PreloadedHiveAutoConfig.FLOWER_PICKUP_APPROACHES
                  / PreloadedHiveAutoConfig.FLOWER_PICKER_APPROACHES_PER_REVOLUTION
                  / org.firstinspires.ftc.teamcode.config.RobotConfig.Mechanisms.INTAKE_TARGET_RPM
              : HiveAutoConfig.PICKUP_HOLD_SECONDS;
          if (stage != Stage.FIELD_PICKUP && !dwell(pickupSeconds)) { inventory.invalidate(); break; }
        }
        // Synthetic inventory assumes four available; real timed garden pickup reports count UNKNOWN.
        if (!inventoryUnknown) { inventory.recordPickup(); }
      } else if (dryRun) {
        if (!inventoryUnknown) { inventory.recordFed(4); }
      } else if (!shoot(stage)) {
        if (skipFailedStage(stage)) { continue; }
        inventory.invalidate(); break;
      }
      completedStages++;
      previousStepFailed = false;
      stageTimings.add(new StageTiming(stage, stageStarted, approachEnded, creepEnded, time));
      events.add(String.format(java.util.Locale.US, "%.2fs %s", time, stage));
    }
    if (!movementFault && time < budgetSeconds) {
      parked = true;
      for (Waypoint p : route.parkFrom(current)) {
        parked = move(p, HiveAutoConfig.MAX_DRIVE_POWER, true);
        if (!parked && (!skipStalledSteps || movementFault)) { break; }
      }
    }
    if (parked) { outcome = reserveReached ? "PARKED_AFTER_SCORING_CUTOFF" : "FULL_ROUTE_PARKED"; }
    return this;
  }

  private boolean skipFailedStage(Stage stage) {
    if (!skipStalledSteps || movementFault || reserveReached) { return false; }
    inventoryUnknown = true; previousStepFailed = true; skippedStages++;
    events.add(String.format(java.util.Locale.US, "%.2fs SKIPPED %s", time, stage));
    return true;
  }

  private boolean move(Waypoint to, double power, boolean parking) {
    return move(to, power, parking, null);
  }

  private boolean move(Waypoint to, double power, boolean parking, GardenPickupWindow garden) {
    Waypoint from = current;
    double length = Math.hypot(to.getX() - from.getX(), to.getY() - from.getY());
    double angle = ((to.getHeadingDegrees() - from.getHeadingDegrees() + 540) % 360) - 180;
    double travel = length == 0 ? 0 : fullPowerInchesPerSecond == 0
        ? Double.POSITIVE_INFINITY : length / (fullPowerInchesPerSecond * power);
    double duration = !parking && stalledMovementStages.contains(activeStage) ? Double.POSITIVE_INFINITY
        : Math.max(travel, Math.abs(angle) / (fullPowerDegreesPerSecond * power));
    double started = time, atPoseSince = -1;
    AutoStepProgress progressGuard = skipStalledSteps
        ? new AutoStepProgress(time, PreloadedHiveAutoConfig.STEP_STUCK_SECONDS) : null;
    while (true) {
      double before = Math.hypot(current.getX() - from.getX(), current.getY() - from.getY());
      time += DT;
      double progress = duration == 0 ? 1 : Math.min(1, (time - started) / duration);
      current = new Waypoint(from.getX() + progress * (to.getX() - from.getX()),
          from.getY() + progress * (to.getY() - from.getY()),
          from.getHeadingDegrees() + progress * angle);
      distance += length * progress - before;
      samples.add(current);
      if (time >= stopAtSeconds) {
        movementFault = true; outcome = "DRIVER_STOP_ABORT"; return false;
      }
      if (time >= budgetSeconds) {
        movementFault = true; outcome = "AUTO_BUDGET_ABORT"; return false;
      }
      if (!parking && time >= scoringDeadline()) { reserveReached = true; return false; }
      if (garden != null && garden.expired(time)) { return false; }
      if (progressGuard != null) {
        double error = Math.hypot(to.getX()-current.getX(), to.getY()-current.getY());
        double headingError = Math.abs(((to.getHeadingDegrees()-current.getHeadingDegrees()+540)%360)-180);
        progressGuard.movement(time, error, headingError);
        if (progressGuard.expired(time)) { return false; }
      }
      // Conservative: settle at the exact endpoint, instead of accepting 1.5in/5deg early.
      if (progress == 1) {
        if (atPoseSince < 0) { atPoseSince = time; }
        else if (time - atPoseSince >= 0.1) { return true; }
      }
      if (time - started >= legTimeoutSeconds) {
        movementFault = !skipStalledSteps; outcome = "LEG_TIMEOUT_ABORT"; return false;
      }
    }
  }

  private boolean dwell(double duration) {
    double started = time;
    while (time - started < duration) {
      time += DT;
      if (time >= stopAtSeconds) { movementFault = true; outcome = "DRIVER_STOP_ABORT"; return false; }
      if (time >= scoringDeadline()) { reserveReached = true; return false; }
    }
    return true;
  }

  private boolean shoot(Stage stage) {
    shootingAttempts++;
    if (stalledShotStages.contains(stage)) {
      dwell(PreloadedHiveAutoConfig.STEP_STUCK_SECONDS);
      return false;
    }
    ContinuousAutoShot shot = new ContinuousAutoShot(time,
        route.continuousFeedSeconds(), PreloadedHiveAutoConfig.SHOOT_BATCH_TIMEOUT_SECONDS);
    while (time < scoringDeadline()) {
      time += DT;
      if (time >= stopAtSeconds) { movementFault = true; outcome = "DRIVER_STOP_ABORT"; return false; }
      // Ideal RPM/pose readiness and gate travel. No tag evidence is required to feed.
      shot.update(time, true, true, shot.feederOn() ? DT : 0, false);
      if (shot.isDone()) {
        if (shot.getState() != ContinuousAutoShot.State.COMPLETE) {
          outcome = "SYNTHETIC_SHOT_FAILED"; return false;
        }
        completedShootingPhases++;
        inventoryUnknown = true;
        inventory.invalidate(); // Timed continuous feed cannot prove four nectars or a tip.
        return true;
      }
    }
    reserveReached = true; return false;
  }

  String summary(Alliance alliance) {
    return String.format(java.util.Locale.US,
        "%s %s: %s; %.2fs, %.2fin, %d/%d stages, %d feed estimate, %d synthetic tips; final (%.2f, %.2f)",
        alliance, dryRun ? "driving-only" : "synthetic live timing", outcome, time, distance,
        completedStages, route.stages().size(), inventory.getTotalFed(), confirmedTips, current.getX(), current.getY());
  }

  void printPickupTimings() {
    for (StageTiming timing : stageTimings) {
      if (!timing.stage.isPickup()) { continue; }
      System.out.printf(java.util.Locale.US,
          "  PICKUP %s: start %.2fs; approach %.2fs; creep %.2fs; dwell %.2fs; total %.2fs; completed %.2fs%n",
          timing.stage, timing.started, timing.approachEnded - timing.started,
          timing.creepEnded - timing.approachEnded, timing.completed - timing.creepEnded,
          timing.completed - timing.started, timing.completed);
    }
  }

  private double scoringDeadline() {
    return budgetSeconds - HiveAutoConfig.PARK_RESERVE_SECONDS;
  }
}
