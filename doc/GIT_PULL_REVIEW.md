# Git pull review (historical snapshot)

## Latest review: November 29, e907512 against efb2008

Only the TeleTourney drive/navigation loop changed. Manual drive and push
recovery now update before a new bumper path starts; manual updates remain
disabled while bumper navigation is active. When navigation ends or cancels,
manual control resumes in that same loop. Navigation still updates Pinpoint,
uses the measured pose, and checks driver/A cancellation and positioning faults.
No functional regression was found in this change; no source fix was needed.

Saved auto pose/alliance handoff, 35% TeleTourney drive cap, bumper targets,
heading hold/push recovery, turret tracking/limits, mechanism controls/HOLD/jam
recovery, and Red/Blue dry-run routes are unchanged from before the pull.
The garden remains three inches short: Blue (60,57), Red (−60,−57).

Validation: Android debug assembly and **396 unit tests passed**, including
auto route simulations, handoff selection, bumper navigation/cancellation,
heading hold and mechanism tests. Hardware behavior was not exercised.

## Latest review: November 28, merge 674476b against 6d4eca9

The pull preserved the four-batch Red/Blue autonomous route: driving-only
`DRY_RUN = true`, three-inch garden standoff (Blue 60,57; Red −60,−57), separated
garden strafe/half-turn, untimed movement, action-error continuation and frozen
odometry fault guard. Intake/gate HOLD and jam recovery, shooter 3200 RPM reverse
and 50-RPM steps, turret limits/tracking, strafe heading hold and push resistance
also survived.

Confirmed and fixed regressions:

- Restored TeleTourney's requested 35% drive cap from the pulled 70% setting.
- Removed the forced starting-pose overwrite. TeleTourney retains its local origin
  until a mapped A reset; TeleOpTourney retains its selected alliance/saved auto pose.
- Restored field-frame gating so tag corrections/navigation cannot treat a local
  origin as absolute field coordinates.
- Corrected bumper route mirroring: Blue stays on +X and Red on −X. Retained the
  pulled waypoint route and heading targets. It starts each leg from measured
  odometry without resetting position to an assumed waypoint. Outer-corridor
  waypoints avoid a direct diagonal across the nominal hive from elsewhere.
- Restored the direct-target test adapter and its existing cancellation/fault
  behavior. Added tests for both alliance waypoint routes, measured path starts,
  park-waypoint skipping and heading completion.

The two new files named `TagPoseCorrectorTest.java` and `PreloadedParkPoseTest.java`
under production sources are empty placeholders and have no runtime effect.
Actual tests remain under `src/test/java`.

Validation: Android debug assembly and **392 unit tests passed**, including
Red/Blue route simulations and mechanism/heading/vision/navigation checks.
Offline tests do not verify physical PID behavior or obstacle clearance.

**The button comparison below describes the pull at review time.** Subsequent
requested changes unify both tournament button maps and add absolute Limelight
pose reset. Use [current tournament controls](TOURNAMENT_CONTROLS.md) for operation.
The old A drive-to-shoot and held-B spit actions have been replaced.

Reviewed merge `2337f42` against its pre-pull parent `71dbf30`.
The pull adds a separate `TeleOpTourney`, automatic-to-teleop pose handoff,
and a method to reset push recovery after an automatic move.

The existing **TeleTourney** mappings and settings survived the merge:

- A reverses intake; Y toggles intake ON/OFF and retains direction.
- X toggles Shoot1, initially 3200 RPM in reverse; D-pad up/down steps by 50 RPM.
- B toggles gate START/HOLD, initially 190 RPM in reverse;
  D-pad left/right steps by 10 RPM, bounded to 0–435 RPM.
- Left bumper re-anchors the tag/odometry comparison; Back clears it.
- Drive and push recovery remain capped at 35%.
- Automatic camera tracking retains the 0.05/0.2/0.35 servo range, smaller
  0.005 steps, 10-Hz limit, 2-degree centering/4-degree resume thresholds,
  and fresh-frame confirmation. Pinpoint remains the position source.
- Gate encoder calibration, explicit velocity PIDF, position HOLD and jam
  recovery remain available, as do the isolated gate diagnostics.

Red/Blue three-batch routes retain the flower reach adjustments, 6-inch shooting
backoff, parking corners and movement tolerances. They remain enabled with live
mechanisms, 2900-RPM Shoot1, 60-RPM gate feeding, and unlimited driving-test timing.

## Driver Station entries

The similarly named OpModes have different behavior. Select **TeleTourney** to
use the controls above.

| Behavior | TeleTourney | Pulled TeleOpTourney |
| --- | --- | --- |
| A | Reverse intake | Drive to autonomous shooting pose |
| Y | Intake ON/OFF, starts OFF | Intake ON/OFF, starts ON |
| X | Shoot1 ON/OFF | Gate START/HOLD |
| B | Gate START/HOLD | Held spit: intake/gate opposite feed direction |
| Shoot1 | 3200 RPM selected, starts OFF | Runs from Play at 3200 RPM |
| Gate | 190 RPM reverse; D-pad left/right adjusts | 60 RPM reverse; fixed setting |
| D-pad up/down after Play | Shooter speed ±50 RPM | Shooter speed ±50 RPM |
| Camera tracking | Automatic Limelight pan | No camera tracking |
| Pose at Play | Own (0,0,0) origin | Saved autonomous pose or selected alliance start |
| Drive power | 35% | Full manual power; 70% during A automatic move |

## Review fixes

- Gate holding in TeleOpTourney now begins after Play, keeping it unpowered in INIT.
- Selecting an alliance in TeleOpTourney selects that alliance's start pose;
  D-pad up restores a saved autonomous pose and its matching alliance. The pose
  lookup also rejects a saved pose belonging to the other alliance.
- Starting a new autonomous clears the previous handoff, including when INIT is
  cancelled. Invalid end poses or a Pinpoint fault cannot retain an older pose.
  Running the existing TeleTourney also invalidates an unused handoff.
- Autonomous camera cleanup runs even if mechanism or follower cleanup throws.
- TeleOpTourney reports actual gate HOLD mode and signed applied/measured RPM,
  keeping encoder direction mismatches visible.

Validation includes the Android debug build and all unit tests, plus new checks
for alliance-specific handoff, invalid/consumed poses and recovery re-arming after
an automatic move. Source review/tests do not establish physical gate encoder
polarity or validate the new TeleOpTourney's straight drive-to-shoot path on the field.

## November 28 pull: 74b1be4 → 83ebe6a

The pull added bumper targets and navigation, plus periodic tag relocalization.
The first build failed with 19 errors because `TagPoseCorrector` and its
`TAG_RELOCALIZE_*` settings were missing. Both tournament entries also inherited
a false field-frame flag, preventing the new tag correction from running.

Completed the missing helper/settings and field-frame tracking. TeleOpTourney
uses its selected field pose; TeleTourney becomes field-aware after a successful
A reset. Kept the pulled bumper navigation at the operator's request. Navigation
now requires a known field pose, cancels for driver input/A in the same loop, and
checks finite pose/Pinpoint status before and after hardware updates.

Periodic corrections require five distinct consistent mapped frames and are
blocked during driving, navigation, A reset, manual turret panning, gate feeding,
push recovery, timeout, or sensor disconnection/fault. This prevents stale-frame
acceptance and pose updates that would reset drive/heading hold during motion.

The pull left heading PID gains, intake 435 RPM START/HOLD, gate 40 RPM reverse
START/HOLD and jam recovery, shooter 3200 RPM reverse, turret D-pad controls and
servo limits intact. Red/Blue autonomous routes and their mechanism settings
were unchanged. Current behavior is documented in [tournament controls](TOURNAMENT_CONTROLS.md).
Validation uses Android assembly, the full unit suite, and new navigation/tag
correction tests. Field obstacle clearance and actual Limelight map accuracy
still require robot testing.
