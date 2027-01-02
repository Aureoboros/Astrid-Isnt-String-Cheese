"""Render a quick-reference map of the TeamCode source tree."""
from pathlib import Path
from PIL import Image, ImageDraw, ImageFont


ROOT = Path(__file__).resolve().parents[2]
OUT = ROOT / "doc/media/CODE_FILE_MAP.png"
WIDTH, HEIGHT = 2800, 2200
BG = "#f8fafc"
INK = "#172033"
MUTED = "#526070"
LINE = "#8291a5"
FONT_REGULAR = "/System/Library/Fonts/Supplemental/Arial.ttf"
FONT_BOLD = "/System/Library/Fonts/Supplemental/Arial Bold.ttf"
FONT_MONO = "/System/Library/Fonts/Supplemental/Courier New.ttf"

image = Image.new("RGB", (WIDTH, HEIGHT), BG)
draw = ImageDraw.Draw(image)


def font(size, bold=False, mono=False):
    path = FONT_MONO if mono else (FONT_BOLD if bold else FONT_REGULAR)
    return ImageFont.truetype(path, size)


def text(x, y, value, size=25, color=INK, bold=False, mono=False, anchor=None):
    draw.text((x, y), value, fill=color, font=font(size, bold, mono), anchor=anchor)


def card(x, y, w, h, title, rows, fill, border, title_size=29, row_size=23):
    draw.rounded_rectangle((x, y, x + w, y + h), radius=22, fill=fill, outline=border, width=3)
    draw.rounded_rectangle((x, y, x + w, y + 54), radius=22, fill=border)
    draw.rectangle((x, y + 30, x + w, y + 55), fill=border)
    text(x + 20, y + 14, title, title_size, "white", bold=True)
    yy = y + 70
    for row in rows:
        if row == "":
            yy += 11
            continue
        if isinstance(row, tuple):
            label, note = row
            text(x + 20, yy, label, row_size, INK, mono=True)
            if note:
                text(x + 20, yy + row_size + 3, note, row_size - 4, MUTED)
                yy += row_size * 2 + 14
            else:
                yy += row_size + 13
        else:
            text(x + 20, yy, row, row_size, INK)
            yy += row_size + 13


def arrow(x1, y1, x2, y2, label=None):
    draw.line((x1, y1, x2, y2), fill=LINE, width=5)
    angle_vertical = abs(y2 - y1) >= abs(x2 - x1)
    if angle_vertical:
        points = [(x2, y2), (x2 - 11, y2 - 18), (x2 + 11, y2 - 18)] if y2 >= y1 else [
            (x2, y2), (x2 - 11, y2 + 18), (x2 + 11, y2 + 18)]
    else:
        points = [(x2, y2), (x2 - 18, y2 - 11), (x2 - 18, y2 + 11)] if x2 >= x1 else [
            (x2, y2), (x2 + 18, y2 - 11), (x2 + 18, y2 + 11)]
    draw.polygon(points, fill=LINE)
    if label:
        mx, my = (x1 + x2) / 2, (y1 + y2) / 2
        box = draw.textbbox((mx, my), label, font=font(18, bold=True), anchor="mm")
        draw.rounded_rectangle((box[0] - 8, box[1] - 4, box[2] + 8, box[3] + 4), radius=7, fill=BG)
        text(mx, my, label, 18, MUTED, bold=True, anchor="mm")


text(70, 42, "FTC 2026–27 TeamCode — code file map", 50, INK, bold=True)
text(72, 105, "Paths below are relative to:", 25, MUTED)
text(430, 105, "TeamCode/src/main/java/org/firstinspires/ftc/teamcode/", 25, "#334155", mono=True)
text(70, 143, "Blue = Driver Station entry point   Purple = coordinator   Green = routes/config   Orange = robot services", 22, MUTED)

# Dependency arrows are placed first so cards remain visually dominant.
arrow(475, 645, 475, 745, "extends / calls")
arrow(1740, 645, 1740, 745, "extends")
arrow(2280, 645, 2280, 745, "selects route")
arrow(475, 1075, 475, 1195, "uses")
arrow(1360, 1075, 1360, 1195, "uses")
arrow(2260, 1125, 2260, 1195, "uses")

card(60, 190, 830, 455, "DRIVER STATION — TELEOP", [
    ("opmodes/TeleTourney.java", "Primary tournament TeleOp and shared implementation"),
    ("opmodes/TeleOpTourney.java", "TeleTourney variant with explicit alliance/start pose"),
    ("opmodes/TeleTourneyDouble.java", "Gate-speed/start-stop tournament variant"),
    ("opmodes/HoldPositionTeleOp.java", "Position-hold driving mode"),
    ("opmodes/GridFieldNav.java", "Manual field-grid navigation"),
], "#eaf3ff", "#2563a9")

card(920, 190, 1820, 455, "DRIVER STATION — AUTONOMOUS", [
    ("opmodes/RedPreloadedHiveAuto.java / BluePreloadedHiveAuto.java", "Primary 2-tip entries"),
    ("opmodes/RedPreloaded3tipHiveAuto.java / BluePreloaded3tipHiveAuto.java", "Primary 3-tip entries"),
    ("opmodes/OneTipRedAuto.java / OneTipBlueAuto.java", "One-tip entries"),
    ("opmodes/AutoRBackup.java / AutoBBackup.java", "Backup route entries"),
    ("opmodes/ParkR.java / ParkB.java / NineRedAuto.java / Eight*.java", "Parking and short-route autos"),
], "#eaf3ff", "#2563a9")

card(60, 745, 830, 330, "TELEOP COORDINATOR", [
    ("opmodes/TeleTourney.java", "Main loop: drive, mechanisms, tags, bumper navigation"),
    ("control/DualGamepadDriveControls.java", "Stick/trigger drive mapping"),
    ("control/TeleTourneyMechanismControls.java", "Y/X/B/A/back/d-pad mechanism behavior"),
    ("control/StrafeHeadingHold.java", "Corrects heading while strafing"),
], "#f2edff", "#7254b3")

card(920, 745, 890, 330, "AUTO COORDINATOR", [
    ("opmodes/BiobuzzHiveAuto.java", "Shared movement, pickups, shooting, recovery and parking"),
    ("opmodes/Preloaded3tipHiveAuto.java", "3-tip overrides: 2-tip-matched shots and field pickup"),
    ("opmodes/BackupHiveAutoBase.java", "Shared one-tip/backup mechanism behavior"),
    ("control/AutoStageRecovery.java", "Continue/skip behavior after a failed stage"),
], "#f2edff", "#7254b3")

card(1840, 745, 900, 380, "AUTO ROUTE GEOMETRY", [
    ("navigation/PreloadedHiveAutoRoute.java", "2-tip stages, waypoints and near-side park"),
    ("navigation/Preloaded3tipHiveAutoRoute.java", "3-tip stages plus field pickup"),
    ("navigation/OneTipAutoRoute.java", "One-tip sequence"),
    ("navigation/BackupHiveAutoRoute.java", "Backup sequence"),
    ("navigation/ParkReturnAutoRoute.java", "Park out-and-back sequence"),
], "#edf9f0", "#39815a")

card(60, 1195, 620, 540, "CONFIGURATION", [
    ("config/RobotConfig.java", "Hardware names, RPMs, motor direction, TeleOp constants"),
    ("config/HiveAutoConfig.java", "Shared auto power, tolerances and tag ranges"),
    ("config/PreloadedHiveAutoConfig.java", "2-tip pickup, timing, shooting and park tuning"),
    ("config/Preloaded3tipHiveAutoConfig.java", "3-tip field-pickup and feed tuning"),
    ("config/CameraPanConfig.java", "Turret limits, presets and tracking gains"),
    ("config/FlowerServoConfig.java", "Flower-servo safe positions"),
    (".run/RobotConfig.xml", "Hub ports and configured hardware names (project root)"),
], "#edf9f0", "#39815a", row_size=21)

card(710, 1195, 620, 540, "LOCALIZATION + VISION", [
    ("localization/PinpointOdometryLocalizer.java", "Pinpoint odometry pose source"),
    ("localization/AprilTagTracker.java", "Limelight results, tag range/height"),
    ("localization/LimelightFieldPose.java", "Mapped AprilTag field pose"),
    ("localization/AbsolutePoseReset.java", "A-button absolute pose reset logic"),
    ("localization/AutonomousInitPoseLocalizer.java", "AprilTag checks during Auto INIT"),
    ("localization/AutoPoseHandoff.java", "Auto final pose passed into TeleOp"),
    ("control/LimelightPanController.java", "Turns turret toward detected tag"),
], "#fff4e8", "#bb6c21", row_size=21)

card(1360, 1195, 620, 540, "DRIVE + NAVIGATION", [
    ("pedroPathing/Constants.java", "Pedro/Pinpoint constants and localization setup"),
    ("pedroPathing/RobotMecanum.java", "Pedro follower construction"),
    ("pedroPathing/BumperNavigation.java", "Left/right bumper hive navigation"),
    ("pedroPathing/PushTunaFinal.java", "Push resistance / return-to-position behavior"),
    ("drive/MecanumKinematics.java", "Wheel-power mixing math"),
    ("subsystems/MecanumDrive.java", "Four drive motors"),
    ("navigation/BiobuzzFieldMap.java", "Field axes, starts and named locations"),
], "#fff4e8", "#bb6c21", row_size=21)

card(2010, 1195, 730, 540, "MECHANISMS + TELEMETRY", [
    ("subsystems/SingleShooterSubsystem.java", "Shoot1 velocity control"),
    ("subsystems/IntakeSubsystem.java", "Intake start/hold/reverse"),
    ("subsystems/GateMotorSubsystem.java", "Gate RPM, hold and encoder access"),
    ("control/GateJamRecoveryController.java", "Automatic jam detection and recovery"),
    ("subsystems/FlowerServoSubsystem.java", "Flower pickup servo"),
    ("telemetry/OdometryTelemetry.java", "Pinpoint and ticks-to-inches display"),
    ("telemetry/PowerTelemetry.java", "Hub voltage/current diagnostics"),
], "#fff4e8", "#bb6c21", row_size=21)

card(60, 1780, 1315, 335, "COMPONENT TEST OPMODES", [
    ("opmodes/DriveMotorTestTeleOp.java / Odometry*TestTeleOp.java", "Drive and Pinpoint checks"),
    ("opmodes/LimelightTestTeleOp.java / LimelightServoTrackingTeleOp.java", "Tag detection and turret tracking"),
    ("opmodes/ShooterTestTeleOp.java / Gate*TestTeleOp.java / IntakeTestTeleOp.java", "Individual mechanisms"),
    ("opmodes/FlowerServo*TestTeleOp.java / ServoMotorTestTeleOp.java", "Servo range tests"),
], "#f1f4f7", "#657386", row_size=20)

card(1425, 1780, 1315, 335, "UNIT TESTS + QUICK DOCUMENTATION", [
    ("TeamCode/src/test/java/...", "Mirrors config/control/localization/navigation/opmode/subsystem packages"),
    ("navigation/HiveRouteMovementSimulator.java", "Offline autonomous route and timing simulation"),
    ("doc/QUICK_CHANGES.md", "Fast lookup for controls, directions, offsets and tuning"),
    ("doc/TOURNAMENT_CONTROLS.md + doc/BIOBUZZ_*_AUTO.md", "Operator controls and autonomous route details"),
], "#f1f4f7", "#657386", row_size=20)

text(WIDTH - 65, HEIGHT - 32, "Generated from the current project source tree", 19, MUTED, anchor="rs")
OUT.parent.mkdir(parents=True, exist_ok=True)
image.save(OUT)
print(OUT)
