"""Render the primary Red/Blue two-tip autos from compiled production waypoints."""
from pathlib import Path
import math
import subprocess
from PIL import Image, ImageDraw, ImageFont

ROOT = Path(__file__).resolve().parents[2]
JAVA = "/Applications/Android Studio.app/Contents/jbr/Contents/Home/bin/java"
CLASSES = ROOT / "TeamCode/build/intermediates/javac/debug/compileDebugJavaWithJavac/classes"
DATA = subprocess.check_output([
    JAVA, "--class-path", str(CLASSES), str(ROOT / "tools/diagrams/TwoTipDiagramData.java")
], text=True)
POINTS = {"RED": [], "BLUE": []}
for row in DATA.splitlines():
    alliance, number, name, kind, x, y, heading = row.split("|")
    POINTS[alliance].append((int(number), name, kind, float(x), float(y), float(heading)))

COLORS = ["#334155", "#be123c", "#ea580c", "#0284c7", "#ca8a04", "#7c3aed", "#111827"]
NAMES = ["Start", "Shoot 4 preloads: hive 1 / tip 1", "Garden pickup: collect 4",
         "Shoot 4: hive 2", "Flower 2 pickup: collect 4",
         "Shoot 4: hive 2 / tip 2", "PARK — stop and brake"]
FONT = "/System/Library/Fonts/Supplemental/Arial.ttf"


def render(alliances, output, title):
    combined = len(alliances) == 2
    width = 2100 if combined else 1100
    height = 1470
    image = Image.new("RGB", (width, height), "#f8fafc")
    draw = ImageDraw.Draw(image)

    def text(x, y, value, size=24, color="#172b4d", anchor=None):
        draw.text((x, y), value, fill=color, font=ImageFont.truetype(FONT, size), anchor=anchor)

    def arrow(a, b, color, line_width=4):
        if math.hypot(a[0] - b[0], a[1] - b[1]) < 1:
            return
        draw.line([a, b], fill=color, width=line_width)
        mid = ((a[0] + b[0]) / 2, (a[1] + b[1]) / 2)
        angle = math.atan2(b[1] - a[1], b[0] - a[0])
        head = [mid]
        for delta in [-0.55, 0.55]:
            head.append((mid[0] - 15 * math.cos(angle + delta),
                         mid[1] - 15 * math.sin(angle + delta)))
        draw.polygon(head, fill=color)

    def marker(point, label, color):
        x, y = point
        if len(label) > 1:
            draw.rounded_rectangle((x - 33, y - 17, x + 33, y + 17), radius=9,
                                   fill=color, outline="white", width=2)
            text(x, y, label, 19, "white", "mm")
        else:
            draw.ellipse((x - 15, y - 15, x + 15, y + 15), fill=color, outline="white", width=2)
            text(x, y, label, 18, "white", "mm")

    text(55, 28, title, 45)
    text(55, 90, "Three shooting phases, two pickups, two planned hive tips, then park.", 27)
    text(55, 130, "Field-center inches. Lines include production corridor waypoints; arrows show travel direction.", 24)

    targets_by_alliance = {}
    for panel, alliance in enumerate(alliances):
        left = 100 + panel * 1100

        def field(x, y):
            return left + (x + 72) * (800 / 144), 230 + (72 - y) * (800 / 144)

        alliance_color = "#b91c1c" if alliance == "RED" else "#1d4ed8"
        text(left + 400, 190, alliance, 32, alliance_color, "mm")
        draw.rectangle([field(-72, 72), field(72, -72)], fill="white", outline="#334155", width=3)
        for seam in range(-48, 72, 24):
            draw.line([field(seam, 72), field(seam, -72)], fill="#e2e8f0", width=2)
            draw.line([field(-72, seam), field(72, seam)], fill="#e2e8f0", width=2)
        draw.line([field(0, 72), field(0, -72)], fill="#94a3b8", width=2)
        draw.rectangle([field(-24.73, 19.475), field(24.73, -19.475)],
                       fill="#dce2e9", outline="#64748b", width=2)
        text(*field(0, 0), "HIVE", 25, anchor="mm")
        draw.rectangle([field(-72, 48), field(-61, 24)], fill="#fee2e2", outline="#fca5a5", width=2)
        draw.rectangle([field(61, -24), field(72, -48)], fill="#dbeafe", outline="#93c5fd", width=2)
        for tick in [-72, -48, -24, 0, 24, 48, 72]:
            text(field(tick, -72)[0], 1053, str(tick), 20, anchor="mm")
            text(left - 15, field(-72, tick)[1], str(tick), 20, anchor="rm")
        text(left + 400, 1088, "Audience / -Y    |    +X points right", 22, anchor="mm")

        previous = POINTS[alliance][0]
        for row in POINTS[alliance][1:]:
            arrow(field(previous[3], previous[4]), field(row[3], row[4]), COLORS[row[0]])
            previous = row
        targets = {row[0]: row for row in POINTS[alliance] if row[2] == "TARGET"}
        targets_by_alliance[alliance] = targets
        for number, label in [(0, "S"), (1, "1"), (2, "2"), (3, "3,5"), (4, "4"), (6, "P")]:
            row = targets[number]
            marker(field(row[3], row[4]), label, COLORS[number])
        if alliance == "RED":
            text(*field(-7, -53), "Hive 1", 20)
            text(*field(-7, 53), "Hive 2", 20)
        else:
            text(*field(2, 54), "Hive 1", 20)
            text(*field(2, -53), "Hive 2", 20)

    text(65, 1138, "Order / action", 25)
    coordinate_x = [1170, 1620] if combined else [730]
    for alliance, x in zip(alliances, coordinate_x):
        text(x, 1138, alliance + " (X, Y, heading)", 25)
    for number in range(7):
        y = 1184 + number * 36
        draw.rectangle((65, y + 2, 81, y + 22), fill=COLORS[number])
        text(100, y, f"{'S' if number == 0 else number}. {NAMES[number]}", 23)
        for alliance, x in zip(alliances, coordinate_x):
            row = targets_by_alliance[alliance][number]
            text(x, y, f"({row[3]:g}, {row[4] + 0.0:g}, {row[5]:g} deg)", 22)

    footer = ("Generated from PreloadedHiveAutoRoute; shooting counts/tips are planned, not sensed."
              if not combined else
              "Generated from PreloadedHiveAutoRoute after a TeamCode build; shooting counts/tips are planned, not sensed.")
    text(65, 1432, footer, 21)
    output.parent.mkdir(parents=True, exist_ok=True)
    image.save(output)
    print(output)


render(["RED", "BLUE"], ROOT / "doc/media/BIOBUZZ_TWO_TIP_PATH.png",
       "2-tip autonomous path — Red and Blue")
render(["RED"], ROOT / "doc/media/RED_AUTO_POSITIONS.png", "Red 2-tip autonomous path")
render(["BLUE"], ROOT / "doc/media/BLUE_AUTO_POSITIONS.png", "Blue 2-tip autonomous path")
