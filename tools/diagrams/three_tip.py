"""Render both 3-tip routes using compiled Java waypoints. Requires Pillow and a TeamCode build."""
from pathlib import Path
import math
import subprocess
from PIL import Image, ImageDraw, ImageFont

ROOT = Path(__file__).resolve().parents[2]
JAVA = "/Applications/Android Studio.app/Contents/jbr/Contents/Home/bin/java"
CLASSES = ROOT / "TeamCode/build/intermediates/javac/debug/compileDebugJavaWithJavac/classes"
DATA = subprocess.check_output([JAVA, "--class-path", str(CLASSES),
                               str(ROOT / "tools/diagrams/ThreeTipDiagramData.java")], text=True)
POINTS = {"RED": [], "BLUE": []}
for row in DATA.splitlines():
    alliance, number, name, kind, x, y, heading = row.split("|")
    POINTS[alliance].append((int(number), name, kind, float(x), float(y), float(heading)))

COLORS = ["#334155", "#be123c", "#ea580c", "#7c3aed", "#ca8a04", "#0f766e",
          "#0284c7", "#db2777", "#6d28d9", "#dc2626", "#111827"]
NAMES = ["Start", "Shoot preloads: hive 1 / tip 1", "Garden pickup",
         "Shoot 4: hive 2", "Flower 2 pickup", "Shoot 4: hive 2 / tip 2",
         "Flower 1 pickup", "Shoot 4: hive 1", "Field pickup beside parking",
         "Shoot 4: hive 1 / tip 3", "PARK — stop and brake"]
img = Image.new("RGB", (2100, 1700), "#f8fafc")
draw = ImageDraw.Draw(img)
FONT = "/System/Library/Fonts/Supplemental/Arial.ttf"


def text(x, y, value, size=24, color="#172b4d", anchor=None):
    draw.text((x, y), value, fill=color, font=ImageFont.truetype(FONT, size), anchor=anchor)


def arrow(a, b, color, width=4):
    if math.hypot(a[0] - b[0], a[1] - b[1]) < 1:
        return
    draw.line([a, b], fill=color, width=width)
    # Arrow halfway along the leg leaves endpoint labels clear.
    mid = ((a[0] + b[0]) / 2, (a[1] + b[1]) / 2)
    angle = math.atan2(b[1] - a[1], b[0] - a[0])
    pts = [mid]
    for delta in [-.55, .55]:
        pts.append((mid[0] - 15 * math.cos(angle + delta), mid[1] - 15 * math.sin(angle + delta)))
    draw.polygon(pts, fill=color)


def marker(point, label, color):
    x, y = point
    draw.ellipse((x - 15, y - 15, x + 15, y + 15), fill=color, outline="white", width=2)
    text(x, y, label, 18, "white", "mm")


text(60, 30, "3-tip autonomous path — Red and Blue", 45)
text(60, 92, "Five shooting phases, four pickups, then park after the third tip attempt.", 27)
text(60, 133, "Field-center coordinates (inches). Lines show production approach waypoints; arrows show direction.", 25)

TARGETS = {}
for alliance, left in [("RED", 100), ("BLUE", 1200)]:
    def field(x, y):
        return left + (x + 72) * (800 / 144), 235 + (72 - y) * (800 / 144)

    text(left + 400, 194, alliance, 32, "#b91c1c" if alliance == "RED" else "#1d4ed8", "mm")
    draw.rectangle([field(-72, 72), field(72, -72)], fill="white", outline="#334155", width=3)
    for seam in range(-48, 72, 24):
        draw.line([field(seam, 72), field(seam, -72)], fill="#e2e8f0", width=2)
        draw.line([field(-72, seam), field(72, seam)], fill="#e2e8f0", width=2)
    draw.line([field(0, 72), field(0, -72)], fill="#94a3b8", width=2)
    draw.rectangle([field(-24.73, 19.475), field(24.73, -19.475)], fill="#dce2e9", outline="#64748b", width=2)
    text(*field(0, 0), "HIVE", 25, anchor="mm")
    draw.rectangle([field(-72, 48), field(-61, 24)], fill="#fee2e2", outline="#fca5a5", width=2)
    draw.rectangle([field(61, -24), field(72, -48)], fill="#dbeafe", outline="#93c5fd", width=2)
    for tick in [-72, -48, -24, 0, 24, 48, 72]:
        text(field(tick, -72)[0], 1058, str(tick), 20, anchor="mm")
        text(left - 15, field(-72, tick)[1], str(tick), 20, anchor="rm")
    text(left + 400, 1091, "Audience / -Y    |    +X points right", 22, anchor="mm")

    previous = POINTS[alliance][0]
    for row in POINTS[alliance][1:]:
        arrow(field(previous[3], previous[4]), field(row[3], row[4]), COLORS[row[0]], 4 if row[0] < 10 else 7)
        previous = row
    targets = {row[0]: row for row in POINTS[alliance] if row[2] == "TARGET"}
    TARGETS[alliance] = targets
    # Multiple phases at one physical shooting position are grouped, not displaced on the map.
    groups = [(0, "S"), (1, "1,7,9"), (2, "2"), (3, "3,5"), (4, "4"),
              (6, "6"), (8, "8"), (10, "P")]
    for number, value in groups:
        row = targets[number]
        center = field(row[3], row[4])
        if len(value) > 1:
            x, y = center
            draw.rounded_rectangle((x - 40, y - 17, x + 40, y + 17), radius=9,
                                   fill=COLORS[number], outline="white", width=2)
            text(x, y, value, 20, "white", "mm")
        else:
            marker(center, value, COLORS[number])
    if alliance == "RED":
        text(*field(-7, -53), "Hive 1", 20)
        text(*field(-7, 53), "Hive 2", 20)
    else:
        text(*field(2, 54), "Hive 1", 20)
        text(*field(2, -53), "Hive 2", 20)

text(70, 1140, "Order / action", 25)
text(1170, 1140, "Red (X, Y, heading)", 25)
text(1620, 1140, "Blue (X, Y, heading)", 25)
for number in range(11):
    y = 1185 + number * 36
    draw.rectangle((70, y + 2, 86, y + 22), fill=COLORS[number])
    text(105, y, f"{'S' if number == 0 else number}. {NAMES[number]}", 24)
    for alliance, x in [("RED", 1170), ("BLUE", 1620)]:
        row = TARGETS[alliance][number]
        text(x, y, f"({row[3]:g}, {row[4]:g}, {row[5]:g} deg)", 23)

text(70, 1602, "Field pickup (8) is provisional. Tip labels are planned attempts; no physical tip is claimed by this diagram.", 23)
text(70, 1640, "Ideal movement only: about 52–112 seconds in the test profiles. 70% drive; five-second feeds; final park uses wheel BRAKE.", 23)
OUT = ROOT / "doc/media/BIOBUZZ_THREE_TIP_PATH.png"
OUT.parent.mkdir(parents=True, exist_ok=True)
img.save(OUT)
print(OUT)
