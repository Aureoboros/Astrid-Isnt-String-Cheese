"""Draw the configured 9R route to scale. Requires Pillow; run from any directory."""
from pathlib import Path
import re
from PIL import Image, ImageDraw, ImageFont

ROOT = Path(__file__).resolve().parents[2]
JAVA = ROOT / "TeamCode/src/main/java/org/firstinspires/ftc/teamcode"
OUT = ROOT / "doc/media/NINE_RED_AUTO.png"


def constant(file, name):
    text = (JAVA / file).read_text()
    return float(re.search(r"\b" + name + r"\s*=\s*([0-9.]+)\s*;", text).group(1))


length = constant("config/RobotConfig.java", "START_LENGTH_INCHES")
width = constant("config/RobotConfig.java", "START_WIDTH_INCHES")
clearance = constant("navigation/NineRedAutoRoute.java", "SIDE_WALL_CLEARANCE_INCHES")
distance = constant("navigation/NineRedAutoRoute.java", "FORWARD_DISTANCE_INCHES")
half_field = constant("navigation/BiobuzzFieldMap.java", "FIELD_SIZE_INCHES") / 2
start = (-half_field + width / 2 + clearance, half_field - length / 2)
end = (start[0], start[1] - distance)

img = Image.new("RGB", (1600, 1040), "#f8fafc")
draw = ImageDraw.Draw(img)
FONT = "/System/Library/Fonts/Supplemental/Arial.ttf"


def label(x, y, text, size=23, color="#172b4d", anchor=None):
    draw.text((x, y), text, font=ImageFont.truetype(FONT, size), fill=color, anchor=anchor)


def arrow(a, b, color, thickness=5):
    import math
    draw.line([a, b], fill=color, width=thickness)
    angle = math.atan2(b[1] - a[1], b[0] - a[0])
    tip = [b]
    for offset in [-0.55, 0.55]:
        tip.append((b[0] - 15 * math.cos(angle + offset), b[1] - 15 * math.sin(angle + offset)))
    draw.polygon(tip, fill=color)


label(50, 32, f"9R  |  Forward {distance:g} inches, then stop", 40)
label(50, 87, "Robot-center coordinates in inches. Heading stays at -90 degrees (toward -Y).", 24)
label(50, 140, "Field context", 29)
label(800, 140, "Red corner detail (to scale)", 29)

# Whole-field context. North is up, +X is right, audience is below the field.
def field(x, y):
    return 60 + (x + half_field) * 4.3, 205 + (half_field - y) * 4.3


draw.rectangle([field(-72, 72), field(72, -72)], fill="white", outline="#334155", width=4)
for seam in range(-48, 72, 24):
    draw.line([field(seam, 72), field(seam, -72)], fill="#e2e8f0", width=2)
    draw.line([field(-72, seam), field(72, seam)], fill="#e2e8f0", width=2)
draw.line([field(0, 72), field(0, -72)], fill="#94a3b8", width=3)
draw.rectangle([field(-24.73, 19.475), field(24.73, -19.475)], fill="#dce2e9", outline="#64748b", width=2)
label(*field(0, 0), "HIVE", 22, anchor="mm")
draw.rectangle([field(-72, 48), field(-61, 24)], fill="#fecaca", outline="#b91c1c", width=3)
label(*field(-20, 63), "RED", 20, "#b91c1c", "mm")
label(*field(35, 63), "BLUE", 20, "#1d4ed8", "mm")
draw.rectangle([field(-72, 72), field(-39, 40)], outline="#0f766e", width=4)
arrow(field(*start), field(*end), "#0f766e", 5)
label(370, 182, "Far wall / +Y", 21, anchor="mm")
label(370, 855, "Audience / -Y", 21, anchor="mm")
label(60, 885, "Red park zone shown in pale red (nominal).", 21)

# Enlarged corner. The footprint at each endpoint is shown independently.
def zoom(x, y):
    return 810 + (x + 74) * 17, 205 + (74 - y) * 17


draw.rectangle([zoom(-74, 74), zoom(-37, 37)], fill="white", outline="#d5dde7", width=2)
draw.rectangle([zoom(-72, 48), zoom(-61, 37)], fill="#fee2e2", outline="#b91c1c", width=2)
for v in sorted({48, end[1], start[1], 72}):
    draw.line([zoom(-72, v), zoom(-37, v)], fill="#e2e8f0", width=1)
    label(zoom(-37, v)[0] + 7, zoom(-37, v)[1], f"Y {v:g}", 17, anchor="lm")
draw.line([zoom(-72, 72), zoom(-37, 72)], fill="#334155", width=6)
draw.line([zoom(-72, 72), zoom(-72, 37)], fill="#b91c1c", width=6)


def robot(center, fill, outline):
    x, y = center
    box = [zoom(x - width / 2, y + length / 2), zoom(x + width / 2, y - length / 2)]
    layer = Image.new("RGBA", img.size)
    painter = ImageDraw.Draw(layer)
    painter.rectangle(box, fill=fill, outline=outline, width=4)
    img.paste(layer, (0, 0), layer)


robot(start, (59, 130, 246, 42), "#2563eb")
robot(end, (249, 115, 22, 42), "#ea580c")
for point, color in [(start, "#2563eb"), (end, "#ea580c")]:
    px, py = zoom(*point)
    draw.ellipse((px - 7, py - 7, px + 7, py + 7), fill=color)
arrow(zoom(*start), zoom(*end), "#0f766e", 6)
label(*zoom(-55, 59), f"{distance:g} in forward", 21)
label(*zoom(-47, 67), "START (blue)", 21, "#2563eb")
label(*zoom(-47, 65.6), f"({start[0]:g}, {start[1]:g})", 21, "#2563eb")
label(*zoom(-47, 52), "STOP (orange)", 21, "#c2410c")
label(*zoom(-47, 50.6), f"({end[0]:g}, {end[1]:g})", 21, "#c2410c")
label(*zoom(-70.5, 44), "Red park", 19, "#b91c1c")
label(*zoom(-70.5, 42.7), "zone", 19, "#b91c1c")
label(*zoom(-60, 73.3), "Rear touches far wall", 20, anchor="mm")
a, b = zoom(-72, 69), zoom(start[0] - width / 2, 69)
draw.line([a, b], fill="#b91c1c", width=3)
for x, y in [a, b]:
    draw.line([(x, y - 8), (x, y + 8)], fill="#b91c1c", width=3)
label((a[0] + b[0]) / 2, a[1] - 13, f"{clearance:g} in", 20, "#b91c1c", "mb")
label(820, 850, f"Footprints: {length:g} x {width:g} inches. Robot front faces down.", 21)
label(820, 885, "Right chassis edge is 6 inches from Red (-X) wall.", 21)
label(50, 957, f"Ideal route diagram; simulation verified {distance:g} inches of travel, constant heading and no return leg.", 23)
label(50, 992, "70% maximum drive power. At completion: zero drive power + BRAKE. Actual motion depends on tuning.", 22)
OUT.parent.mkdir(parents=True, exist_ok=True)
img.save(OUT)
print(OUT)
