#!/usr/bin/env python3
"""Generate a centered Limelight fmap from explicitly verified physical tag measurements."""

import argparse
import csv
import json
import math
from pathlib import Path

INCH_TO_METER = 0.0254
FIELD_INCHES = 144.0
DEFAULT_INPUT = Path(__file__).resolve().parents[2] / "config/limelight/biobuzz_tag_measurements.csv"
DEFAULT_OUTPUT = DEFAULT_INPUT.parent / "BIOBUZZ_CUSTOM.fmap"


def rotation(roll, pitch, yaw):
    """Rz(yaw) Ry(pitch) Rx(roll); tag +X is its outward normal, +Z is up at zero tilt."""
    r, p, y = [math.radians(a) for a in (roll, pitch, yaw)]
    cr, sr, cp, sp, cy, sy = math.cos(r), math.sin(r), math.cos(p), math.sin(p), math.cos(y), math.sin(y)
    return [
        [cy*cp, cy*sp*sr-sy*cr, cy*sp*cr+sy*sr],
        [sy*cp, sy*sp*sr+cy*cr, sy*sp*cr-cy*sr],
        [-sp, cp*sr, cp*cr],
    ]


def number(row, key, tag_id):
    try:
        value = float(row[key])
    except (KeyError, TypeError, ValueError) as error:
        raise ValueError(f"Tag {tag_id}: supply measured {key}") from error
    if not math.isfinite(value):
        raise ValueError(f"Tag {tag_id}: {key} must be finite")
    return value


def build_map(rows):
    fiducials = []
    seen = set()
    for row in rows:
        try:
            tag_id = int(row["id"])
        except (KeyError, TypeError, ValueError) as error:
            raise ValueError("Each row needs an integer AprilTag id") from error
        if not 0 <= tag_id <= 586:
            raise ValueError(f"Tag {tag_id}: outside the 36h11 family ID range (0..586)")
        if tag_id in seen:
            raise ValueError(f"Duplicate tag ID {tag_id}")
        seen.add(tag_id)
        if str(row.get("verified", "")).strip().lower() != "true":
            raise ValueError(f"Tag {tag_id}: measurements are not verified; complete the row and set verified=true")
        x, y, z = [number(row, key, tag_id) for key in ("x_inches", "y_inches", "z_inches")]
        if abs(x) > FIELD_INCHES/2 or abs(y) > FIELD_INCHES/2 or z < 0:
            raise ValueError(f"Tag {tag_id}: center must be inside +/-72 field inches and above the floor")
        roll, pitch, yaw = [number(row, key, tag_id) for key in ("roll_deg", "pitch_deg", "yaw_deg")]
        size = number(row, "size_inches", tag_id)
        if not 0 < size <= 12:
            raise ValueError(f"Tag {tag_id}: black-square size must be in (0, 12] inches")
        r = rotation(roll, pitch, yaw)
        position = [v*INCH_TO_METER for v in (x, y, z)]
        transform = [v for i in range(3) for v in (*r[i], position[i])] + [0.0, 0.0, 0.0, 1.0]
        transform = [0.0 if abs(v) < 1e-12 else v for v in transform]
        fiducials.append({"family": "apriltag3_36h11_classic", "id": tag_id, "unique": 1,
                          "size": size*25.4, "transform": transform})
    if not fiducials:
        raise ValueError("No verified tag measurements supplied")
    return {"type": "ftc", "fieldlength": FIELD_INCHES*INCH_TO_METER,
            "fieldwidth": FIELD_INCHES*INCH_TO_METER,
            "fiducials": sorted(fiducials, key=lambda tag: tag["id"])}


def generate(input_path, output_path, overwrite=False):
    with Path(input_path).open(newline="", encoding="utf-8") as source:
        data = build_map(csv.DictReader(source))
    text = json.dumps(data, indent=2, allow_nan=False) + "\n"
    output_path = Path(output_path)
    output_path.parent.mkdir(parents=True, exist_ok=True)
    # Validation finishes before opening output; a bad row cannot replace an existing map.
    with output_path.open("w" if overwrite else "x", encoding="utf-8") as destination:
        destination.write(text)
    return data


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--input", type=Path, default=DEFAULT_INPUT)
    parser.add_argument("--output", type=Path, default=DEFAULT_OUTPUT)
    parser.add_argument("--overwrite", action="store_true", help="Replace an existing output after input validation")
    args = parser.parse_args()
    try:
        data = generate(args.input, args.output, args.overwrite)
    except (OSError, ValueError) as error:
        parser.exit(2, f"No map generated: {error}\n")
    print(f"Wrote {args.output}: tags {[tag['id'] for tag in data['fiducials']]}")
    print("Upload in pipeline 0's Field Map File control, then verify poses at measured robot placements.")


if __name__ == "__main__":
    main()
