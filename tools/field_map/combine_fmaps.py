#!/usr/bin/env python3
"""Combine supplied BIOBUZZ maps, preserving tag transforms in their source frame."""

import argparse
import copy
import json
import math
from pathlib import Path

from build_fmap import FIELD_INCHES, INCH_TO_METER

CONFIG = Path(__file__).resolve().parents[2] / "config/limelight"
DEFAULT_INPUTS = [CONFIG / "source_maps" / f"BIOBUZZ_HiveFlat_{side}.fmap"
                  for side in ("Red", "Blue")]
DEFAULT_OUTPUT = CONFIG / "BIOBUZZ_HiveFlat_Combined.fmap"


def validate_tag(tag):
    tag_id = tag.get("id")
    if type(tag_id) is not int or not 0 <= tag_id <= 586:
        raise ValueError("Invalid 36h11 tag ID")
    if tag.get("family") != "apriltag3_36h11_classic":
        raise ValueError(f"Tag {tag_id}: expected classic 36h11 family")
    size = tag.get("size")
    if type(size) not in (int, float) or not math.isfinite(size) or not 0 < size <= 304.8:
        raise ValueError(f"Tag {tag_id}: invalid millimeter size")
    t = tag.get("transform")
    if (not isinstance(t, list) or len(t) != 16
            or any(type(v) not in (int, float) or not math.isfinite(v) for v in t)):
        raise ValueError(f"Tag {tag_id}: expected finite 4x4 transform")
    if any(abs(v-e) > 1e-8 for v, e in zip(t[12:], (0, 0, 0, 1))):
        raise ValueError(f"Tag {tag_id}: invalid homogeneous last row")
    r = [t[i:i+3] for i in (0, 4, 8)]
    for i in range(3):
        for j in range(3):
            if abs(sum(r[i][k]*r[j][k] for k in range(3)) - (1 if i == j else 0)) > 1e-6:
                raise ValueError(f"Tag {tag_id}: rotation must be orthonormal")
    det = (r[0][0]*(r[1][1]*r[2][2]-r[1][2]*r[2][1])
           - r[0][1]*(r[1][0]*r[2][2]-r[1][2]*r[2][0])
           + r[0][2]*(r[1][0]*r[2][1]-r[1][1]*r[2][0]))
    if abs(det-1) > 1e-6:
        raise ValueError(f"Tag {tag_id}: rotation must have determinant +1")
    half = FIELD_INCHES * INCH_TO_METER / 2
    if abs(t[3]) > half or abs(t[7]) > half or t[11] < 0:
        raise ValueError(f"Tag {tag_id}: center outside centered FTC field or below floor")


def combine_maps(maps):
    tags = {}
    for data in maps:
        if data.get("type") != "ftc" or not isinstance(data.get("fiducials"), list):
            raise ValueError("Expected an FTC map with a fiducials list")
        for tag in data["fiducials"]:
            if not isinstance(tag, dict):
                raise ValueError("Expected a fiducial object")
            validate_tag(tag)
            if tag["id"] in tags:
                raise ValueError(f"Duplicate tag ID {tag['id']}; select one hive state per ID")
            tags[tag["id"]] = copy.deepcopy(tag)
    if not tags:
        raise ValueError("No fiducials to combine")
    # Metadata correction only: never rescale/rotate/translate any source tag pose.
    return {"type": "ftc", "fieldlength": FIELD_INCHES * INCH_TO_METER,
            "fieldwidth": FIELD_INCHES * INCH_TO_METER,
            "fiducials": [tags[key] for key in sorted(tags)]}


def generate(inputs, output, overwrite=False):
    data = combine_maps([json.loads(Path(p).read_text()) for p in inputs])
    text = json.dumps(data, indent=2, allow_nan=False) + "\n"
    output = Path(output)
    output.parent.mkdir(parents=True, exist_ok=True)
    with output.open("w" if overwrite else "x") as destination:
        destination.write(text)
    return data


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--input", type=Path, nargs="+", default=DEFAULT_INPUTS)
    parser.add_argument("--output", type=Path, default=DEFAULT_OUTPUT)
    parser.add_argument("--overwrite", action="store_true")
    args = parser.parse_args()
    try:
        data = generate(args.input, args.output, args.overwrite)
    except (OSError, ValueError) as error:
        parser.exit(2, f"No map generated: {error}\n")
    print(f"Wrote {args.output}: IDs {[t['id'] for t in data['fiducials']]}")
    print("Tag poses preserved. Confirm source axes/origin match Pedro before an absolute reset.")


if __name__ == "__main__":
    main()
