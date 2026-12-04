#!/usr/bin/env python3
"""Create a trial map for selected tag panels with optional measured center height."""

import argparse
import copy
import json
import math
from pathlib import Path

from combine_fmaps import CONFIG, combine_maps, validate_tag

DEFAULT_INPUT = CONFIG / "BIOBUZZ_HiveFlat_Combined.fmap"
DEFAULT_OUTPUT = CONFIG / "BIOBUZZ_BlueFace42_45_30deg_TRIAL.fmap"
DEFAULT_IDS = (42, 43, 44, 45)
DEFAULT_HEIGHT_INCHES = 49.0


def tilt_map(source, face_angle_deg, tag_ids, height_inches=None):
    """Trial convention: local +Z is face normal; source normals are horizontal +/-X.

    Face angle is the panel-to-floor angle, not camera pitch or Euler pitch.
    Rotate about field Y through each tag center so its normal points upward.
    """
    if not math.isfinite(face_angle_deg) or not 0 <= face_angle_deg <= 90:
        raise ValueError("Tag face angle to floor must be finite and in [0, 90] degrees")
    if height_inches is not None and (not math.isfinite(height_inches) or height_inches < 0):
        raise ValueError("Tag-center height must be finite and nonnegative (floor inches)")
    # Validate all transforms/IDs before changing a copy or producing output.
    combine_maps([source])
    selected = set(tag_ids)
    known = {tag["id"] for tag in source["fiducials"]}
    if not selected or not selected <= known:
        raise ValueError("Select at least one ID, and every selected ID must exist in the map")
    result = copy.deepcopy(source)
    for tag in result["fiducials"]:
        if tag["id"] not in selected:
            continue
        t = tag["transform"]
        normal = (t[2], t[6], t[10])
        if abs(abs(normal[0])-1) > 1e-6 or abs(normal[1]) > 1e-6 or abs(normal[2]) > 1e-6:
            raise ValueError(f"Tag {tag['id']}: requires original horizontal +/-X face normal; do not tilt twice")
        # Negative-X face uses +pitch; positive-X face uses -pitch.
        pitch = math.radians((90-face_angle_deg) * (-1 if normal[0] > 0 else 1))
        c, s = math.cos(pitch), math.sin(pitch)
        field_rotation = ((c,0,s), (0,1,0), (-s,0,c))
        original_rotation = [t[i:i+3] for i in (0,4,8)]
        for i in range(3):
            for j in range(3):
                value = sum(field_rotation[i][k]*original_rotation[k][j] for k in range(3))
                t[4*i+j] = 0.0 if abs(value) < 1e-12 else value
        if height_inches is not None:
            t[11] = height_inches * 0.0254
        validate_tag(tag)
    return result


def generate(input_path, output_path, face_angle_deg, tag_ids, overwrite=False, height_inches=None):
    input_path, output_path = Path(input_path), Path(output_path)
    if input_path.resolve() == output_path.resolve():
        raise ValueError("Trial output must not replace its source map")
    result = tilt_map(json.loads(input_path.read_text()), face_angle_deg, tag_ids, height_inches)
    text = json.dumps(result, indent=2, allow_nan=False) + "\n"
    output_path.parent.mkdir(parents=True, exist_ok=True)
    with output_path.open("w" if overwrite else "x") as destination:
        destination.write(text)
    return result


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--input", type=Path, default=DEFAULT_INPUT)
    parser.add_argument("--output", type=Path, default=DEFAULT_OUTPUT)
    parser.add_argument("--face-angle-deg", type=float, default=30)
    parser.add_argument("--ids", type=int, nargs="+", default=DEFAULT_IDS)
    parser.add_argument("--tag-height-inches", type=float, default=DEFAULT_HEIGHT_INCHES)
    parser.add_argument("--overwrite", action="store_true")
    args = parser.parse_args()
    try:
        generate(args.input, args.output, args.face_angle_deg, args.ids, args.overwrite,
                 height_inches=args.tag_height_inches)
    except (OSError, ValueError) as error:
        parser.exit(2, f"No trial map generated: {error}\n")
    print(f"Wrote {args.output}: face angle {args.face_angle_deg:g} deg, height {args.tag_height_inches:g} in, IDs {list(args.ids)}")
    print("TRIAL: tag X/Y unchanged. Verify physical geometry and poses before navigation.")


if __name__ == "__main__":
    main()
