#!/usr/bin/env python3
"""Create a trial map for selected tag panels with optional measured center height."""

import argparse
import copy
import json
import math
from pathlib import Path

from combine_fmaps import CONFIG, combine_maps, validate_tag

DEFAULT_INPUT = CONFIG / "BIOBUZZ_HiveFlat_Combined.fmap"
DEFAULT_OUTPUT = CONFIG / "BIOBUZZ_BlueFace42_45_30deg_CORRECTED_TRIAL.fmap"
DEFAULT_IDS = (42, 43, 44, 45)
DEFAULT_HEIGHT_INCHES = 49.0


def tilt_map(source, face_angle_deg, tag_ids, height_inches=None):
    """Use Limelight's local +X printed-face normal, +Y lateral, +Z tag-up.

    Supplied hive-flat tags have vertical +/-Z face normals. Tilt their planes
    about field Y by the panel-to-floor angle, preserving the printed side and
    rotating the normal toward the original tag-up X direction. For tags 42-45
    the result faces -X/down, toward a camera below the raised panel.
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
        normal = (t[0], t[4], t[8])
        if abs(normal[0]) > 1e-6 or abs(normal[1]) > 1e-6 or abs(abs(normal[2])-1) > 1e-6:
            raise ValueError(f"Tag {tag['id']}: requires original vertical +/-Z face normal; do not tilt twice")
        if abs(abs(t[2])-1) > 1e-6 or abs(t[6]) > 1e-6 or abs(t[10]) > 1e-6:
            raise ValueError(f"Tag {tag['id']}: source tag-up axis must be horizontal +/-X")
        pitch = math.radians(face_angle_deg * (1 if t[2]*normal[2] > 0 else -1))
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


def anchor_panel(source, tag_ids, anchor_id, x_inches, y_inches):
    """Place a rigid panel from a measured tag center; retain source spacing."""
    if not all(math.isfinite(v) for v in (x_inches, y_inches)):
        raise ValueError("Anchor X/Y must be finite physical measurements")
    combine_maps([source])
    selected = set(tag_ids)
    known = {tag['id'] for tag in source['fiducials']}
    if not selected or not selected <= known or anchor_id not in selected:
        raise ValueError("Anchor and selected IDs must exist in the map")
    anchor = next(tag for tag in source['fiducials'] if tag['id'] == anchor_id)
    dx, dy = x_inches*.0254-anchor['transform'][3], y_inches*.0254-anchor['transform'][7]
    result = copy.deepcopy(source)
    for tag in result['fiducials']:
        if tag['id'] in selected:
            tag['transform'][3] += dx
            tag['transform'][7] += dy
            validate_tag(tag)
    return result


def generate(input_path, output_path, face_angle_deg, tag_ids, overwrite=False, height_inches=None, anchor=None):
    input_path, output_path = Path(input_path), Path(output_path)
    if input_path.resolve() == output_path.resolve():
        raise ValueError("Trial output must not replace its source map")
    result = tilt_map(json.loads(input_path.read_text()), face_angle_deg, tag_ids, height_inches)
    if anchor is not None:
        result = anchor_panel(result, tag_ids, *anchor)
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
    parser.add_argument("--anchor-id", type=int)
    parser.add_argument("--anchor-x-inches", type=float)
    parser.add_argument("--anchor-y-inches", type=float)
    parser.add_argument("--overwrite", action="store_true")
    args = parser.parse_args()
    anchor = (args.anchor_id, args.anchor_x_inches, args.anchor_y_inches)
    if any(v is not None for v in anchor) and not all(v is not None for v in anchor):
        parser.error("Supply all three anchor arguments together")
    try:
        generate(args.input, args.output, args.face_angle_deg, args.ids, args.overwrite,
                 height_inches=args.tag_height_inches, anchor=anchor if anchor[0] is not None else None)
    except (OSError, ValueError) as error:
        parser.exit(2, f"No trial map generated: {error}\n")
    print(f"Wrote {args.output}: face angle {args.face_angle_deg:g} deg, height {args.tag_height_inches:g} in, IDs {list(args.ids)}")
    print("TRIAL: unmeasured tag spacing/other faces remain source assumptions. Verify poses before navigation.")


if __name__ == "__main__":
    main()
