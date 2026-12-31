#!/usr/bin/env python3
"""Build an official-axis Red-raised trial from the physically observed panel IDs."""

import argparse
import copy
import json
import math
from pathlib import Path

from combine_fmaps import CONFIG, combine_maps, validate_tag

DEFAULT_RAISED_BLUE = CONFIG / "BIOBUZZ_OfficialAxes_RaisedBlue.fmap"
DEFAULT_FLAT = CONFIG / "BIOBUZZ_OfficialAxes_HiveFlat.fmap"
DEFAULT_OUTPUT = CONFIG / "BIOBUZZ_OfficialAxes_RaisedRed.fmap"

RED_RAISED_IDS = tuple(range(30, 34))
BLUE_RAISED_IDS = tuple(range(42, 46))
MEASURED_ROBOT_POSE = (-12.0, -48.0, 90.0)
# Latest map-independent Fiducial.t6t_rs translations: right, down, forward (meters).
MEASURED_T6T_RS = {
    30: (-0.22476240318905033, -1.3408976292095967, 0.8213774571274498),
    31: (-0.12656920996600168, -1.3201810910180751, 0.8049346338634035),
    32: (0.013424548391521088, -1.328483188526629, 0.818421013434634),
    33: (0.10878366883071883, -1.3301010425150914, 0.8240120549434932),
}


def rotate_field_180(transform):
    """Left-multiply a row-major rigid transform by Rz(180)."""
    return [-value for value in transform[:8]] + transform[8:]


def measured_panel_offset(raised_blue):
    """Mean X/Y correction from the known robot pose and robot-space tag translations."""
    blue = {tag["id"]: tag for tag in raised_blue["fiducials"]}
    heading = math.radians(MEASURED_ROBOT_POSE[2])
    cos, sin = math.cos(heading), math.sin(heading)
    offsets = []
    for red_id, blue_id in zip(RED_RAISED_IDS, BLUE_RAISED_IDS):
        right, _down, forward_raw = MEASURED_T6T_RS[red_id]
        forward, left = forward_raw / .0254, -right / .0254
        measured_x = MEASURED_ROBOT_POSE[0] + forward * cos - left * sin
        measured_y = MEASURED_ROBOT_POSE[1] + forward * sin + left * cos
        symmetric = rotate_field_180(blue[blue_id]["transform"])
        offsets.append((measured_x - symmetric[3] / .0254,
                        measured_y - symmetric[7] / .0254))
    return tuple(sum(pair[i] for pair in offsets) / len(offsets) for i in (0, 1))
def raised_red_map(raised_blue, flat_map):
    """Keep Blue flat and install the measured Red 30-33 opposite-corner panel."""
    combine_maps([raised_blue])
    result = combine_maps([flat_map])
    blue = {tag["id"]: tag for tag in raised_blue["fiducials"]}
    by_id = {tag["id"]: tag for tag in result["fiducials"]}
    if not set(BLUE_RAISED_IDS) <= set(blue) or not set(RED_RAISED_IDS) <= set(by_id):
        raise ValueError("Sources must contain raised Blue 42-45 and Red 30-33")
    dx, dy = measured_panel_offset(raised_blue)
    for red_id, blue_id in zip(RED_RAISED_IDS, BLUE_RAISED_IDS):
        replacement = copy.deepcopy(blue[blue_id])
        replacement["id"] = red_id
        replacement["transform"] = rotate_field_180(replacement["transform"])
        replacement["transform"][3] += dx * .0254
        replacement["transform"][7] += dy * .0254
        validate_tag(replacement)
        by_id[red_id].clear()
        by_id[red_id].update(replacement)
    return result


def generate(raised_blue_path=DEFAULT_RAISED_BLUE, flat_path=DEFAULT_FLAT,
             output_path=DEFAULT_OUTPUT, overwrite=False):
    raised_blue_path, flat_path, output_path = map(Path,
        (raised_blue_path, flat_path, output_path))
    if output_path.resolve() in (raised_blue_path.resolve(), flat_path.resolve()):
        raise ValueError("Output must not replace either source map")
    result = raised_red_map(json.loads(raised_blue_path.read_text()),
                            json.loads(flat_path.read_text()))
    output_path.parent.mkdir(parents=True, exist_ok=True)
    with output_path.open("w" if overwrite else "x") as destination:
        destination.write(json.dumps(result, indent=2, allow_nan=False) + "\n")
    return result


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--raised-blue", type=Path, default=DEFAULT_RAISED_BLUE)
    parser.add_argument("--flat", type=Path, default=DEFAULT_FLAT)
    parser.add_argument("--output", type=Path, default=DEFAULT_OUTPUT)
    parser.add_argument("--overwrite", action="store_true")
    args = parser.parse_args()
    try:
        data = generate(args.raised_blue, args.flat, args.output, args.overwrite)
    except (OSError, ValueError) as error:
        parser.exit(2, f"No map generated: {error}\n")
    print(f"Wrote {args.output}: {len(data['fiducials'])} tags")
    print("TRIAL: observed Red 30-33 use mirrored measured Blue 42-45 geometry; verify physically.")
