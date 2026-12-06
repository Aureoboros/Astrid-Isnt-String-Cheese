#!/usr/bin/env python3
"""Rotate the supplied BIOBUZZ source frame clockwise into +X-blue, +Y-away-from-audience."""

import argparse
import json
from pathlib import Path

from combine_fmaps import CONFIG, combine_maps, validate_tag

DEFAULT_INPUT = CONFIG / "BIOBUZZ_RaisedBlue_Measured44_TRIAL.fmap"
DEFAULT_OUTPUT = CONFIG / "BIOBUZZ_OfficialAxes_RaisedBlue.fmap"


def orient_map(source):
    """World-frame Rz(-90) acts on position AND orientation; never reflect a single axis.

    Source: +X audience, +Y blue. Output: +X blue, +Y away from audience.
    Local camera/motor/pod axes are unchanged. All tag heights and mutual distances survive.
    """
    result = combine_maps([source])
    for tag in result["fiducials"]:
        t = tag["transform"]
        # T_new = Rz(-90) * T_old: new row X = old Y; new row Y = -old X.
        tag["transform"] = t[4:8] + [-v for v in t[:4]] + t[8:]
        validate_tag(tag)
        x, y = tag["transform"][3], tag["transform"][7]
        tag_id = tag["id"]
        if 30 <= tag_id <= 37 and x >= 0 or 38 <= tag_id <= 45 and x <= 0:
            raise ValueError(f"Tag {tag_id}: source axes inconsistent with TU06 alliance hive sides")
        if tag_id in (*range(30, 34), *range(42, 46)) and y <= 0:
            raise ValueError(f"Tag {tag_id}: far-side cell must have +Y")
        if tag_id in (*range(34, 38), *range(38, 42)) and y >= 0:
            raise ValueError(f"Tag {tag_id}: audience-side cell must have -Y")
    return result


def generate(input_path, output_path, overwrite=False):
    source, output = Path(input_path), Path(output_path)
    if source.resolve() == output.resolve():
        raise ValueError("Do not replace the source frame")
    result = orient_map(json.loads(source.read_text()))
    contents = json.dumps(result, indent=2, allow_nan=False) + "\n"
    output.parent.mkdir(parents=True, exist_ok=True)
    with output.open("w" if overwrite else "x") as destination:
        destination.write(contents)
    return result


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--input", type=Path, default=DEFAULT_INPUT)
    parser.add_argument("--output", type=Path, default=DEFAULT_OUTPUT)
    parser.add_argument("--overwrite", action="store_true")
    args = parser.parse_args()
    try:
        data = generate(args.input, args.output, args.overwrite)
    except (ValueError, OSError) as error:
        parser.exit(2, f"No map generated: {error}\n")
    print(f"Wrote {args.output}: {len(data['fiducials'])} tags; +X blue, +Y away from audience")
    print("Upload this fmap to pipeline 0. Source measurements/hive-state assumptions are retained.")
