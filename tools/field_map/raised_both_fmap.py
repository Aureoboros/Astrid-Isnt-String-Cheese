#!/usr/bin/env python3
"""Build one official-axis map with both alliance starting hive panels raised."""

import argparse
import copy
import json
from pathlib import Path

from combine_fmaps import CONFIG, combine_maps
from raised_red_fmap import DEFAULT_FLAT, raised_red_map

DEFAULT_RAISED_BLUE = CONFIG / "BIOBUZZ_OfficialAxes_RaisedBlue.fmap"
DEFAULT_OUTPUT = CONFIG / "BIOBUZZ_OfficialAxes_RaisedBoth.fmap"


def raised_both_map(raised_blue, flat_map):
    """Retain raised Blue 42-45 and overlay the observed raised Red 30-33 panel."""
    result = combine_maps([raised_blue])
    red = raised_red_map(raised_blue, flat_map)
    red_by_id = {tag["id"]: tag for tag in red["fiducials"]}
    for tag in result["fiducials"]:
        if 30 <= tag["id"] <= 37:
            replacement = copy.deepcopy(red_by_id[tag["id"]])
            tag.clear()
            tag.update(replacement)
    return result


def generate(input_path=DEFAULT_RAISED_BLUE, output_path=DEFAULT_OUTPUT, overwrite=False,
             flat_path=DEFAULT_FLAT):
    input_path, output_path, flat_path = map(Path, (input_path, output_path, flat_path))
    if output_path.resolve() in (input_path.resolve(), flat_path.resolve()):
        raise ValueError("Output must not replace its source map")
    result = raised_both_map(json.loads(input_path.read_text()), json.loads(flat_path.read_text()))
    output_path.parent.mkdir(parents=True, exist_ok=True)
    with output_path.open("w" if overwrite else "x") as destination:
        destination.write(json.dumps(result, indent=2, allow_nan=False) + "\n")
    return result


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--input", type=Path, default=DEFAULT_RAISED_BLUE)
    parser.add_argument("--output", type=Path, default=DEFAULT_OUTPUT)
    parser.add_argument("--overwrite", action="store_true")
    args = parser.parse_args()
    try:
        data = generate(args.input, args.output, args.overwrite)
    except (OSError, ValueError) as error:
        parser.exit(2, f"No map generated: {error}\n")
    print(f"Wrote {args.output}: {len(data['fiducials'])} tags")
    print("TRIAL: Blue 42-45 and observed Red 30-33 are raised; verify physically.")
