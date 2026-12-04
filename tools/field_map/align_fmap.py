#!/usr/bin/env python3
"""Align a Limelight map to measured field coordinates using a fixed XY translation."""

import argparse
import copy
import json
import math
from pathlib import Path

from combine_fmaps import CONFIG, combine_maps, validate_tag

DEFAULT_INPUT = CONFIG / "BIOBUZZ_BlueFace42_45_30deg_TRIAL.fmap"
DEFAULT_OUTPUT = CONFIG / "BIOBUZZ_FieldAligned.fmap"
DEFAULT_X_OFFSET_INCHES = -15.4
DEFAULT_Y_OFFSET_INCHES = -11.5


def align_map(source, x_offset_inches, y_offset_inches):
    if not all(math.isfinite(v) for v in (x_offset_inches,y_offset_inches)):
        raise ValueError("Field offsets must be finite inches")
    combine_maps([source])
    result = copy.deepcopy(source)
    dx,dy = x_offset_inches*.0254,y_offset_inches*.0254
    for tag in result["fiducials"]:
        # T_field_aligned_tag = Translation(dx, dy, 0) * T_source_field_tag.
        # All tag centers move equally; heading, scale and relative geometry do not.
        tag["transform"][3] += dx
        tag["transform"][7] += dy
        validate_tag(tag)
    return result


def generate(input_path, output_path, x_offset_inches, y_offset_inches, overwrite=False):
    input_path, output_path = Path(input_path),Path(output_path)
    if input_path.resolve() == output_path.resolve():
        raise ValueError("Aligned output must not replace its source map")
    data = align_map(json.loads(input_path.read_text()),x_offset_inches,y_offset_inches)
    text = json.dumps(data,indent=2,allow_nan=False)+"\n"
    output_path.parent.mkdir(parents=True,exist_ok=True)
    with output_path.open("w" if overwrite else "x") as output:
        output.write(text)
    return data


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--input",type=Path,default=DEFAULT_INPUT)
    parser.add_argument("--output",type=Path,default=DEFAULT_OUTPUT)
    parser.add_argument("--x-offset-inches",type=float,default=DEFAULT_X_OFFSET_INCHES)
    parser.add_argument("--y-offset-inches",type=float,default=DEFAULT_Y_OFFSET_INCHES)
    parser.add_argument("--overwrite",action="store_true")
    args = parser.parse_args()
    try:
        generate(args.input,args.output,args.x_offset_inches,args.y_offset_inches,args.overwrite)
    except (OSError,ValueError) as error:
        parser.exit(2,f"No aligned map generated: {error}\n")
    print(f"Wrote {args.output}: shift X {args.x_offset_inches:g}, Y {args.y_offset_inches:g} inches")
    print("Upload this fmap; do not also apply these offsets in robot code. Verify other locations and tag faces.")


if __name__ == "__main__":
    main()
