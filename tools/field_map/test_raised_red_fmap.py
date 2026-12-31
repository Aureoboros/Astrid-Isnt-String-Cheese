import json
import math
import tempfile
import unittest
from pathlib import Path

from combine_fmaps import validate_tag
from raised_red_fmap import (DEFAULT_FLAT, DEFAULT_OUTPUT, DEFAULT_RAISED_BLUE,
                             MEASURED_ROBOT_POSE, MEASURED_T6T_RS, generate,
                             measured_panel_offset, raised_red_map)


class RaisedRedMapTest(unittest.TestCase):
    def setUp(self):
        self.blue = json.loads(DEFAULT_RAISED_BLUE.read_text())
        self.flat = json.loads(DEFAULT_FLAT.read_text())

    def test_observed_red_30_33_are_raised_with_proper_transforms(self):
        result = raised_red_map(self.blue, self.flat)
        by_id = {tag["id"]: tag for tag in result["fiducials"]}
        for red_id in range(30, 34):
            transform = by_id[red_id]["transform"]
            self.assertAlmostEqual(49, transform[11] / .0254)
            self.assertAlmostEqual(30, math.degrees(math.acos(-transform[8])))
            validate_tag(by_id[red_id])

    def test_other_panels_stay_flat_and_measured_anchor_is_x_mirrored(self):
        result = raised_red_map(self.blue, self.flat)
        by_id = {tag["id"]: tag for tag in result["fiducials"]}
        flat = {tag["id"]: tag for tag in self.flat["fiducials"]}
        for tag_id in range(38, 46):
            self.assertEqual(flat[tag_id], by_id[tag_id])
        for tag_id in range(34, 38):
            self.assertEqual(flat[tag_id], by_id[tag_id])
        dx, dy = measured_panel_offset(self.blue)
        red32 = by_id[32]["transform"]
        self.assertAlmostEqual(-10 + dx, red32[3] / .0254)
        self.assertAlmostEqual(-14 + dy, red32[7] / .0254)
        self.assertAlmostEqual(49, red32[11] / .0254)

    def test_measured_panel_reconstructs_known_robot_pose_on_average(self):
        result = raised_red_map(self.blue, self.flat)
        by_id = {tag["id"]: tag for tag in result["fiducials"]}
        heading = math.radians(MEASURED_ROBOT_POSE[2])
        estimates = []
        for tag_id, (right, _down, forward_raw) in MEASURED_T6T_RS.items():
            tag = by_id[tag_id]["transform"]
            forward, left = forward_raw / .0254, -right / .0254
            estimates.append((tag[3] / .0254 - (forward * math.cos(heading) - left * math.sin(heading)),
                              tag[7] / .0254 - (forward * math.sin(heading) + left * math.cos(heading))))
        self.assertAlmostEqual(MEASURED_ROBOT_POSE[0], sum(p[0] for p in estimates) / len(estimates))
        self.assertAlmostEqual(MEASURED_ROBOT_POSE[1], sum(p[1] for p in estimates) / len(estimates))

    def test_committed_output_matches_generator_without_mutating_sources(self):
        self.assertEqual(raised_red_map(self.blue, self.flat), json.loads(DEFAULT_OUTPUT.read_text()))

    def test_generation_refuses_to_replace_sources_or_existing_output(self):
        with tempfile.TemporaryDirectory() as directory:
            output = Path(directory) / "red.fmap"
            generate(DEFAULT_RAISED_BLUE, DEFAULT_FLAT, output)
            with self.assertRaises(FileExistsError):
                generate(DEFAULT_RAISED_BLUE, DEFAULT_FLAT, output)
            with self.assertRaises(ValueError):
                generate(DEFAULT_RAISED_BLUE, DEFAULT_FLAT, DEFAULT_FLAT, overwrite=True)


if __name__ == "__main__":
    unittest.main()
