import copy
import json
import math
import tempfile
import unittest
from pathlib import Path

from combine_fmaps import validate_tag
from raised_both_fmap import DEFAULT_OUTPUT, DEFAULT_RAISED_BLUE, generate, raised_both_map
from raised_red_fmap import DEFAULT_FLAT, measured_panel_offset


class RaisedBothMapTest(unittest.TestCase):
    def setUp(self):
        self.source = json.loads(DEFAULT_RAISED_BLUE.read_text())
        self.flat = json.loads(DEFAULT_FLAT.read_text())

    def test_both_opposite_corner_panels_have_same_angle_and_height(self):
        result = raised_both_map(self.source, self.flat)
        by_id = {tag["id"]: tag for tag in result["fiducials"]}
        for tag_id in (*range(30, 34), *range(42, 46)):
            transform = by_id[tag_id]["transform"]
            self.assertAlmostEqual(49, transform[11] / .0254)
            self.assertAlmostEqual(30, math.degrees(math.acos(-transform[8])))
            validate_tag(by_id[tag_id])
        for tag_id in (*range(34, 42),):
            self.assertAlmostEqual(42.3228346457, by_id[tag_id]["transform"][11] / .0254)

    def test_red_raised_centers_mirror_blue_raised_centers_across_x(self):
        result = raised_both_map(self.source, self.flat)
        by_id = {tag["id"]: tag for tag in result["fiducials"]}
        dx, dy = measured_panel_offset(self.source)
        for blue_id, red_id in zip(range(42, 46), range(30, 34)):
            blue, red = by_id[blue_id]["transform"], by_id[red_id]["transform"]
            self.assertAlmostEqual(-blue[3] + dx * .0254, red[3])
            self.assertAlmostEqual(-blue[7] + dy * .0254, red[7])
            self.assertAlmostEqual(blue[11], red[11])

    def test_generator_matches_committed_output_and_does_not_mutate_source(self):
        original = copy.deepcopy(self.source)
        self.assertEqual(raised_both_map(self.source, self.flat), json.loads(DEFAULT_OUTPUT.read_text()))
        self.assertEqual(original, self.source)
        with tempfile.TemporaryDirectory() as directory:
            output = Path(directory) / "both.fmap"
            generate(DEFAULT_RAISED_BLUE, output)
            with self.assertRaises(FileExistsError): generate(DEFAULT_RAISED_BLUE, output)
            with self.assertRaises(ValueError): generate(DEFAULT_RAISED_BLUE, DEFAULT_RAISED_BLUE, True)


if __name__ == "__main__":
    unittest.main()
