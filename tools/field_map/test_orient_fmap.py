import copy
import json
import math
import tempfile
import unittest
from pathlib import Path

from combine_fmaps import CONFIG, validate_tag
from orient_fmap import DEFAULT_INPUT, DEFAULT_OUTPUT, generate, orient_map


class OfficialAxesMapTest(unittest.TestCase):
    def setUp(self):
        self.source = json.loads(DEFAULT_INPUT.read_text())

    def test_alliance_and_cell_quadrants_match_manual_figure_9_17(self):
        tags = orient_map(self.source)["fiducials"]
        for tag in tags:
            x, y = tag["transform"][3], tag["transform"][7]
            self.assertEqual(tag["id"] >= 38, x > 0)
            self.assertEqual(tag["id"] in (*range(30, 34), *range(42, 46)), y > 0)

    def test_rotation_preserves_distances_heights_size_and_proper_orientation(self):
        original = copy.deepcopy(self.source)
        result = orient_map(self.source)
        for before, after in zip(self.source["fiducials"], result["fiducials"]):
            t, r = before["transform"], after["transform"]
            self.assertAlmostEqual(t[7], r[3])
            self.assertAlmostEqual(-t[3], r[7])
            self.assertEqual(t[11], r[11])
            self.assertEqual(before["size"], after["size"])
            validate_tag(after)
            # Apply the inverse to all basis columns, not just tag positions.
            recovered = [-v for v in r[4:8]] + r[:4] + r[8:]
            for a, b in zip(t, recovered): self.assertAlmostEqual(a, b)
        for a, b in zip(result["fiducials"], result["fiducials"][1:]):
            ai, bi = [t for t in self.source["fiducials"] if t["id"] in (a["id"], b["id"])]
            def distance(x, y):
                return math.sqrt(sum((x["transform"][i]-y["transform"][i])**2 for i in (3, 7, 11)))
            self.assertAlmostEqual(distance(a, b), distance(ai, bi))
        self.assertEqual(original, self.source)

    def test_measured_blue44_moves_to_positive_x_and_raised_face_points_far_side(self):
        tag = next(t for t in orient_map(self.source)["fiducials"] if t["id"] == 44)
        t = tag["transform"]
        self.assertAlmostEqual(10, t[3]/.0254)
        self.assertAlmostEqual(14, t[7]/.0254)
        self.assertAlmostEqual(49, t[11]/.0254)
        self.assertAlmostEqual(0, t[0])
        self.assertAlmostEqual(.5, t[4])
        self.assertAlmostEqual(-math.sqrt(3)/2, t[8])

    def test_committed_outputs_match_generator_and_double_rotation_is_rejected(self):
        self.assertEqual(orient_map(self.source), json.loads(DEFAULT_OUTPUT.read_text()))
        source = json.loads((CONFIG / "BIOBUZZ_HiveFlat_Combined.fmap").read_text())
        self.assertEqual(orient_map(source), json.loads((CONFIG / "BIOBUZZ_OfficialAxes_HiveFlat.fmap").read_text()))
        with self.assertRaises(ValueError): orient_map(orient_map(self.source))

    def test_invalid_inputs_cannot_overwrite_source_or_existing_output(self):
        with tempfile.TemporaryDirectory() as directory:
            source, output = Path(directory)/"source.fmap", Path(directory)/"out.fmap"
            source.write_text(json.dumps(self.source))
            with self.assertRaises(ValueError): generate(source, source, True)
            generate(source, output)
            before = output.read_bytes()
            with self.assertRaises(FileExistsError): generate(source, output)
            source.write_text(json.dumps(orient_map(self.source)))
            with self.assertRaises(ValueError): generate(source, output, True)
            self.assertEqual(before, output.read_bytes())
