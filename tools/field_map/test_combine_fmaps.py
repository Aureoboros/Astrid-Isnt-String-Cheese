import copy
import json
from pathlib import Path
import unittest

from combine_fmaps import CONFIG, DEFAULT_INPUTS, combine_maps


class SuppliedMapTest(unittest.TestCase):
    def setUp(self):
        self.maps = [json.loads(p.read_text()) for p in DEFAULT_INPUTS]

    def test_supplied_maps_combine_all_sixteen_ids_preserving_every_pose(self):
        data = combine_maps(self.maps)
        self.assertEqual(list(range(30, 46)), [t["id"] for t in data["fiducials"]])
        self.assertAlmostEqual(3.6576, data["fieldlength"])
        self.assertAlmostEqual(3.6576, data["fieldwidth"])
        originals = {t["id"]: t for m in self.maps for t in m["fiducials"]}
        for tag in data["fiducials"]:
            self.assertEqual(originals[tag["id"]], tag)
        # Combining must not edit the archived original metadata either.
        for m in self.maps:
            self.assertEqual(17.5482504, m["fieldlength"])
            self.assertEqual(8.0519016, m["fieldwidth"])

    def test_generated_artifact_matches_sources(self):
        artifact = json.loads((CONFIG / "BIOBUZZ_HiveFlat_Combined.fmap").read_text())
        self.assertEqual(combine_maps(self.maps), artifact)

    def test_duplicate_ids_cannot_mix_two_hive_states(self):
        with self.assertRaises(ValueError):
            combine_maps([self.maps[0], self.maps[0]])

    def test_rejects_bad_geometry(self):
        for index, value in ((0, 2), (3, float('nan')), (7, 10), (11, -1), (15, 0)):
            invalid = copy.deepcopy(self.maps)
            invalid[0]["fiducials"][0]["transform"][index] = value
            with self.subTest(index=index), self.assertRaises(ValueError):
                combine_maps(invalid)
        invalid = copy.deepcopy(self.maps)
        # A reflection is orthonormal, but is not a physical rotation.
        t = invalid[0]["fiducials"][0]["transform"]
        for index in (0, 4, 8):
            t[index] = -t[index]
        with self.assertRaises(ValueError):
            combine_maps(invalid)


if __name__ == "__main__":
    unittest.main()
