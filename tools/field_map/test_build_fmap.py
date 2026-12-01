import csv
import json
from pathlib import Path
import tempfile
import unittest

from build_fmap import build_map, generate


def measured(tag_id=42, **changes):
    # Synthetic test geometry; these are NOT measurements of the BIOBUZZ hive.
    row = dict(id=str(tag_id), x_inches="25", y_inches="-15", z_inches="50",
               roll_deg="0", pitch_deg="0", yaw_deg="90", size_inches="3.25", verified="true")
    row.update(changes)
    return row


class FieldMapTest(unittest.TestCase):
    def test_centered_translation_size_and_homogeneous_matrix_units(self):
        data = build_map([measured()])
        self.assertAlmostEqual(3.6576, data["fieldlength"])
        tag = data["fiducials"][0]
        self.assertEqual("apriltag3_36h11_classic", tag["family"])
        self.assertEqual("ftc", data["type"])
        self.assertEqual(1, tag["unique"])
        self.assertAlmostEqual(82.55, tag["size"])
        t = tag["transform"]
        self.assertEqual(16, len(t))
        for actual, expected in zip((t[3], t[7], t[11]), (.635, -.381, 1.27)):
            self.assertAlmostEqual(expected, actual)
        self.assertEqual([0, 0, 0, 1], t[12:])

    def test_facing_directions_are_field_axes_without_an_alliance_flip(self):
        for yaw, normal in [(0, (1,0,0)), (90, (0,1,0)), (180, (-1,0,0)), (270, (0,-1,0))]:
            t = build_map([measured(yaw_deg=str(yaw))])["fiducials"][0]["transform"]
            for actual, expected in zip((t[0], t[4], t[8]), normal):
                self.assertAlmostEqual(expected, actual)

    def test_combined_tilt_is_proper_orthonormal_rotation(self):
        t = build_map([measured(roll_deg="15", pitch_deg="-30", yaw_deg="270")])["fiducials"][0]["transform"]
        r = [t[i:i+3] for i in (0,4,8)]
        for i in range(3):
            for j in range(3):
                self.assertAlmostEqual(1 if i==j else 0, sum(r[i][k]*r[j][k] for k in range(3)))
        det = (r[0][0]*(r[1][1]*r[2][2]-r[1][2]*r[2][1])
               - r[0][1]*(r[1][0]*r[2][2]-r[1][2]*r[2][0])
               + r[0][2]*(r[1][0]*r[2][1]-r[1][1]*r[2][0]))
        self.assertAlmostEqual(1, det)

    def test_rejects_unknown_unverified_and_invalid_physical_measurements(self):
        for changes in (dict(verified="false"), dict(x_inches=""), dict(y_inches="NaN"),
                        dict(z_inches="-1"), dict(x_inches="73"), dict(yaw_deg="inf"),
                        dict(size_inches="0"), dict(id="587"), dict(id="42.5")):
            with self.subTest(changes=changes), self.assertRaises(ValueError):
                build_map([measured(**changes)])

    def test_rejects_duplicate_ids_and_empty_input(self):
        with self.assertRaises(ValueError): build_map([measured(), measured()])
        with self.assertRaises(ValueError): build_map([])

    def test_invalid_input_does_not_replace_existing_map(self):
        with tempfile.TemporaryDirectory() as directory:
            source, output = Path(directory)/"input.csv", Path(directory)/"out.fmap"
            row = measured(x_inches="")
            with source.open("w", newline="") as f:
                writer = csv.DictWriter(f, fieldnames=row.keys())
                writer.writeheader(); writer.writerow(row)
            output.write_text("existing map")
            with self.assertRaises(ValueError): generate(source, output, overwrite=True)
            self.assertEqual("existing map", output.read_text())

    def test_generates_roundtrippable_json_and_preserves_existing_output_by_default(self):
        with tempfile.TemporaryDirectory() as directory:
            source, output = Path(directory)/"input.csv", Path(directory)/"out.fmap"
            rows = [measured(45), measured(42)]
            with source.open("w", newline="") as f:
                writer = csv.DictWriter(f, fieldnames=rows[0].keys())
                writer.writeheader(); writer.writerows(rows)
            generated = generate(source, output)
            self.assertEqual(generated, json.loads(output.read_text()))
            self.assertEqual([42,45], [t["id"] for t in generated["fiducials"]])
            with self.assertRaises(FileExistsError): generate(source, output)


if __name__ == "__main__":
    unittest.main()
