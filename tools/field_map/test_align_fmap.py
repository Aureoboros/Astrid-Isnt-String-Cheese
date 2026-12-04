import copy
import json
from pathlib import Path
import tempfile
import unittest

from align_fmap import DEFAULT_INPUT, DEFAULT_OUTPUT, align_map, generate


class AlignedMapTest(unittest.TestCase):
    def setUp(self):
        self.source=json.loads(DEFAULT_INPUT.read_text())

    def test_translation_sign_matches_both_measured_robot_locations(self):
        # Second row is the user's confirmation of the 12-inch +X translation check.
        for raw,actual in [((-26.6,22.5),(-42,11)),((-14.6,22.5),(-30,11))]:
            self.assertAlmostEqual(actual[0],raw[0]-15.4)
            self.assertAlmostEqual(actual[1],raw[1]-11.5)
        # Verify the same translation composes with a tag's arbitrary local point.
        result=align_map(self.source,-15.4,-11.5)
        for before,after in zip(self.source["fiducials"],result["fiducials"]):
            b,a=before["transform"],after["transform"]
            local=(.1,-.2,.3,1)
            original=[sum(b[4*i+j]*local[j] for j in range(4)) for i in range(3)]
            aligned=[sum(a[4*i+j]*local[j] for j in range(4)) for i in range(3)]
            self.assertAlmostEqual(original[0]-.39116,aligned[0])
            self.assertAlmostEqual(original[1]-.2921,aligned[1])
            self.assertEqual(original[2],aligned[2])

    def test_only_xy_changes_for_all_tags_and_source_is_preserved(self):
        snapshot=copy.deepcopy(self.source)
        result=align_map(self.source,-15.4,-11.5)
        self.assertEqual(list(range(30,46)),[t['id'] for t in result['fiducials']])
        for before,after in zip(self.source['fiducials'],result['fiducials']):
            expected=copy.deepcopy(before)
            self.assertAlmostEqual(before['transform'][3]-.39116,after['transform'][3])
            self.assertAlmostEqual(before['transform'][7]-.2921,after['transform'][7])
            expected['transform'][3]=after['transform'][3]
            expected['transform'][7]=after['transform'][7]
            self.assertEqual(expected,after)
        self.assertEqual(snapshot,self.source)
        for key in self.source:
            if key!='fiducials': self.assertEqual(self.source[key],result[key])

    def test_invalid_offsets_and_out_of_field_geometry_are_rejected(self):
        for offsets in ((float('nan'),0),(0,float('inf')),(144,0),(0,-144)):
            with self.subTest(offsets=offsets),self.assertRaises(ValueError):
                align_map(self.source,*offsets)

    def test_artifact_matches_generation(self):
        self.assertEqual(align_map(self.source,-15.4,-11.5),json.loads(DEFAULT_OUTPUT.read_text()))

    def test_failed_generation_and_same_file_cannot_replace_maps(self):
        with tempfile.TemporaryDirectory() as directory:
            source=Path(directory)/'source.fmap'
            output=Path(directory)/'aligned.fmap'
            source.write_text(json.dumps(self.source))
            original=source.read_bytes()
            with self.assertRaises(ValueError):generate(source,source,-15.4,-11.5,overwrite=True)
            generate(source,output,-15.4,-11.5)
            produced=output.read_bytes()
            with self.assertRaises(ValueError):generate(source,output,144,0,overwrite=True)
            with self.assertRaises(FileExistsError):generate(source,output,-15.4,-11.5)
            self.assertEqual(original,source.read_bytes())
            self.assertEqual(produced,output.read_bytes())


if __name__=='__main__':
    unittest.main()
