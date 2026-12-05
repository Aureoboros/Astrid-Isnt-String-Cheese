import copy
import json
import math
from pathlib import Path
import tempfile
import unittest

from combine_fmaps import validate_tag
from tilt_fmap import DEFAULT_INPUT, DEFAULT_OUTPUT, DEFAULT_IDS, DEFAULT_HEIGHT_INCHES, generate, tilt_map, anchor_panel


class TiltedMapTest(unittest.TestCase):
    def setUp(self):
        self.source = json.loads(DEFAULT_INPUT.read_text())

    def test_both_sides_use_local_x_normal_at_panel_angle_preserving_centers_and_handedness(self):
        result = tilt_map(self.source,30,range(30,46))
        for tag, original in zip(result["fiducials"],self.source["fiducials"]):
            t, before = tag["transform"], original["transform"]
            # A plane 30deg to the floor has a unit normal 30deg from vertical.
            self.assertAlmostEqual(30,math.degrees(math.acos(-t[8])))
            self.assertAlmostEqual(.5,abs(t[0]))
            self.assertEqual(0,t[4])
            self.assertEqual(before[2]>0,t[0]>0)
            for index in (3,7,11,12,13,14,15):
                self.assertEqual(before[index],t[index])
            validate_tag(tag) # Orthonormal and proper, not a reflection.

    def test_only_selected_panel_is_changed_and_source_is_not_modified(self):
        original = copy.deepcopy(self.source)
        result = tilt_map(self.source,30,DEFAULT_IDS)
        for before,after in zip(self.source["fiducials"],result["fiducials"]):
            if before["id"] not in DEFAULT_IDS:
                self.assertEqual(before,after)
            else:
                self.assertNotEqual(before["transform"],after["transform"])
                self.assertEqual(before["size"],after["size"])
                self.assertEqual(before["family"],after["family"])
        self.assertEqual(original,self.source)
        self.assertEqual(self.source["fieldlength"],result["fieldlength"])

    def test_horizontal_and_vertical_panel_endpoints(self):
        for angle,expected in ((0,1),(90,0)):
            tag=tilt_map(self.source,angle,[45])["fiducials"][15]
            self.assertAlmostEqual(expected,-tag["transform"][8])

    def test_rejects_invalid_angle_missing_id_and_double_tilting(self):
        for angle in (-1,91,float('nan'),float('inf')):
            with self.assertRaises(ValueError): tilt_map(self.source,angle,[45])
        for ids in ([],[100]):
            with self.assertRaises(ValueError): tilt_map(self.source,30,ids)
        tilted=tilt_map(self.source,30,[45])
        with self.assertRaises(ValueError): tilt_map(tilted,30,[45])

    def test_trial_artifact_matches_generator(self):
        self.assertEqual(tilt_map(self.source,30,DEFAULT_IDS,DEFAULT_HEIGHT_INCHES),
                         json.loads(DEFAULT_OUTPUT.read_text()))

    def test_measured_49_inch_height_changes_only_selected_tag_z(self):
        result = tilt_map(self.source,30,DEFAULT_IDS,49)
        for before,after in zip(self.source["fiducials"],result["fiducials"]):
            if after["id"] not in DEFAULT_IDS:
                self.assertEqual(before,after)
                continue
            self.assertAlmostEqual(1.2446,after["transform"][11])
            self.assertEqual(before["transform"][3],after["transform"][3])
            self.assertEqual(before["transform"][7],after["transform"][7])
            self.assertAlmostEqual(30,math.degrees(math.acos(-after["transform"][8])))
            validate_tag(after)

    def test_invalid_measured_heights_are_rejected(self):
        for height in (-1,float('nan'),float('inf')):
            with self.subTest(height=height),self.assertRaises(ValueError):
                tilt_map(self.source,30,DEFAULT_IDS,height)

    def test_measured_anchor_sets_tag44_without_shifting_other_panels(self):
        tilted = tilt_map(self.source,30,DEFAULT_IDS,49)
        result = anchor_panel(tilted,DEFAULT_IDS,44,-14,10)
        for before,after in zip(tilted['fiducials'],result['fiducials']):
            if after['id'] not in DEFAULT_IDS:
                self.assertEqual(before,after)
        anchor = next(t for t in result['fiducials'] if t['id']==44)['transform']
        self.assertAlmostEqual(-14,anchor[3]/.0254)
        self.assertAlmostEqual(10,anchor[7]/.0254)
        self.assertAlmostEqual(49,anchor[11]/.0254)
        self.assertAlmostEqual(-.5,anchor[0])
        self.assertAlmostEqual(-math.sqrt(3)/2,anchor[8])
        a43 = next(t for t in result['fiducials'] if t['id']==43)['transform']
        self.assertAlmostEqual(.14,a43[7]-anchor[7])
        self.assertEqual(-.32,self.source['fiducials'][14]['transform'][3])

    def test_anchor_rejects_unmapped_nonfinite_and_outside_field_measurements(self):
        for ids,aid,x,y in [(DEFAULT_IDS,30,-14,15),(DEFAULT_IDS,44,float('nan'),15),
                            (DEFAULT_IDS,44,100,15),([99],99,0,0)]:
            with self.assertRaises(ValueError): anchor_panel(self.source,ids,aid,x,y)

    def test_measured_artifact_matches_corrected_geometry_and_anchor(self):
        expected=anchor_panel(tilt_map(self.source,30,DEFAULT_IDS,49),DEFAULT_IDS,44,-14,10)
        self.assertEqual(expected,json.loads((DEFAULT_OUTPUT.parent/'BIOBUZZ_RaisedBlue_Measured44_TRIAL.fmap').read_text()))


    def test_saved_tag44_frame_reproduces_old_pose_with_local_x_normal_convention(self):
        # Limelight tag-space [right,down,forward] -> fmap [-forward,right,-down].
        local=(1.3585253415275602,-.14378049059899511,-.5722465504947412)
        old=json.loads((DEFAULT_OUTPUT.parent/'BIOBUZZ_FieldAligned.fmap').read_text())
        t=next(tag for tag in old['fiducials'] if tag['id']==44)['transform']
        actual=[sum(t[4*i+j]*local[j] for j in range(3))+t[4*i+3] for i in range(3)]
        expected=(-1.6015540169911717,.10518229308343394,.06975737466336684)
        for a,e in zip(actual,expected): self.assertAlmostEqual(e,a,delta=2e-6)

    def test_saved_single_tag_frame_is_not_claimed_valid_after_map_geometry_correction(self):
        # The same captured orientation remains incompatible with a robot on the floor.
        candidate=anchor_panel(tilt_map(self.source,30,DEFAULT_IDS,49),DEFAULT_IDS,44,-14,10)
        t=next(tag for tag in candidate['fiducials'] if tag['id']==44)['transform']
        local=(1.3585253415275602,-.14378049059899511,-.5722465504947412)
        height=sum(t[8+j]*local[j] for j in range(3))+t[11]
        self.assertLess(height,-6*.0254) # Existing A-reset height validation must reject.


    def test_generation_preserves_sources_and_output_on_invalid_data(self):
        with tempfile.TemporaryDirectory() as directory:
            source=Path(directory)/'source.json'
            output=Path(directory)/'trial.json'
            source.write_text(json.dumps(self.source))
            source_bytes=source.read_bytes()
            with self.assertRaises(ValueError): generate(source,source,30,[45],overwrite=True)
            result=generate(source,output,30,[45])
            self.assertEqual(result,json.loads(output.read_text()))
            output_bytes=output.read_bytes()
            with self.assertRaises(ValueError): generate(source,output,100,[45],overwrite=True)
            with self.assertRaises(ValueError):
                generate(source,output,30,[45],overwrite=True,height_inches=float('nan'))
            with self.assertRaises(FileExistsError): generate(source,output,30,[45])
            self.assertEqual(output_bytes,output.read_bytes())
            self.assertEqual(source_bytes,source.read_bytes())


if __name__ == "__main__":
    unittest.main()
