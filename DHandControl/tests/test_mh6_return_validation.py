"""Check human calibration before it is used with any output backend."""
import sys
from pathlib import Path
import unittest

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "scripts"))
from mh6_mapping import FINGER_NAMES, LONG_FINGERS, MappingCalibration, MH6HandMapper
from mh6_guided_calibration import apply_stage, NeutralVerificationError, verify_neutral
from test_visionpro_session import make_frame


class CalibrationReturnTest(unittest.TestCase):
    def setUp(self):
        self.neutral = make_frame(0, 0).points
        self.mapper = MH6HandMapper()
        apply_stage(self.mapper, "neutral", [[self.neutral]*8])

    def test_residual_single_finger_not_hidden_by_palm_mix(self):
        pose = self.neutral.copy()
        pose[5:10] = make_frame(0, .5).points[5:10]
        raw = self.mapper.step(pose)
        self.assertAlmostEqual(raw["low_dim"]["u_index"], .5)
        self.assertLess(raw["palm_command"]["vertical"], .15)
        with self.assertRaises(NeutralVerificationError) as caught:
            verify_neutral(self.mapper, [pose]*8)
        report = caught.exception.diagnostics
        self.assertIn("index", report["failed_components"])
        self.assertAlmostEqual(report["finger_return_errors"]["index"], .5)

    def test_reverse_curl_not_hidden_by_zero_outward_span(self):
        c = self.mapper.calibration
        c.curl_open["ring"] = c.curl_outward["ring"] = .6
        self.assertEqual(self.mapper.step(self.neutral)["low_dim"]["u_ring"], 0.)
        with self.assertRaises(NeutralVerificationError) as caught:
            verify_neutral(self.mapper, [self.neutral]*8)
        self.assertIn("ring", caught.exception.diagnostics["failed_components"])

    def test_reverse_thumb_rotation_fails_even_when_r_is_zero(self):
        c = self.mapper.calibration
        c.thumb_rotation_open = c.thumb_rotation_outward = .6
        self.assertEqual(self.mapper.step(self.neutral)["palm_command"]["thumb_rotation_command"], 0.)
        with self.assertRaises(NeutralVerificationError) as caught:
            verify_neutral(self.mapper, [self.neutral]*8)
        self.assertIn("thumb_rotation", caught.exception.diagnostics["failed_components"])

    def test_natural_pose_reports_all_fingers_without_changing_calibration(self):
        before = self.mapper.calibration.to_dict()
        report = verify_neutral(self.mapper, [self.neutral]*8)
        self.assertTrue(report["passed"])
        self.assertEqual(report["failed_components"], [])
        self.assertEqual(report["finger_return_errors"], dict.fromkeys(FINGER_NAMES, 0.))
        self.assertEqual(self.mapper.calibration.to_dict(), before)

    def test_every_inward_curl_must_have_span(self):
        for finger in FINGER_NAMES:
            for span in (0., .04):
                data = MappingCalibration().to_dict()
                data["mapping"]["curl_closed"][finger] = span
                with self.subTest(finger=finger, span=span), self.assertRaisesRegex(ValueError, finger):
                    MappingCalibration.from_dict(data)

    def test_opposition_requires_measurable_distance(self):
        for finger in LONG_FINGERS:
            data = MappingCalibration().to_dict()
            m = data["mapping"]
            m["opposition_closed_dist"][finger] = m["opposition_open_dist"][finger] - .001
            with self.subTest(finger=finger), self.assertRaisesRegex(ValueError, finger):
                MappingCalibration.from_dict(data)

    def test_rotation_span_checked_on_load(self):
        data = MappingCalibration().to_dict()
        data["mapping"]["thumb_rotation_closed"] = .01
        with self.assertRaisesRegex(ValueError, "rotation"):
            MappingCalibration.from_dict(data)

    def test_m4_span_checked_in_radians_for_both_directions(self):
        for sign in (-1, 1):
            c = MappingCalibration(thumb_abduction_neutral_deg=10,
                                   thumb_abduction_endpoint_deg=10 + sign*float(np.degrees(.07)))
            data = c.to_dict()
            self.assertTrue(MappingCalibration.from_dict(data).has_thumb_abduction_calibration)
            data["mapping"]["thumb_abduction_endpoint_deg"] = 10 + sign
            with self.assertRaisesRegex(ValueError, "M4"):
                MappingCalibration.from_dict(data)


if __name__ == "__main__":
    unittest.main()
