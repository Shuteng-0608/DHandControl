"""Exercise wrist, eye and video paths without a headset, network or serial port."""
from contextlib import redirect_stdout
import io
import json
from pathlib import Path
import sys
import tempfile
import unittest
from unittest.mock import Mock, patch

import mujoco
import numpy as np

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / "DHandControl/scripts"))
from mh6_hand_session import HandSessionRecorder
from mh6_mujoco import MuJoCoHand
from mh6_teleop_run import main
from visionpro_stream import VisionProHandFrame
from dhand_sim.avp_video import AvpVideo
from dhand_sim.tracking import rigid_pose
from dhand_sim.workbench import CAMERA


def pose(x=0., y=0., z=0., yaw=0.):
    c, s = np.cos(yaw), np.sin(yaw)
    return np.array([[c, -s, 0., x], [s, c, 0., y], [0., 0., 1., z], [0., 0., 0., 1.]])


def matrix(q):
    r = np.empty(9)
    mujoco.mju_quat2Mat(r, np.asarray(q))
    return r.reshape(3, 3)


class TestOperator(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        with np.load(ROOT / "recordings/grasp_01.npz", allow_pickle=False) as source:
            data = source["transforms"][source["phases"] == "teleop"][:10]
        cls.joints = np.linalg.inv(data[:, :1]) @ data

    def frame(self, i, wrist, head=None, timestamp=None):
        t = wrist @ self.joints[i % len(self.joints)]
        return VisionProHandFrame(t[:, :3, 3], t, i/30 if timestamp is None else timestamp,
                                  "right", head=head)

    def run_frames(self, frames, *options):
        with tempfile.TemporaryDirectory() as directory:
            npz = Path(directory) / "record.npz"
            log = Path(directory) / "sim.jsonl"
            recorder = HandSessionRecorder(npz, record_head=True)
            for frame in frames:
                recorder.record(frame, "teleop")
            recorder.save()
            with patch("mh6_teleop_run.HardwareSender", side_effect=AssertionError("hardware")), \
                    patch("mh6_teleop_run.VisionProHandStream", side_effect=AssertionError("live")), \
                    redirect_stdout(io.StringIO()) as out:
                status = main(["--mujoco", "--headless", "--replay", str(npz), "--debug-log", str(log),
                               *options])
            self.assertEqual(status, 0, out.getvalue()[-500:])
            summary = json.loads(out.getvalue().split("MuJoCo summary: ")[1])
            rows = [json.loads(line) for line in log.read_text().splitlines()]
            self.assertEqual(len(rows), len(frames))
            self.assertFalse(summary["hardware_enabled"])
            self.assertEqual(summary["bridge_rejected_frames"], 0)
            self.assertTrue(all(len(r["simulation"]["qpos_rad"]) == 21 for r in rows))
            return summary, rows

    def test_rigid_motion_gives_the_same_nine_commands(self):
        frames = [self.frame(i, pose(.3+.01*i, -.2+.004*i, 1.15+.003*i, .5+.08*i)) for i in range(8)]
        fixed, baseline = self.run_frames(frames)
        self.assertNotIn("wrist", fixed)
        for mode in ("position", "pose"):
            report, rows = self.run_frames(frames, "--follow-wrist", mode, "--wrist-scale", ".5")
            self.assertEqual(report["wrist"]["valid_frames"], 8)
            for i, (a, b) in enumerate(zip(baseline, rows)):
                self.assertEqual(a["control"]["positions"], b["control"]["positions"])
                s = b["simulation"]
                np.testing.assert_allclose(s["palm_base_m"], np.array([.005, .002, .0015])*i, atol=1e-10)
                np.testing.assert_allclose(s["qpos_rad"], a["simulation"]["qpos_rad"])
                expected = pose(yaw=.08*i if mode == "pose" else 0.)[:3, :3]
                np.testing.assert_allclose(matrix(s["palm_base_quat_wxyz"]), expected, atol=1e-10)

    def test_bad_pose_and_lost_tracking_hold_then_reanchor(self):
        bad = pose(99.)
        bad[0, 0] = -1.
        self.assertIsNone(rigid_pose(bad))
        self.assertIsNone(rigid_pose(np.zeros((4, 4))))
        frames = [self.frame(i, p, timestamp=t) for i, (p, t) in enumerate([
            (pose(), 0.), (pose(.03, yaw=.1), .05), (bad, .10),
            (pose(.71, yaw=1.), .45), (pose(.72, yaw=1.1), .5)])]
        for speed in (.5, 2.):
            report, rows = self.run_frames(frames, "--follow-wrist", "--replay-speed", str(speed))
            self.assertEqual(report["wrist"]["reanchors"], 1)
            self.assertEqual(report["wrist"]["invalid_frames"], 1)
            for item, x, angle in zip(rows, [0, .03, .03, .03, .04], [0., .1, .1, .1, .2]):
                s = item["simulation"]
                np.testing.assert_allclose(s["palm_base_m"], [x, 0., 0.], atol=1e-10)
                np.testing.assert_allclose(matrix(s["palm_base_quat_wxyz"]), pose(yaw=angle)[:3,:3], atol=1e-10)

    def test_first_person_aligns_gaze_once_and_handles_head_only_turns(self):
        h = np.pi/2
        frames = [self.frame(0, pose(), pose(yaw=h)),
                  self.frame(1, pose(y=.01), pose(yaw=h)),
                  self.frame(2, pose(y=.01), pose(y=.025, yaw=h+.2)),
                  self.frame(3, pose(y=.03), None),
                  self.frame(4, pose(y=.3), pose(y=.035, yaw=h+.3), timestamp=.6)]
        report, rows = self.run_frames(frames, "--first-person")
        self.assertEqual(report["view"], "tracked_head")
        self.assertEqual(report["wrist"]["head"]["valid_frames"], 4)
        self.assertEqual(report["wrist"]["reanchors"], 1)
        self.assertFalse(any(report["interaction"]["warnings"]))
        s = [r["simulation"] for r in rows]
        np.testing.assert_allclose([v["wrist_target_m"] for v in s],
                                   [[x, 0., 0.] for x in (0., .01, .01, .03, .03)], atol=1e-10)
        eye = np.array(s[0]["eye_position_m"])
        initial = matrix(s[0]["eye_quat_wxyz"])
        for v, x, yaw in zip(s, (0, 0, .025, .025, .035), (0., 0., .2, .2, .3)):
            np.testing.assert_allclose(v["eye_position_m"], eye+[x, 0., 0.], atol=1e-9)
            np.testing.assert_allclose(matrix(v["eye_quat_wxyz"]), pose(yaw=yaw)[:3, :3] @ initial, atol=1e-9)

    def test_eye_moves_without_hand_and_wrist_does_not_reset_camera(self):
        sim = MuJoCoHand(headless=True, first_person=True)
        eye = sim.tracking.head
        sim.tracking.update(self.frame(0, pose(), pose()), 0.)
        sim.tracking.head_only((.15, pose(.04, yaw=.5)))
        held = eye.quaternion.copy()
        sim.tracking.head_only((.14, pose(.99, yaw=.1)))
        np.testing.assert_array_equal(eye.quaternion, held)
        sim.tracking.update(self.frame(2, pose(.9), pose(.04, yaw=.5)), .5)
        np.testing.assert_allclose(eye.quaternion, held)
        np.testing.assert_allclose(sim.tracking.wrist.position, 0.)
        self.assertEqual(sim.model.nmocap, 2)
        self.assertGreaterEqual(sim.model.camera(CAMERA).id, 0)

    def test_old_recording_keeps_fixed_eye_and_free_cube(self):
        frames = [self.frame(i, pose(.001*i, 0., .002*i)) for i in range(24)]
        report, rows = self.run_frames(frames, "--first-person")
        self.assertEqual(report["view"], "fixed_first_person")
        self.assertFalse(any(report["interaction"]["warnings"]))
        start, end = (rows[i]["simulation"] for i in (0, -1))
        np.testing.assert_allclose(end["eye_position_m"], start["eye_position_m"])
        self.assertGreater(end["palm_base_m"][2], .034)
        np.testing.assert_allclose(start["object_position_m"][:2], end["object_position_m"][:2], atol=.001)
        self.assertGreater(start["object_position_m"][2], end["object_position_m"][2])

    def test_invalid_options_fail_before_connection(self):
        with patch("mh6_teleop_run.HardwareSender", side_effect=AssertionError("serial")), \
                patch("mh6_teleop_run.VisionProHandStream", side_effect=AssertionError("network")), \
                redirect_stdout(io.StringIO()):
            for args in (["--follow-wrist"], ["--avp-video"], ["--first-person"],
                         ["--mujoco", "--avp-video"], ["--mujoco", "--wrist-scale", "2"],
                         ["--mujoco", "--follow-wrist", "--wrist-scale", "nan"],
                         ["--mujoco", "--first-person", "--enable-hardware"],
                         ["--mujoco", "--avp-video", "--avp-ip", "unused", "--replay", "unused"]):
                self.assertEqual(main(args), 2)

    def test_default_workbench_picks_up_and_releases_the_cube_offline(self):
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory)/"demo.jsonl"
            with patch("mh6_teleop_run.HardwareSender", side_effect=AssertionError("serial")), \
                    patch("mh6_teleop_run.VisionProHandStream", side_effect=AssertionError("network")), \
                    redirect_stdout(io.StringIO()) as out:
                self.assertEqual(main(["--mujoco", "--first-person", "--headless",
                                       "--debug-log", str(path)]), 0)
            report = json.loads(out.getvalue().split("MuJoCo summary: ")[1])
            self.assertEqual(report["view"], "tracked_head")
            self.assertFalse(report["hardware_enabled"])
            self.assertFalse(any(report["interaction"]["warnings"]))
            self.assertTrue(report["interaction"]["object_on_landing_stand"])
            self.assertEqual(report["bridge_rejected_frames"], 0)
            rows = [json.loads(line)["simulation"] for line in path.read_text().splitlines()]
            self.assertFalse(rows[0]["object_on_landing_stand"])
            self.assertTrue(rows[-1]["object_on_landing_stand"])
            xyz = np.array([r["object_position_m"] for r in rows])
            self.assertGreater(xyz[:, 2].max() - xyz[0, 2], .04)
            self.assertGreater(xyz[0, 0] - xyz[-1, 0], .13)
            self.assertLess(np.ptp(xyz[-20:], axis=0).max(), .002)
            self.assertGreater(rows[-1]["hand_object_contact_samples"], 0)
            self.assertEqual(rows[-1]["hand_object_contact_samples"], rows[-20]["hand_object_contact_samples"])

    def test_video_callback_reads_immutable_snapshot_and_never_renders(self):
        sdk = Mock()
        sim = MuJoCoHand(headless=True, first_person=True)
        pixels = np.array([[[90, 45, 15], [1, 2, 3]]], dtype=np.uint8)
        with patch("mujoco.Renderer") as cls:
            renderer = cls.return_value
            renderer.render.return_value = pixels
            video = AvpVideo(sim.model)
            video.start(sdk, sim.data)
            sdk.configure_video.assert_called_once_with(device=None, size="960x540", fps=30, stereo=False)
            sdk.start_webrtc.assert_called_once_with(blocking=False)
            callback = sdk.register_frame_callback.call_args.args[0]
            original = callback(None)
            pixels[:] = 0
            np.testing.assert_array_equal(callback(None), [[[15, 45, 90], [3, 2, 1]]])
            renderer.render.assert_called_once()
            video.render(sim.data)
            self.assertTrue(np.all(callback(None) == 0))
            self.assertEqual(original[0, 0, 0], 15)
            self.assertTrue(original.flags.c_contiguous)
            video.close()
            renderer.close.assert_called_once()


if __name__ == "__main__":
    unittest.main()
