"""Exercise the 2.51 publication contract without AVP or any motor device."""
from contextlib import redirect_stdout
import io
import json
from pathlib import Path
import sys
import tempfile
from types import SimpleNamespace
import unittest
from unittest.mock import patch

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "scripts"))
from mh6_guided_calibration import capture_window
from mh6_hand_session import HandSessionRecorder
from mh6_teleop_run import main
from visionpro_stream import VisionProHandStream
from test_visionpro_session import FakeClock, make_frame


class FakeSDK:
    def __init__(self, ip, origin, record):
        self.latest = None
        self.options = (ip, origin, record)
        self.closed = False

    def publish(self, points):
        self.latest = {"right": points, "left": points}

    def get_latest(self):
        if self.latest is None:
            return None
        return SimpleNamespace(raw=self.latest, **self.latest)

    def cleanup(self):
        self.closed = True


class SourceFramesTest(unittest.TestCase):
    def setUp(self):
        self.clock = FakeClock()
        self.data = make_frame(0).transforms
        self.stream = VisionProHandStream("offline-test")
        clock = patch("visionpro_stream.time.monotonic", side_effect=self.clock.monotonic)
        clock.start()
        self.addCleanup(clock.stop)
        with patch.dict(sys.modules, avp_stream=SimpleNamespace(VisionProStreamer=FakeSDK)):
            self.stream.start()
        self.sdk = self.stream.streamer
        self.addCleanup(self.stream.stop)

    def test_disabled_recording_and_cleanup(self):
        self.assertEqual(self.sdk.options, ("offline-test", "avp", False))
        self.stream.stop()
        self.assertTrue(self.sdk.closed)
        self.assertIsNone(self.stream.get_latest_frame())

    def test_head_pose_uses_same_publication_and_no_stale_fallback(self):
        h = np.eye(4)
        h[2, 3] = 1.4
        self.sdk.latest = {"right": self.data, "head": h}
        frame = self.stream.get_latest_frame()
        self.assertEqual(self.stream.latest_head[0], frame.timestamp)
        h[:] = 0.
        self.assertAlmostEqual(frame.head[2, 3], 1.4)
        self.sdk.latest = {"right": self.data, "head": h}
        self.assertIsNone(self.stream.get_latest_frame().head)
        self.assertIsNone(self.stream.latest_head)
        self.sdk.latest = {"right": np.zeros_like(self.data), "head": np.eye(4)}
        self.assertIsNone(self.stream.get_latest_frame())
        np.testing.assert_array_equal(self.stream.latest_head[1], np.eye(4))
        self.sdk.publish(self.data)
        self.assertIsNone(self.stream.get_latest_frame().head)

    def test_timestamp_is_receipt_not_read_time(self):
        self.sdk.publish(self.data)
        self.clock.sleep(.12)
        frame = self.stream.get_latest_frame()
        self.assertEqual(frame.timestamp, 100.)
        self.assertEqual(frame.sequence, 1)

    def test_one_read_per_publication_across_accessors(self):
        self.sdk.publish(self.data)
        self.assertIsNotNone(self.stream.get_latest_points())
        self.assertIsNone(self.stream.get_latest_transforms())
        self.assertIsNone(self.stream.get_latest_frame())

    def test_stationary_new_packets_are_valid(self):
        self.sdk.publish(self.data)
        a = self.stream.get_latest_frame()
        self.clock.sleep(.01)
        self.sdk.publish(self.data.copy())
        b = self.stream.get_latest_frame()
        np.testing.assert_array_equal(a.points, b.points)
        self.assertEqual(b.sequence, a.sequence + 1)
        self.assertGreater(b.timestamp, a.timestamp)

    def test_timeout_and_recovery(self):
        self.sdk.publish(self.data)
        self.clock.sleep(.25)
        self.assertIsNone(self.stream.get_latest_frame())
        self.sdk.publish(self.data)
        self.assertEqual(self.stream.get_latest_frame().sequence, 2)

    def test_racing_new_packet_cannot_restamp_previous_sample(self):
        self.sdk.publish(self.data)
        original = self.sdk.get_latest()
        self.clock.sleep(.02)
        self.sdk.publish(self.data.copy())
        with patch.object(self.sdk, "get_latest", return_value=original):
            self.assertIsNone(self.stream.get_latest_frame())
        self.assertEqual(self.stream.get_latest_frame().sequence, 2)

    def test_bad_frame_followed_by_good_frame(self):
        for invalid in [self.data[:10], np.zeros_like(self.data), np.full_like(self.data, np.nan)]:
            self.sdk.publish(invalid)
            self.assertIsNone(self.stream.get_latest_frame())
        self.sdk.publish(self.data)
        self.assertIsNotNone(self.stream.get_latest_frame())

    def test_calibration_window_does_not_collect_cached_samples(self):
        self.sdk.publish(self.data)
        recorder = HandSessionRecorder("unused.npz")
        with patch("mh6_guided_calibration.time.sleep", side_effect=self.clock.sleep):
            points, start, stop = capture_window(self.stream, recorder, .5, 30, "neutral")
        self.assertEqual((len(points), start, stop), (1, 0, 1))

    def test_invalid_timeouts_are_rejected(self):
        for age in [0., -1., np.nan, np.inf]:
            with self.assertRaises(ValueError):
                VisionProHandStream("unused", max_frame_age=age)

    def test_runner_discards_expired_duplicate_and_future_frames_and_recovers(self):
        def events():
            a = make_frame(self.clock.now)
            a.sequence = 1
            yield a
            self.clock.sleep(.30)
            yield make_frame(self.clock.now - .29)
            yield make_frame(self.clock.now + .10)
            stale = make_frame(self.clock.now)
            stale.sequence = 1
            yield stale
            b = make_frame(self.clock.now)
            b.sequence = 2
            yield b
            raise KeyboardInterrupt

        samples = events()
        stream = SimpleNamespace(is_replay=False, no_wait=True, start=lambda: None,
                                 stop=lambda: None, get_latest_frame=lambda: next(samples))
        with tempfile.TemporaryDirectory() as directory:
            log = Path(directory)/"control.jsonl"
            with patch("mh6_teleop_run.VisionProHandStream", return_value=stream), \
                    patch("mh6_teleop_run.HardwareSender", side_effect=AssertionError("hardware")), \
                    redirect_stdout(io.StringIO()) as output:
                code = main(["--use-default-calibration", "--debug-log", str(log)])
            rows = [json.loads(s) for s in log.read_text().splitlines()]
        self.assertEqual(code, 0)
        self.assertEqual(len(rows), 2)
        self.assertAlmostEqual(rows[1]["timestamp"], .30)
        self.assertEqual(output.getvalue().count("Tracking lost"), 1)
        self.assertEqual(output.getvalue().count("Tracking recovered"), 1)

    def test_replay_uses_its_own_clock(self):
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory)/"input.npz"
            recorder = HandSessionRecorder(path)
            for t in (0., .5, 2., 2.):
                recorder.record(make_frame(t), "teleop")
            recorder.save()
            log = path.with_suffix(".jsonl")
            with redirect_stdout(io.StringIO()):
                code = main(["--replay-session", str(path), "--use-default-calibration",
                             "--replay-no-wait", "--debug-log", str(log)])
            self.assertEqual(code, 0)
            self.assertEqual([json.loads(s)["timestamp"] for s in log.read_text().splitlines()],
                             [0., .5, 2., 2.])

    def test_real_sdk_cache_contract_when_installed(self):
        try:
            from avp_stream import VisionProStreamer
        except ImportError:
            self.skipTest("Optional live SDK not installed")
        # No constructor, threads or network. Exercise the installed get_latest.
        from threading import Lock
        from visionpro_stream import ReceivedUpdates
        class LocalSDK(ReceivedUpdates, VisionProStreamer):
            pass
        device = object.__new__(LocalSDK)
        device._latest_lock = Lock()
        device._cross_network_mode = False
        device.latest = {"right_arm": self.data.copy()}
        self.assertIs(device.get_latest().raw, device.received[0])
        self.assertIs(device.get_latest().raw, device.received[0])


if __name__ == "__main__":
    unittest.main()
