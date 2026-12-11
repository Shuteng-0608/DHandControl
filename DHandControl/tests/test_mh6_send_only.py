"""Send-only integration uses mocked AVP input and motor I/O exclusively."""
from contextlib import redirect_stdout
import io
import json
from pathlib import Path
import sys
import tempfile
from types import SimpleNamespace
import unittest
from unittest.mock import Mock, patch

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "scripts"))
from mh6_actuator_io import ActuatorIO
from mh6_actuator_preview import NineChannelPreview
from mh6_hardware_config import HardwareConfig
from mh6_mapping import MappingCalibration
from mh6_teleop_run import HardwareSender, main
from test_mh6_actuator_preview import configured, result, roots
from test_mh6_actuator_io import Clock, feedback


class SendOnlyTest(unittest.TestCase):
    def driver(self):
        return SimpleNamespace(
            read_finger_status=Mock(side_effect=AssertionError("feedback forbidden")),
            read_palm_status=Mock(side_effect=AssertionError("feedback forbidden")),
            last_move_result=None)

    def test_success_and_failed_send_never_poll_or_commit_failed_targets(self):
        planner = NineChannelPreview(HardwareConfig(configured()))
        sender = SimpleNamespace(hand=self.driver(), send=Mock(return_value=True))
        control = ActuatorIO(planner, sender, feedback_enabled=False)
        _, execution, snapshot = control.cycle(result(curl=.5), roots())
        self.assertTrue(execution["write_acknowledged"])
        self.assertFalse(snapshot["enabled"])
        previous = planner.previous.copy()
        sender.send.return_value = False
        control.cycle(result(curl=.8), roots())
        control.cycle(result(curl=.9), roots())
        self.assertEqual(sender.send.call_count, 2)
        self.assertEqual(planner.previous, previous)
        sender.hand.read_finger_status.assert_not_called()
        sender.hand.read_palm_status.assert_not_called()

    def test_startup_clears_five_fingers_without_motion_or_status_polling(self):
        sender = HardwareSender("memory-only", 115200, enable_motion=True)
        with patch("modbus_dev.DexHandControl") as factory:
            driver = factory.return_value
            driver.client.read_holding_registers.side_effect = [
                SimpleNamespace(registers=[0x4D36,1,7]), SimpleNamespace(registers=[0x4647,2,0x1F03,0x0204])]
            sender.start()
            sender.stop()
        self.assertTrue(factory.call_args.kwargs["enable_motion"])
        self.assertEqual([c.args[0] for c in driver.clear_error.call_args_list], list(range(1, 6)))
        driver.move_hand.assert_not_called()
        driver.read_finger_status.assert_not_called()
        driver.read_palm_status.assert_not_called()
        driver.stop_persistent_connection.assert_called_once()

    def test_failed_clear_closes_and_prevents_motion(self):
        sender = HardwareSender("memory-only", 115200, enable_motion=True)
        with patch("modbus_dev.DexHandControl") as factory:
            driver = factory.return_value
            driver.client.read_holding_registers.side_effect = [
                SimpleNamespace(registers=[0x4D36,1,7]), SimpleNamespace(registers=[0x4647,2,0x1F03,0x0204])]
            driver.clear_error.side_effect = [True, False]
            with self.assertRaisesRegex(RuntimeError, "F2"):
                sender.start()
        self.assertIsNone(sender.hand)
        driver.stop_persistent_connection.assert_called_once()
        driver.move_hand.assert_not_called()

    def test_missing_thresholds_fail_before_avp_or_serial(self):
        # Do not depend on a user's untracked calibration in the test suite.
        with tempfile.TemporaryDirectory() as folder:
            mapping = Path(folder) / "mapping.json"
            config = Path(folder) / "hardware.json"
            incomplete = configured()
            incomplete["actuators"]["F1"]["max_position_step"] = None
            config.write_text(json.dumps(incomplete))
            MappingCalibration(thumb_abduction_neutral_deg=10,
                               thumb_abduction_endpoint_deg=40).save_json(str(mapping))
            with patch("mh6_teleop_run.VisionProHandStream", side_effect=AssertionError("AVP")), \
                    patch("mh6_teleop_run.HardwareSender", side_effect=AssertionError("serial")), \
                    redirect_stdout(io.StringIO()) as output:
                status = main(["--enable-hardware", "--no-feedback", "--confirm-initial-position",
                               "--mapping-calibration", str(mapping), "--hardware-config", str(config)])
            self.assertEqual(status, 2)
            self.assertIn("max_position_step", output.getvalue())

    def test_live_loop_sends_and_logs_without_reading_feedback(self):
        with tempfile.TemporaryDirectory() as folder:
            folder = Path(folder)
            mapping, config, log = [folder / name for name in ("mapping.json", "hardware.json", "send.jsonl")]
            MappingCalibration(thumb_abduction_neutral_deg=10,
                               thumb_abduction_endpoint_deg=40).save_json(str(mapping))
            config.write_text(json.dumps(configured()))
            frame = SimpleNamespace(points=np.zeros((27, 3)), timestamp=1.)
            stream = SimpleNamespace(start=Mock(), stop=Mock(),
                                     get_latest_frame=Mock(side_effect=[frame, KeyboardInterrupt]))
            sender = SimpleNamespace(hand=self.driver(), start=Mock(), stop=Mock(), send=Mock(return_value=True))
            mapping_result = result(curl=.5)
            mapping_result["palm_command"] = {"vertical":0., "lateral":0., "thumb_rotation_command":0.}
            with patch("mh6_teleop_run.VisionProHandStream", return_value=stream), \
                    patch("mh6_teleop_run.HardwareSender", return_value=sender), \
                    patch("mh6_teleop_run.MH6HandMapper.step", return_value=mapping_result), \
                    patch("mh6_teleop_run.PalmSolverAdapter.solve_motor_from_teleop", return_value=roots()), \
                    patch("mh6_teleop_run.print_mapping_line"), \
                    patch("mh6_teleop_run.time.sleep"), redirect_stdout(io.StringIO()):
                status = main(["--enable-hardware", "--no-feedback", "--confirm-initial-position",
                               "--mapping-calibration", str(mapping), "--hardware-config", str(config),
                               "--filter-tau", "0", "--debug-log", str(log)])
            self.assertEqual(status, 0)
            sender.send.assert_called_once()
            sender.stop.assert_called_once()
            sender.hand.read_finger_status.assert_not_called()
            sender.hand.read_palm_status.assert_not_called()
            row = json.loads(log.read_text())
            self.assertTrue(row["execution"]["write_acknowledged"])
            self.assertTrue(row["control"]["hardware_enabled"])
            self.assertFalse(row["feedback"]["enabled"])

    def test_live_targets_and_sparse_timestamped_feedback_share_one_log(self):
        for rate in (90, 50):
            with self.subTest(rate=rate), tempfile.TemporaryDirectory() as folder:
                mapping, config, log = [Path(folder)/n for n in ("mapping.json", "config.json", "run.jsonl")]
                MappingCalibration(thumb_abduction_neutral_deg=10,
                                   thumb_abduction_endpoint_deg=40).save_json(str(mapping))
                config.write_text(json.dumps(configured()))
                clock = Clock()
                events = []
                def read(channel, i):
                    self.assertEqual(events[-1], "send")
                    events.append(channel + str(i))
                    if channel == "F" and i == 2:
                        clock.advance(.15)
                        raise TimeoutError("read timed out")
                    clock.advance(.025)
                    return feedback(i, finger=channel == "F", current_position=234)

                def send(packet):
                    events.append("send")
                    clock.advance(.002)
                    return True

                driver = SimpleNamespace(last_move_result={"status":"HOST_WRITTEN_UNCONFIRMED"},
                    read_finger_status=lambda i:read("F", i), read_palm_status=lambda i:read("M", i))
                sender = SimpleNamespace(hand=driver, start=Mock(), stop=Mock(), send=send,
                                         control_transport="atomic_oneway")
                def next_frame():
                    if clock() >= 101.55:
                        raise KeyboardInterrupt
                    return SimpleNamespace(points=np.zeros((27,3)), timestamp=clock())
                stream = SimpleNamespace(start=Mock(), stop=Mock(), get_latest_frame=next_frame)
                mapped = result(curl=.5)
                mapped["palm_command"] = {"vertical":0., "lateral":0., "thumb_rotation_command":0.}
                with patch("mh6_teleop_run.VisionProHandStream", return_value=stream), \
                        patch("mh6_teleop_run.HardwareSender", return_value=sender), \
                        patch("mh6_teleop_run.time.monotonic", clock), \
                        patch("mh6_teleop_run.time.sleep", clock.advance), \
                        patch("mh6_teleop_run.ActuatorIO", side_effect=lambda *a, **kw:ActuatorIO(*a, clock=clock, **kw)), \
                        patch("mh6_teleop_run.MH6HandMapper.step", return_value=mapped), \
                        patch("mh6_teleop_run.PalmSolverAdapter.solve_motor_from_teleop", return_value=roots()), \
                        patch("mh6_teleop_run.print_mapping_line"), redirect_stdout(io.StringIO()):
                    status = main(["--enable-hardware", "--record-feedback", "--confirm-initial-position",
                                   *(["--lock-palm"] if rate == 90 else []),
                                   "--control-transport", "atomic_oneway", "--rate", str(rate),
                                   "--mapping-calibration", str(mapping), "--hardware-config", str(config),
                                   "--filter-tau", "0", "--debug-log", str(log)])
                self.assertEqual(status, 0)
                rows = [json.loads(line) for line in log.read_text().splitlines()]
                self.assertEqual(len(rows), events.count("send"))
                self.assertEqual(rows[0]["runtime_config"]["feedback_rate_hz"], 10.)
                self.assertEqual(rows[0]["runtime_config"]["lock_palm"], rate == 90)
                samples = []
                for row in rows:
                    cmd = row["execution"]
                    self.assertEqual(cmd["status"], "HOST_WRITTEN_UNCONFIRMED")
                    self.assertEqual(len(row["control"]["positions"]), 9)
                    self.assertEqual(cmd["packet"]["palm_positions"],
                                     [500, 500, 500, 650] if rate == 90 else [501, 502, 503, 650])
                    self.assertEqual(row["control"]["palm"]["reason"], "PALM_LOCKED" if rate == 90 else None)
                    sample = row["feedback"]["sample"]
                    if sample is not None:
                        samples.append(sample)
                        self.assertGreaterEqual(sample["started_monotonic"], cmd["send_returned_monotonic"])
                        self.assertAlmostEqual(cmd["send_returned_monotonic"] - cmd["started_monotonic"], .002)
                        if sample["channel"] == "F2":
                            self.assertFalse(sample["valid"])
                            self.assertIsNone(sample["data"])
                        else:
                            self.assertTrue(sample["valid"])
                            self.assertEqual(sample["data"]["current_position"], 234)
                self.assertLess(len(samples), len(rows))
                self.assertEqual([s["channel"] for s in samples[:9]], ["F1","F2","F3","F4","F5","M1","M2","M3","M4"])
                for prev, cur in zip(samples, samples[1:]):
                    self.assertGreaterEqual(cur["started_monotonic"] - prev["started_monotonic"], .1 - 1e-9)
                self.assertGreaterEqual(samples[2]["started_monotonic"] - samples[1]["sample_monotonic"], .1 - 1e-9)
                sender.stop.assert_called_once()


if __name__ == "__main__":
    unittest.main()
