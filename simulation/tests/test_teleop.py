"""DHandControl to MuJoCo, using only local recordings or synthetic frames."""
from contextlib import redirect_stdout
import copy
import io
import json
from pathlib import Path
import subprocess
import sys
import tempfile
import unittest
from unittest.mock import Mock, patch

import mujoco
import numpy as np

PROJECT = Path(__file__).resolve().parents[1]
ROOT = PROJECT.parent
sys.path.insert(0, str(ROOT/"DHandControl/scripts"))
from mh6_actuator_io import ActuatorIO
from mh6_actuator_preview import NineChannelPreview, FINGER_KEYS
from mh6_hand_session import ReplayHandStream, HandSessionRecorder
from mh6_hardware_config import HardwareConfig
from mh6_inward_workspace import InwardPoseUnavailable
from mh6_mujoco import MuJoCoHand
from mh6_palm_solver_adapter import PalmSolverAdapter
from mh6_teleop_run import main
from dhand_sim.kinematics.finger import finger_angles
from dhand_sim.teleop_bridge import stroke_angle, fraction_at


def short_replay(directory):
    path = Path(directory)/"short.npz"
    source = ReplayHandStream(ROOT/"recordings/grasp_01.npz", no_wait=True)
    source.start()
    try:
        source.set_phase("teleop")
        recorder = HandSessionRecorder(path)
        for _ in range(8):
            recorder.record(source.get_latest_frame(), "teleop")
        recorder.save()
    finally:
        source.stop()
    return path


class MuJoCoBridgeTest(unittest.TestCase):
    def setUp(self):
        self.config = HardwareConfig.load()
        self.io = ActuatorIO(NineChannelPreview(self.config), sender=None, feedback_enabled=False)
        self.solver = PalmSolverAdapter(motor_limits=self.config.palm_diagnostic_limits())

    def preview(self, grasp=.02, thumb=.04, lateral=.01, curls=(0.,)*5, deviation=0.):
        solution = self.solver.solve_motor_from_teleop(vertical=grasp, lateral=lateral,
                                                       thumb_rotation_command=thumb)
        raw = {"low_dim": dict(zip(FINGER_KEYS, curls), u_thumb_abduction=deviation),
               "intent": {"thumb_abduction_raw": deviation}, "m4_mapping": {"calibrated": True}}
        proposal, execution, _ = self.io.cycle(raw, solution)
        return proposal, solution, self.config, execution

    def test_fractional_stroke_inverts_each_linkage(self):
        for kind in ("thumb", "common", "little"):
            lo, hi = np.deg2rad((9.44, 82.27) if kind == "thumb" else (.17, 84.))
            a, b = [finger_angles(kind, t)[0] for t in [lo, hi]]
            for u in [0., .1, .5, .8, 1.]:
                theta = np.deg2rad(stroke_angle(kind, u))
                self.assertAlmostEqual(fraction_at(finger_angles(kind, theta)[0], a, b), u, places=10)
        for bad in [-.1, 1.1, np.nan, np.inf]:
            with self.assertRaises(ValueError):
                stroke_angle("thumb", bad)
        for endpoints in [(0, 0), (None, 5)]:
            with self.assertRaises(ValueError):
                fraction_at(0, *endpoints)

    def test_uses_guarded_positions_in_hardware_id_order(self):
        sim = MuJoCoHand(headless=True)
        values = (.01, .02, .03, .04, 1.)
        args = self.preview(curls=values, deviation=1.)
        sim.update(123., *args)
        p = args[0]["positions"]
        self.assertEqual(p["F5"], 170)
        self.assertEqual(p["M4"], 230)
        for i, key in enumerate(["thumb_bend", "index", "middle", "ring", "little"], 1):
            kind = "thumb" if i == 1 else "little" if i == 5 else "common"
            self.assertAlmostEqual(sim.bridge.command["fingers"][key],
                                   stroke_angle(kind, (p[f"F{i}"]-20)/1930))
        self.assertAlmostEqual(sim.bridge.command["fingers"]["thumb_root"], -25-108.5*.15)
        np.testing.assert_allclose(sim.data.ctrl, sim.data.qpos[sim.driven_qpos], atol=1e-12)
        self.assertEqual(sim.data.time, 0.)

    def test_valid_near_flat_grasp_187_does_not_require_inverse_reconstruction(self):
        sim = MuJoCoHand(headless=True)
        args = self.preview(.00020900292420377304, .2203492824905111, 7.295465196951157e-05)
        self.assertTrue(args[0]["palm"]["accepted"])
        sim.update(1., *args)
        self.assertAlmostEqual(sim.bridge.command["palm"]["arpha2"], .01897746551770259)
        np.testing.assert_allclose(sim.data.body("palm_link6").xmat.reshape(3,3), np.eye(3), atol=1e-9)

    def test_tiny_inputs_use_the_exact_flat_double_root(self):
        sim = MuJoCoHand(headless=True)
        for i, grasp in enumerate([0., 1e-12, 1e-9, 1e-8]):
            sim.update(float(i), *self.preview(grasp, 1., .5))
            np.testing.assert_array_equal(sim.bridge.q[sim.bridge.palm_indices], np.zeros(6))

    def test_jump_hold_is_palm_only_then_recovers(self):
        sim = MuJoCoHand(headless=True)
        sim.update(1., *self.preview())
        previous = sim.bridge.q.copy()
        ids = sim.bridge.palm_indices
        args = self.preview(1., 1., 1., (1.,)*5, 1.)
        self.assertEqual(args[0]["palm"]["reason"], "POSITION_JUMP")
        sim.update(1.05, *args)
        np.testing.assert_array_equal(sim.bridge.q[ids], previous[ids])
        self.assertGreater(np.linalg.norm(sim.bridge.q-previous), .1)
        sim.update(1.10, *self.preview(.04))
        self.assertFalse(np.array_equal(sim.bridge.q[ids], previous[ids]))
        self.assertEqual(sim.report()["palm_hold_reasons"], {"POSITION_JUMP": 1})

    def test_mismatched_motor_targets_and_hardware_never_accepted(self):
        sim = MuJoCoHand(headless=True)
        proposal, solution, config, execution = self.preview()
        before = sim.bridge.q.copy()
        for i in range(3):
            changed = copy.deepcopy(proposal)
            changed["palm"]["requested_motor"][i] += 1.
            with self.assertRaises(ValueError):
                sim.bridge.convert(changed, solution, config)
            np.testing.assert_array_equal(before, sim.bridge.q)
        with self.assertRaises(RuntimeError):
            sim.update(0., proposal, solution, config, dict(execution, attempted=True))
        with self.assertRaises(ValueError):
            sim.bridge.convert(dict(proposal, hardware_enabled=True), solution, config)

    def test_contact_steps_use_recorded_intervals_and_leave_physics_in_control(self):
        sim = MuJoCoHand(headless=True, interaction=True)
        q0 = sim.data.qpos.copy()
        sim.update(100., *self.preview(curls=(1.,)*5, deviation=.5))
        np.testing.assert_array_equal(q0, sim.data.qpos)
        self.assertGreater(np.linalg.norm(sim.bridge.q - q0[sim.hand_qpos]), .1)
        sim.update(100.05023, *self.preview(curls=(1.,)*5))
        sim.update(100.07545, *self.preview(curls=(1.,)*5))
        self.assertAlmostEqual(sim.data.time, .075, places=8)
        np.testing.assert_allclose(sim.data.ctrl, sim.bridge.controls)
        sim.hold(100.10)
        self.assertAlmostEqual(sim.data.time, .1)
        self.assertEqual(sim.frames, 3)
        self.assertFalse(any(sim.world.report()["warnings"]))
        self.assertEqual(len(sim.sample()["qpos_rad"]), 21)

    def test_simulation_and_hardware_are_exclusive_before_connecting(self):
        for bad in [["--mujoco", "--enable-hardware", "--no-feedback", "--confirm-initial-position",
                     "--avp-ip", "unused", "--mapping", "unused.json"],
                    ["--mujoco", "--solver-only"], ["--interaction"],
                    ["--mujoco", "--replay", "any.npz", "--avp-ip", "unused"]]:
            with patch("mh6_teleop_run.HardwareSender", side_effect=AssertionError("serial")), \
                    patch("mh6_teleop_run.VisionProHandStream", side_effect=AssertionError("AVP")), \
                    redirect_stdout(io.StringIO()):
                self.assertEqual(main(bad), 2)

    def test_missing_branch_can_recover_without_exiting(self):
        with tempfile.TemporaryDirectory() as directory:
            session = short_replay(directory)
            log = Path(directory)/"test.jsonl"
            solve = PalmSolverAdapter.solve_motor_from_teleop
            counter = iter(range(8))

            def occasionally_missing(instance, **kwargs):
                if next(counter) in [2, 3]:
                    raise InwardPoseUnavailable("injected unavailable pose")
                return solve(instance, **kwargs)

            with patch.object(PalmSolverAdapter, "solve_motor_from_teleop", occasionally_missing), \
                    patch("mh6_teleop_run.HardwareSender", side_effect=AssertionError("serial")), \
                    patch("mh6_teleop_run.VisionProHandStream", side_effect=AssertionError("AVP")), \
                    redirect_stdout(io.StringIO()):
                self.assertEqual(main(["--mujoco", "--headless", "--replay", str(session),
                                       "--debug-log", str(log)]), 0)
            rows = [json.loads(line) for line in log.read_text().splitlines()]
            self.assertEqual(len(rows), 8)
            self.assertTrue(all(r["execution"]["status"] == "SIMULATED_NOT_SENT" for r in rows))
            for i in [2, 3]:
                self.assertEqual(rows[i]["control"]["palm"]["reason"], "FIXED_BRANCH_UNAVAILABLE")
                self.assertEqual(rows[i]["simulation"]["command_deg"]["palm"],
                                 rows[1]["simulation"]["command_deg"]["palm"])
            self.assertTrue(rows[4]["control"]["palm"]["accepted"])

    def test_live_input_with_saved_mapping_uses_the_same_preview(self):
        with tempfile.TemporaryDirectory() as directory:
            source = ReplayHandStream(short_replay(directory), no_wait=True)
            source.start()
            source.set_phase("teleop")
            frames = [source.get_latest_frame() for _ in range(3)]
            source.stop()
            stream = Mock(is_replay=False, no_wait=True, speed=1.)
            stream.get_latest_frame.side_effect = [*frames, KeyboardInterrupt]
            log = Path(directory)/"live.jsonl"
            with patch("mh6_teleop_run.HardwareSender", side_effect=AssertionError("serial")), \
                    patch("mh6_teleop_run.VisionProHandStream", return_value=stream), \
                    patch("mh6_teleop_run.time.monotonic", return_value=frames[-1].timestamp), \
                    redirect_stdout(io.StringIO()):
                self.assertEqual(main(["--mujoco", "--headless", "--avp-ip", "fake",
                                       "--mapping", str(ROOT/"recordings/mapping_guided_02.json"),
                                       "--debug-log", str(log)]), 0)
            self.assertEqual(len(log.read_text().splitlines()), 3)
            stream.stop.assert_called_once()

    def test_contact_replay_uses_recorded_time_even_after_long_uptime(self):
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory)/"thirty_hz.npz"
            source = ReplayHandStream(short_replay(directory), no_wait=True)
            source.start()
            source.set_phase("teleop")
            recorder = HandSessionRecorder(path)
            for i in range(7):
                frame = source.get_latest_frame()
                frame.timestamp = i / 30
                recorder.record(frame, "teleop")
            recorder.save()
            source.stop()
            samples = []
            for uptime in (100., 531342.):
                log = path.with_suffix(".jsonl")
                with patch("mh6_hand_session.time.monotonic", return_value=uptime), \
                        redirect_stdout(io.StringIO()):
                    self.assertEqual(main(["--mujoco", "--headless", "--interaction",
                                           "--replay-session", str(path), "--debug-log", str(log)]), 0)
                rows = [json.loads(line) for line in log.read_text().splitlines()]
                self.assertEqual(len(rows), 7)
                # At 30 Hz, every third sample lands exactly on a 0.5 ms step.
                for i in (3, 6):
                    self.assertAlmostEqual(rows[i]["simulation"]["time_s"], i / 30, places=10)
                samples.append([row["simulation"] for row in rows])
            self.assertEqual(samples[0], samples[1])

    def test_entry_from_a_different_working_directory(self):
        with tempfile.TemporaryDirectory() as directory:
            session = short_replay(directory)
            result = subprocess.run([sys.executable, str(PROJECT/"run_teleop.py"), "--headless",
                                     "--replay", str(session)], cwd=directory, capture_output=True,
                                    text=True, check=True)
            summary = json.loads(result.stdout.split("MuJoCo summary: ")[1])
            self.assertEqual(summary["frames"], 8)
            self.assertEqual(summary["bridge_rejected_frames"], 0)
            self.assertFalse(summary["hardware_enabled"])
            self.assertIn(str(PROJECT/"models"), result.stdout)


if __name__ == "__main__":
    unittest.main()
