"""Regression checks runnable from a checkout without installing extra test tools."""
import copy
import json
from pathlib import Path
import subprocess
import sys
import unittest

import mujoco
import numpy as np

PROJECT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(PROJECT / "src"))

from dhand_sim.control import (
    EXAMPLE, command_pose, command_from_controls, controls_from_command, solve_workspace_palm,
)
from dhand_sim.paths import model_path, reference_path


class SimulationTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.model = mujoco.MjModel.from_xml_path(str(model_path()))
        cls.reference = json.loads(reference_path().read_text())
        cls.command = copy.deepcopy(EXAMPLE)

    def pose(self, command, mode="angles"):
        return command_pose(command, self.model, self.reference,
                            self.model.key_qpos[0].copy(), mode)[0]

    def test_default_matches_model_keyframe(self):
        np.testing.assert_allclose(self.pose(self.command), self.model.key_qpos[0], atol=1e-12)

    def test_large_palm_fold_moves_toward_finger_bending_side(self):
        """Designer-confirmed direction: large palm travel closes inward."""
        def anchors(command):
            data = mujoco.MjData(self.model)
            data.qpos[:] = self.pose(command)
            mujoco.mj_forward(self.model, data)
            return data

        flat = anchors(self.command)
        bent_finger = copy.deepcopy(self.command)
        bent_finger["fingers"]["index"] = 42.0
        finger = anchors(bent_finger)
        folded_palm = copy.deepcopy(self.command)
        folded_palm["palm"]["arpha2"] = 90.8
        palm = anchors(folded_palm)
        joint = self.model.joint("ind_joint3").id
        self.assertLess(finger.xanchor[joint, 1] - flat.xanchor[joint, 1], 0)
        self.assertLess(palm.xanchor[joint, 1] - flat.xanchor[joint, 1], -.1)
        frame = self.model.body("palm_link6").id
        np.testing.assert_allclose(palm.xmat[frame].reshape(3, 3), np.eye(3), atol=1e-9)

    def test_index_25_means_24_83_model_degrees(self):
        command = copy.deepcopy(self.command)
        command["fingers"]["index"] = 25.0
        q = self.pose(command)
        jid = self.model.joint("ind_joint1").id
        self.assertAlmostEqual(float(np.degrees(q[self.model.jnt_qposadr[jid]])), 24.83)
        before = mujoco.MjData(self.model)
        after = mujoco.MjData(self.model)
        before.qpos[:] = self.pose(self.command)
        after.qpos[:] = q
        mujoco.mj_forward(self.model, before)
        mujoco.mj_forward(self.model, after)
        np.testing.assert_allclose(before.xanchor[jid], after.xanchor[jid], atol=1e-12)
        distal = self.model.joint("ind_joint3").id
        self.assertGreater(np.linalg.norm(before.xanchor[distal] - after.xanchor[distal]), .001)

    def test_thumb_source_and_model_zero_remain_distinct(self):
        q = self.pose(self.command)
        adr = self.model.joint("thu_joint1").qposadr[0]
        self.assertAlmostEqual(float(np.degrees(q[adr])), -28.6434393493221626)

    def test_control_roundtrip_both_modes(self):
        for filename, mode in [("active_angles.json", "angles"),
                               ("workspace_example.json", "workspace")]:
            command = json.loads((PROJECT / "config" / filename).read_text())
            controls = controls_from_command(command, self.model, mode)
            self.assertEqual(command_from_controls(controls, self.model, mode), command)

    def test_workspace_closes_and_obeys_model_ranges(self):
        command = json.loads((PROJECT / "config/workspace_example.json").read_text())
        q = self.pose(command, "workspace")
        data = mujoco.MjData(self.model)
        data.qpos[:] = q
        mujoco.mj_forward(self.model, data)
        frame = self.model.body("palm_link6").id
        np.testing.assert_allclose(data.xmat[frame].reshape(3, 3), np.eye(3), atol=1e-9)
        for j in range(self.model.njnt):
            if self.model.jnt_limited[j]:
                value = q[self.model.jnt_qposadr[j]]
                self.assertGreaterEqual(value, self.model.jnt_range[j, 0] - 1e-9)
                self.assertLessEqual(value, self.model.jnt_range[j, 1] + 1e-9)

    def test_invalid_inputs_are_rejected(self):
        for value in [-.01, 1.01, float("nan"), float("inf")]:
            with self.assertRaises(ValueError):
                solve_workspace_palm({"u1": value, "u2": .5, "u3": .5})
        # closing_only generates a feasible combined endpoint, unlike the old
        # native workspace map whose unit-cube corner exceeded motor travel.
        self.assertTrue(np.isfinite(solve_workspace_palm({"u1": 1., "u2": 1., "u3": 1.})[0]).all())
        command = copy.deepcopy(self.command)
        command["fingers"]["index"] = 100
        with self.assertRaises(ValueError):
            self.pose(command)
        with self.assertRaises(ValueError):
            command_from_controls(np.zeros(8), self.model)

    def test_cli_runs_outside_project_directory(self):
        for args in [[], ["--palm-input", "workspace"]]:
            result = subprocess.run(
                [sys.executable, str(PROJECT / "run_simulation.py"), "--headless", *args],
                cwd=PROJECT.parent, capture_output=True, text=True, check=True,
            )
            output = json.loads(result.stdout)
            self.assertTrue(output["valid"])
            self.assertEqual(len(output["model_joint_degrees"]), 21)
            self.assertEqual(Path(output["model"]).parent, PROJECT / "models/metamorphic_hand")


if __name__ == "__main__":
    unittest.main()
