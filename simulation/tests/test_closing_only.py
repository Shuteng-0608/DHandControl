"""Inward-only control policy, including independent oneway reference poses."""
import copy
import importlib.util
import itertools
import json
from pathlib import Path
import subprocess
import sys
import tempfile
import unittest

import mujoco
import numpy as np

PROJECT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(PROJECT / "src"))

from dhand_sim.control import (CommandState, EXAMPLE, inward_workspace,
    solve_palm, solve_workspace_palm)
from dhand_sim.kinematics.inward import root_branch
from dhand_sim.paths import model_path, reference_path


class ClosingOnlyTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.model = mujoco.MjModel.from_xml_path(str(model_path()))
        cls.reference = json.loads(reference_path().read_text())

    def test_reference_poses_match_original_oneway(self):
        # Independently obtained from oneway commit 4c18cec6e0be.
        references = [
            ((.5, .5, .5), (45.4, -28.874882808373787, -5.411133521737736, -18.527171097513417)),
            ((1., 1., 1.), (90.8, -71.32046253118841, -11.114287097515001, -23.599990989424924)),
            ((.2, .3, .4), (18.16, -10.389150989278772, -3.9466140253836977, -8.518493118547951)),
        ]
        for u, expected in references:
            q, count = solve_workspace_palm(dict(zip(("u1", "u2", "u3"), u)))
            actual = np.rad2deg([-q[5], q[1], q[4], -q[0]])
            np.testing.assert_allclose(actual, expected, atol=1e-8)
            self.assertEqual(count, 1)

    def test_zero_workspace_and_collapsed_axes_are_flat(self):
        for u in [(0, 0, 0), (0, 1, 1), (0, .5, 1)]:
            q, _ = solve_workspace_palm(dict(zip(("u1", "u2", "u3"), u)))
            np.testing.assert_array_equal(q, np.zeros(6))

    def test_previous_near_zero_failures_remain_on_flat_branch(self):
        for h in [1e-12, 1e-10, 1e-9, 1e-8]:
            for r, v in [(.5, .5), (1, 1), (.5, 1), (1, .5)]:
                q, _ = solve_workspace_palm({"u1": h, "u2": r, "u3": v})
                np.testing.assert_array_equal(q, np.zeros(6))

    def test_grid_is_inward_closed_and_obeys_limits(self):
        for u in itertools.product([0., .25, .5, .75, 1.], repeat=3):
            q, _ = solve_workspace_palm(dict(zip(("u1", "u2", "u3"), u)))
            self.assertGreaterEqual(q[0], -1e-9)
            self.assertLessEqual(q[1], 1e-9)
            self.assertLessEqual(q[4], 1e-9)
            self.assertLessEqual(q[5], 1e-9)
            data = mujoco.MjData(self.model)
            data.qpos[:] = self.model.key_qpos[0]
            for i, value in enumerate(q, 1):
                data.qpos[self.model.joint(f"palm_joint{i}").qposadr[0]] = value
            mujoco.mj_forward(self.model, data)
            frame = self.model.body("palm_link6").id
            np.testing.assert_allclose(data.xmat[frame].reshape(3, 3), np.eye(3), atol=1e-9)
            for i in [1, 2, 5, 6]:
                jid = self.model.joint(f"palm_joint{i}").id
                self.assertGreaterEqual(q[i-1], self.model.jnt_range[jid, 0]-1e-9)
                self.assertLessEqual(q[i-1], self.model.jnt_range[jid, 1]+1e-9)

    def test_workspace_and_degree_modes_have_same_pose(self):
        for u in [(1, 0, 0), (.5, .5, .5), (.2, .3, .4), (1, 1, 1)]:
            q, _ = solve_workspace_palm(dict(zip(("u1", "u2", "u3"), u)))
            a1, a2, a3 = np.rad2deg([-q[0], -q[5], q[1]])
            direct, _ = solve_palm(dict(zip(("arpha1", "arpha2", "arpha3"), (a1, a2, a3))), q)
            np.testing.assert_allclose(direct, q, atol=1e-9)

    def test_other_root_is_rejected(self):
        # These motor angles correspond to a valid closed minus assembly,
        # but cannot be substituted for the requested inward assembly.
        workspace = inward_workspace()
        a2, a3, t1 = workspace.map(.5, .5, .5)[0]
        roots = workspace.solver.solve_remaining(a2, a3, t1)
        self.assertEqual({root_branch(workspace.solver, a3, r[1]) for r in roots},
                         {"plus_acos", "minus_acos"})
        with self.assertRaises(ValueError):
            solve_workspace_palm({"u1": .5, "u2": .5, "u3": .5}, branch="minus_acos")

    def test_invalid_degree_inputs_do_not_change_json_or_slider_state(self):
        state = CommandState(self.model, self.reference)
        command = copy.deepcopy(EXAMPLE)
        command["palm"]["arpha2"] = 45
        state.accept(command)
        before = (state.q.copy(), state.controls.copy(), copy.deepcopy(state.command))
        for key, value in [("arpha1", 1), ("arpha2", -10), ("arpha3", 10)]:
            invalid = copy.deepcopy(command)
            invalid["palm"][key] = value
            with self.assertRaises(ValueError):
                state.accept(invalid)
            np.testing.assert_array_equal(state.q, before[0])
            np.testing.assert_array_equal(state.controls, before[1])
            self.assertEqual(state.command, before[2])
        controls = state.controls.copy()
        controls[self.model.actuator("palm_drive6").id] = -10
        with self.assertRaises(ValueError):
            state.accept_controls(controls)
        np.testing.assert_array_equal(state.q, before[0])
        np.testing.assert_array_equal(state.controls, before[1])
        state.accept(EXAMPLE)
        np.testing.assert_allclose(state.q, self.model.key_qpos[0], atol=1e-12)

    def test_no_closure_is_not_fixed_by_clipping_or_branch_switch(self):
        with self.assertRaises(ValueError):
            solve_palm({"arpha1": -23.6, "arpha2": 0, "arpha3": 0})

    def test_previous_reverse_arc_cannot_override_the_first_inward_arc(self):
        workspace = inward_workspace()
        a1, a2, a3 = -1.232285099172742, 10., 0.
        reverse_root = next(r for r in workspace.solver.solve_remaining(a2, a3, -10.)
                            if root_branch(workspace.solver, a3, r[1]) == "plus_acos")
        t2, t3 = reverse_root[:2]
        previous = np.deg2rad([-a1, a3, t3, t2, -10., -a2])
        q, _ = solve_palm({"arpha1": a1, "arpha2": a2, "arpha3": a3}, previous)
        self.assertLess(-np.rad2deg(q[4]), workspace._lateral_capacity(a2, 0))
        self.assertGreater(abs(q[4]-previous[4]), .1)

    def test_invalid_workspace_controls_hold_then_recover(self):
        state = CommandState(self.model, self.reference, "workspace")
        before = state.q.copy()
        controls = state.controls.copy()
        controls[self.model.actuator("palm_drive2").id] = 1.1
        with self.assertRaises(ValueError):
            state.accept_controls(controls)
        np.testing.assert_array_equal(state.q, before)
        controls[self.model.actuator("palm_drive2").id] = .5
        controls[self.model.actuator("palm_drive6").id] = .5
        controls[self.model.actuator("palm_drive1").id] = .5
        state.accept_controls(controls)
        self.assertGreater(np.linalg.norm(state.q-before), .1)

    def test_headless_rejects_outward_json_with_nonzero_exit(self):
        with tempfile.TemporaryDirectory() as directory:
            command = copy.deepcopy(EXAMPLE)
            command["palm"]["arpha2"] = -10
            filename = Path(directory) / "outward.json"
            filename.write_text(json.dumps(command))
            result = subprocess.run([sys.executable, str(PROJECT/"run_simulation.py"),
                "--headless", "--input", str(filename)], capture_output=True, text=True)
            self.assertEqual(result.returncode, 2)
            self.assertFalse(json.loads(result.stdout)["valid"])

    def test_integrated_entry_uses_the_local_runtime_and_meshes(self):
        # The integrated checkout has no dependency on the external archive.
        entry = PROJECT / "run_simulation.py"
        spec = importlib.util.spec_from_file_location("local_control", entry)
        local = importlib.util.module_from_spec(spec)
        spec.loader.exec_module(local)
        from dhand_sim import cli, control
        self.assertIs(local.main, cli.main)
        self.assertIs(cli.CommandState, CommandState)
        self.assertIs(control.solve_palm, solve_palm)
        self.assertIs(control.solve_workspace_palm, solve_workspace_palm)
        self.assertTrue(Path(control.__file__).resolve().is_relative_to(PROJECT/"src"))
        self.assertEqual(len(list((model_path().parent/"meshes").glob("*.obj"))), 21)


if __name__ == "__main__":
    unittest.main()
