"""Optional local MuJoCo output for the MH6 nine-channel preview.

Only imported for --mujoco. Both display and contact dynamics use the
validated target. Neither driver nor serial transport is constructed here.
"""
from collections import Counter
from contextlib import nullcontext
import json
import math
import os
from pathlib import Path
import sys
import time

import mujoco
import numpy as np

SIMULATION = Path(__file__).resolve().parents[2] / "simulation"
if not (SIMULATION / "src/dhand_sim/teleop_bridge.py").is_file():
    raise ImportError(f"missing simulation package: {SIMULATION}")
sys.path.insert(0, str(SIMULATION / "src"))

from dhand_sim.camera import set_hand_camera
from dhand_sim.interaction import InteractionWorld
from dhand_sim.paths import model_path, reference_path
from dhand_sim.teleop_bridge import TeleopBridge


class MuJoCoHand:
    """Keep analytical poses and integrated physical state distinct."""

    def __init__(self, *, headless=False, interaction=False, show_collision=False):
        self.headless = headless
        self.show_collision = show_collision
        if not headless and sys.platform.startswith("linux") and not os.environ.get("DISPLAY"):
            raise RuntimeError("MuJoCo needs a desktop display. Use --headless for an SSH session.")
        self.view = None
        self.world = InteractionWorld(state_factory=TeleopBridge) if interaction else None
        if self.world is not None:
            self.model, self.data, self.bridge = self.world.model, self.world.data, self.world.state
        else:
            self.model = mujoco.MjModel.from_xml_path(str(model_path()))
            self.data = mujoco.MjData(self.model)
            mujoco.mj_resetDataKeyframe(self.model, self.data, 0)
            self.bridge = TeleopBridge(self.model, json.loads(reference_path().read_text()))
            # The reference MJCF has position actuators in *joint radians*.
            self.driven_qpos = self.model.jnt_qposadr[self.model.actuator_trnid[:, 0]]
        # Match by name instead of assuming the free object is the last body.
        ref = self.bridge.model
        self.joint_names = [ref.joint(i).name for i in range(ref.njnt)]
        self.hand_qpos = [self.model.joint(name).qposadr[0] for name in self.joint_names]
        self.first_target = self.first_state = None
        self.target_movement = np.zeros(ref.nq)
        self.state_movement = np.zeros(ref.nq)
        self.start_time = self.last_time = None
        self.physics_time = None
        self.frames = self.rejected = 0
        self.holds = Counter()
        self.unconfigured = set()
        mujoco.mj_forward(self.model, self.data)

    def open(self):
        if not self.headless:
            from mujoco import viewer
            import glfw
            # launch_passive initializes GLFW on a background thread. Report
            # an inaccessible SSH display here instead of waiting on that thread.
            if not glfw.init():
                raise RuntimeError("Cannot open the MuJoCo display. Run from the desktop or add --headless.")
            self.view = viewer.launch_passive(self.model, self.data)
            with self.view.lock():
                set_hand_camera(self.view.cam, interaction=self.world is not None)
                self.view.opt.geomgroup[3] = int(self.show_collision)
            self.view.sync()
        print("MuJoCo:", "dynamic contact" if self.world else "analytical pose",
              "| hardware locked |", model_path(), flush=True)

    def running(self):
        return self.view is None or self.view.is_running()

    def _advance(self, now):
        if self.world is not None and self.physics_time is not None:
            self.world.step(now - self.physics_time)
        self.physics_time = now

    def hold(self, now):
        """Keep contact physics moving under the last command during live dropouts."""
        if self.world is None or not self.frames or not self.running():
            return
        with self.view.lock() if self.view else nullcontext():
            self._advance(now)
        if self.view and self.view.is_running():
            self.view.sync()

    def update(self, timestamp, proposal, solution, config, execution):
        if (execution.get("status") != "SIMULATED_NOT_SENT"
                or execution.get("hardware_enabled") is not False or execution.get("attempted")
                or proposal.get("hardware_enabled") is not False):
            raise RuntimeError("MuJoCo accepts only unsent preview commands")
        now = float(timestamp)
        if not math.isfinite(now) or (self.last_time is not None and now < self.last_time):
            raise ValueError("Invalid simulation frame timestamp")
        if not self.running():
            return
        with self.view.lock() if self.view else nullcontext():
            # Zero-order hold: integrate the previous target up to the new
            # sample time, then install this sample. No invented first interval.
            self._advance(now)
            try:
                self.bridge.convert(proposal, solution, config)
            except ValueError:
                self.rejected += 1
                raise
            if not proposal["palm"]["accepted"]:
                self.holds[proposal["palm"]["reason"]] += 1
            self.unconfigured.update(proposal["missing_configuration"])
            q = self.bridge.q
            if self.start_time is None:
                self.start_time = now
            if self.world is None:
                self.data.time = now - self.start_time
                self.data.qpos[:] = q
                self.data.qvel[:] = 0.
                self.data.ctrl[:] = q[self.driven_qpos]
            else:
                # The contact scene uses source degrees and mj_step. Never
                # overwrite its joint positions with the kinematic reference.
                self.data.ctrl[:] = self.bridge.controls
            mujoco.mj_forward(self.model, self.data)
            actual = self.data.qpos[self.hand_qpos]
            if self.first_target is None:
                self.first_target, self.first_state = q.copy(), actual.copy()
            np.maximum(self.target_movement, abs(q-self.first_target), out=self.target_movement)
            np.maximum(self.state_movement, abs(actual-self.first_state), out=self.state_movement)
            self.frames += 1
            self.last_time = now
        if self.view and self.view.is_running():
            self.view.sync()

    def sample(self):
        """A debug-log snapshot in model joint order, excluding the free cube."""
        sample = {
            "time_s": float(self.data.time),
            "command_deg": self.bridge.command,
            "target_qpos_rad": self.bridge.q.tolist(),
            "qpos_rad": self.data.qpos[self.hand_qpos].tolist(),
        }
        if self.frames == 1:
            sample["joint_names"] = self.joint_names
        if self.world is not None:
            sample["object_position_m"] = self.data.xpos[self.world.object_id].tolist()
            sample["hand_object_contact_samples"] = self.world.hand_object_contacts_seen
        return sample

    def report(self):
        report = {
            "mode": "dynamic_contact" if self.world else "analytical_pose",
            "frames": self.frames,
            "input_duration_s": self.last_time-self.start_time if self.frames else 0.,
            "bridge_rejected_frames": self.rejected,
            "palm_held_frames": sum(self.holds.values()),
            "palm_hold_reasons": dict(self.holds),
            "unconfigured": sorted(self.unconfigured),
            "joints_moved": int(np.count_nonzero(self.state_movement > 1e-5)),
            "target_joints_moved": int(np.count_nonzero(self.target_movement > 1e-5)),
            "hand_joint_count": self.bridge.model.nq,
            "mapping": "virtual cylinder travel and M4 endpoints",
            "hardware_enabled": False,
        }
        if self.world is not None:
            report["interaction"] = self.world.report()
        return report

    def close(self):
        if self.view:
            self.view.close()
            # close() requests shutdown; allow the render thread to release
            # its GL context before the interpreter terminates GLFW.
            deadline = time.monotonic() + 1.
            while self.view.m is not None and time.monotonic() < deadline:
                time.sleep(.01)
            self.view = None
        print("MuJoCo summary:", json.dumps(self.report(), ensure_ascii=False, allow_nan=False))
