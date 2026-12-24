"""Map a DHandControl preview to a checked, source-degree MuJoCo target.

The five cylinders use fractional travel on the supplied linkage curves.
This is a virtual stroke model, not measured encoder-to-mm calibration.
"""
import copy
from functools import lru_cache
import math

import numpy as np

from .control import CommandState, command_pose, controls_from_command
from .kinematics.finger import finger_angles


FINGERS = (("F1", "thumb_bend", "thumb"), ("F2", "index", "common"),
           ("F3", "middle", "common"), ("F4", "ring", "common"),
           ("F5", "little", "little"))
PALM = ("M1", "M2", "M3")


@lru_cache(maxsize=8192)
def stroke_angle(kind, fraction):
    if not math.isfinite(fraction) or not -1e-9 <= fraction <= 1+1e-9:
        raise ValueError("Virtual actuator travel must be in [0,1]")
    fraction = min(1., max(0., float(fraction)))
    low, high = np.deg2rad((9.44, 82.27) if kind == "thumb" else (.17, 84.))
    start, end = finger_angles(kind, low)[0], finger_angles(kind, high)[0]
    target = start+fraction*(end-start)
    for _ in range(45):
        middle = (low+high)/2
        if finger_angles(kind, middle)[0] < target:
            low = middle
        else:
            high = middle
    return math.degrees((low+high)/2)


def fraction_at(position, start, end):
    if not all(v is not None and math.isfinite(float(v)) for v in (position, start, end)) or start == end:
        raise ValueError("Virtual actuator endpoints are missing or degenerate")
    value = (position-start)/(end-start)
    if not -1e-9 <= value <= 1+1e-9:
        raise ValueError("Prepared position is outside the configured working endpoints")
    return min(1., max(0., value))


class TeleopBridge(CommandState):
    """A CommandState that can also consume guarded, nine-channel previews."""

    def __init__(self, model, reference):
        super().__init__(model, reference)
        self.palm_indices = [model.joint(f"palm_joint{i}").qposadr[0] for i in range(1, 7)]

    def _check_palm(self, q, proposal, solution):
        # Reuse the workspace coordinates of the accepted candidate. Inverting
        # alpha1/2/3 again is ill-conditioned near the flat double root.
        a1, a3, _, _, t1, a2 = np.rad2deg(q[self.palm_indices])
        a1, a2 = -a1, -a2
        expected = (247 - 753/180*a3, 500 - 380/90.8*a2, 500 + 99/23.6*a1)
        requested = proposal["palm"]["requested_motor"]
        # The controller rounds the three candidate counts to four decimals,
        # and then to integer setpoints only after choosing the fixed branch.
        if (solution.get("required_branch") != "plus_acos"
                or not np.allclose([a2, a3, t1], solution["used_angles"], atol=1e-6, rtol=0.)
                or not np.allclose(expected, requested, atol=5.1e-5, rtol=0.)
                or [round(value) for value in requested] != [proposal["positions"][k] for k in PALM]):
            raise ValueError("Controller palm targets disagree with the closing_only plus_acos pose")
        return dict(arpha1=float(a1), arpha2=float(a2), arpha3=float(a3))

    def convert(self, proposal, solution, hardware_config):
        if proposal.get("hardware_enabled") is not False:
            raise ValueError("The simulation bridge accepts only non-hardware proposals")
        if proposal.get("fixed_branch") != "plus_acos":
            raise ValueError("Teleoperation requires the plus_acos branch")
        positions = proposal["positions"]
        specs = hardware_config.actuators
        fingers = {}
        for name, key, kind in FINGERS:
            spec = specs[name]
            fraction = fraction_at(positions[name], spec["open_position"], spec["closed_position"])
            fingers[key] = stroke_angle(kind, fraction)
        spec = specs["M4"]
        fraction = fraction_at(positions["M4"], spec["neutral_position"], spec["endpoint_position"])
        fingers["thumb_root"] = -25. - 108.5*fraction

        accepted = proposal["palm"]["accepted"]
        workspace = solution["workspace_input"] if accepted else dict(u1=0., u2=0., u3=0.)
        q, branches = command_pose(dict(palm=workspace, fingers=fingers), self.model,
                                   self.reference, self.q, palm_input="workspace")
        if accepted:
            palm = self._check_palm(q, proposal, solution)
        else:
            # A jump/no-solution hold affects the entire palm, never F1..5 or M4.
            q[self.palm_indices] = self.q[self.palm_indices]
            palm = self.command["palm"].copy()

        command = dict(palm=palm, fingers=fingers)
        controls = controls_from_command(command, self.model)
        if not np.isfinite(q).all() or not np.isfinite(controls).all():
            raise ValueError("Non-finite MuJoCo target")
        self.command, self.controls, self.q, self.branches = command, controls, q, branches
        return copy.deepcopy(command), q.copy()
