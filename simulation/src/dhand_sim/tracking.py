"""World-space wrist and head tracking, independent of finger mapping and hardware."""
import math

import mujoco
import numpy as np


def rigid_pose(value):
    """Reject tracking sentinels and reflections, tolerate float32 sensor noise."""
    if value is None:
        return None
    t = np.asarray(value, dtype=float)
    if (t.shape != (4, 4) or not np.isfinite(t).all()
            or not np.allclose(t[3], [0, 0, 0, 1], atol=1e-5)):
        return None
    r = t[:3, :3]
    if np.linalg.det(r) <= 0 or not np.allclose(r.T @ r, np.eye(3), atol=2e-3):
        return None
    # Work with an orthogonal basis even when the input was rounded.
    u, _, vt = np.linalg.svd(r)
    return t[:3, 3].copy(), u @ vt


def heading_basis(head):
    """Rotate the initial horizontal gaze onto +Y without tilting world gravity."""
    if head is not None:
        x, y = head[1][:2, 1]
        length = np.hypot(x, y)
        if length > 1e-3:
            x, y = x / length, y / length
            return np.array([[y, -x, 0.], [x, y, 0.], [0., 0., 1.]])
    return np.eye(3)


class TrackedTarget:
    """Track deltas relative to the first valid sample, or the held pose after loss."""

    def __init__(self, model, data, name):
        self.index = int(model.body(name).mocapid[0])
        if self.index < 0:
            raise ValueError(f"{name} is not a mocap target")
        self.position = data.mocap_pos[self.index]
        self.quaternion = data.mocap_quat[self.index]
        self.reference = None
        self.last = None
        self.valid = self.rebased = self.invalid = 0
        self.initial = self.position.copy()
        self.initial_quat = self.quaternion.copy()
        self.max_travel = 0.
        self.max_angle = 0.

    def apply(self, pose, now, basis, timeout, *, scale=1., rotate=True):
        if pose is None:
            self.invalid += 1
            return
        if self.last is not None and now <= self.last:
            return
        if self.last is None or now - self.last >= timeout:
            self.rebased += int(self.last is not None)
            self.reference = pose
            self.anchor = self.position.copy()
            self.orientation = np.empty(9)
            mujoco.mju_quat2Mat(self.orientation, self.quaternion)
        p0, r0 = self.reference
        p, r = pose
        self.position[:] = self.anchor + scale * (basis @ (p - p0))
        if rotate:
            rotation = basis @ r @ r0.T @ basis.T @ self.orientation.reshape(3, 3)
            q = np.empty(4)
            mujoco.mju_mat2Quat(q, rotation.ravel())
            self.quaternion[:] = -q if q @ self.quaternion < 0 else q
            dot = abs(self.initial_quat @ self.quaternion)
            self.max_angle = max(self.max_angle, math.degrees(2 * math.acos(min(1., dot))))
        self.max_travel = max(self.max_travel, float(np.linalg.norm(self.position - self.initial)))
        self.last = now
        self.valid += 1

    def report(self):
        return dict(valid_frames=self.valid, invalid_frames=self.invalid,
                    reanchors=self.rebased, max_displacement_m=self.max_travel,
                    max_rotation_deg=self.max_angle)


class OperatorTracking:
    """Use the same room-to-scene axes for the hand and eye throughout the run."""

    def __init__(self, model, data, *, mode, scale, timeout, first_person, interaction):
        self.mode, self.scale, self.timeout = mode, scale, timeout
        self.wrist = TrackedTarget(model, data, "wrist_target" if interaction else "palm_base")
        self.head = TrackedTarget(model, data, "operator_head") if first_person else None
        self.basis = None

    def update(self, frame, now):
        # avp_stream 2.51 HandData has already composed wrist @ local joints
        # and converted Y-up to Z-up. NPZ contains these same world transforms.
        wrist = rigid_pose(frame.transforms[0])
        head = rigid_pose(getattr(frame, "head", None)) if self.head else None
        if self.basis is None:
            self.basis = heading_basis(head)
        self.wrist.apply(wrist, now, self.basis, self.timeout,
                         scale=self.scale, rotate=self.mode == "pose")
        if self.head:
            # A hand-only dropout must not recenter the view. Replay may lack
            # the intermediate head-only packets that were displayed live.
            self.head.apply(head, now, self.basis, math.inf)

    def head_only(self, sample):
        if self.head and sample is not None and self.basis is not None:
            now, head = sample
            self.head.apply(rigid_pose(head), now, self.basis, math.inf)

    def report(self):
        out = dict(mode=self.mode, scale=self.scale, **self.wrist.report())
        if self.head:
            out["head"] = self.head.report()
        return out
