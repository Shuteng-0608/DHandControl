"""Source-angle conversion, palm closure and control-array mapping."""
import copy
import math
from functools import lru_cache
from numbers import Real
import numpy as np
from .kinematics.finger import finger_angles

from .kinematics.palm import MH6PalmSolver
from .kinematics.inward import (InwardPalmWorkspace, CLOSING_MOTOR_LIMITS,
                                FLAT_ANGLE_DEG, root_branch)

EXAMPLE={
    'palm':{'arpha1':0.0,'arpha2':0.0,'arpha3':0.0},
    'fingers':{'index':.17,'middle':.17,'ring':.17,'little':.17,
               'thumb_root':-25.0,'thumb_bend':9.44}}

# Historical motor commands are rounded to four decimals. The corresponding
# angular boundary uncertainty is about 1e-5 degrees.
ANGLE_EPS_DEG=1e-4

SLIDER_FIELDS={
    'palm_drive1':('palm','arpha1',-23.6,0.0),
    'palm_drive2':('palm','arpha3',-180,0.0),
    'palm_drive6':('palm','arpha2',0.0,90.8),
    'ind_drive':('fingers','index',.17,84),
    'mid_drive':('fingers','middle',.17,84),
    'rin_drive':('fingers','ring',.17,84),
    'lit_drive':('fingers','little',.17,84),
    'thu_drive':('fingers','thumb_bend',9.44,82.27),
    'thumb_root_drive':('fingers','thumb_root',-133.5,-25),
}

# In workspace mode the palm channels are generalized inputs, not motor angles.
# Keep their actuator names so existing viewer layouts remain usable.
WORKSPACE_SLIDER_FIELDS=dict(SLIDER_FIELDS, **{
    'palm_drive6':('palm','u1',0.0,1.0),
    'palm_drive2':('palm','u2',0.0,1.0),
    'palm_drive1':('palm','u3',0.0,1.0),
})


def slider_fields(palm_input):
    if palm_input not in {'angles','workspace'}:
        raise ValueError('palm_input must be angles or workspace')
    return WORKSPACE_SLIDER_FIELDS if palm_input=='workspace' else SLIDER_FIELDS


def controls_from_command(command,model,palm_input='angles'):
    return np.array([command[group][key]
                     for group,key,_,_ in
                     (slider_fields(palm_input)[model.actuator(i).name] for i in range(model.nu))],dtype=float)


def command_from_controls(values,model,palm_input='angles'):
    if np.shape(values)!=(model.nu,) or not np.isfinite(values).all():
        raise ValueError('Control values must be nine finite numbers')
    command={'palm':{},'fingers':{}}
    for i,value in enumerate(values):
        group,key,_,_=slider_fields(palm_input)[model.actuator(i).name]
        command[group][key]=float(value)
    return command


def check_angle(name,value,lo,hi):
    value=float(value)
    if not math.isfinite(value) or value < lo-ANGLE_EPS_DEG or value > hi+ANGLE_EPS_DEG:
        raise ValueError(f'{name} must be in [{lo}, {hi}] degrees')
    return value


@lru_cache(maxsize=1)
def inward_workspace():
    return InwardPalmWorkspace(MH6PalmSolver(), CLOSING_MOTOR_LIMITS)


def check_palm_angle(name, value, lo, hi):
    if isinstance(value, bool) or not isinstance(value, Real):
        raise ValueError(f'{name} must be a finite angle in [{lo}, {hi}] degrees')
    value = float(value)
    if not math.isfinite(value) or not lo-1e-9 <= value <= hi+1e-9:
        raise ValueError(f'{name} is outside closing_only [{lo}, {hi}] degrees')
    return min(hi, max(lo, value))  # Endpoint floating-point roundoff only.


def model_palm_angles(a1, a2, a3, t1, t2, t3, previous):
    q = np.deg2rad([-a1, a3, t3, t2, t1, -a2])
    # Only unwrap equivalent turns. Never use history to select another root.
    q[[2, 3]] = (q[[2, 3]]+math.pi) % (2*math.pi)-math.pi
    if previous is not None:
        q[[2, 3]] += 2*math.pi*np.round((previous[[2, 3]]-q[[2, 3]])/(2*math.pi))
    return q


def solve_palm(palm, previous=None):
    """Direct motor angles, validated against the fixed inward workspace."""
    if set(palm) != {'arpha1', 'arpha2', 'arpha3'}:
        raise ValueError('palm requires exactly arpha1, arpha2, arpha3')
    a1 = check_palm_angle('arpha1', palm['arpha1'], -23.6, 0.)
    a2 = check_palm_angle('arpha2', palm['arpha2'], 0., 90.8)
    a3 = check_palm_angle('arpha3', palm['arpha3'], -180., 0.)
    if max(abs(a1), abs(a2), abs(a3)) <= FLAT_ANGLE_DEG:
        return np.zeros(6), 1
    workspace = inward_workspace()
    solver = workspace.solver
    R1 = solver.RyRz(80, a2)
    R5 = solver.RyRz(20, a3)
    R6 = solver.RyRz(225, a1)
    N = solver.RyRz(80, 0) @ R1.T @ (R5@R6).T
    value = (solver.C80*solver.C35-N[2, 2])/(solver.S80*solver.S35)
    if abs(value) > 1+1e-10:
        raise ValueError('Palm motor angles cannot close the spherical linkage')
    solutions = []
    for t2 in [math.acos(float(np.clip(value, -1, 1))), -math.acos(float(np.clip(value, -1, 1)))]:
        t2deg = math.degrees(t2)
        w = solver.RyRz(80, 0) @ solver.RyRz(0, t2deg) @ solver.RyRz(35, 0)[:, 2]
        if math.hypot(w[0], w[1]) < 1e-12:
            continue
        t1 = math.atan2(N[1, 2], N[0, 2])-math.atan2(w[1], w[0])
        t1deg = (math.degrees(t1)+180) % 360-180
        if not -23.7-1e-6 <= t1deg <= 1e-6:
            continue
        K = solver.RyRz(-35, 0) @ solver.RyRz(0, -t2deg) @ solver.RyRz(-80, 0) @ solver.RyRz(0, -t1deg) @ N
        t3deg = math.degrees(math.atan2(K[1, 0], K[0, 0])) % 360
        if root_branch(solver, a3, t3deg) != 'plus_acos':
            continue
        loop = R1 @ solver.RyRz(-80, t1deg) @ solver.RyRz(80, t2deg) @ solver.RyRz(35, t3deg) @ R5 @ R6
        if np.max(abs(loop-np.eye(3))) > 1e-9:
            continue
        try:
            workspace.validate_angles(a2, a3, t1deg)
        except ValueError:
            continue
        q = model_palm_angles(a1, a2, a3, t1deg, t2deg, t3deg, previous)
        if not any(np.max(abs(q-old)) < 1e-8 for old in solutions):
            solutions.append(q)
    if not solutions:
        raise ValueError('No plus_acos pose lies in the closing_only workspace; hold previous pose')
    reference = np.zeros(6) if previous is None else previous
    return min(solutions, key=lambda q: np.linalg.norm(q-reference)), 1


def solve_workspace_palm(palm, previous=None, branch='plus_acos'):
    """oneway closing_only (u1,u2,u3)=(grasp,thumb,lateral), fixed assembly."""
    if set(palm) != {'u1', 'u2', 'u3'}:
        raise ValueError('workspace palm requires exactly u1, u2, u3 in [0,1]')
    if branch != 'plus_acos':
        raise ValueError('closing_only permits only the plus_acos assembly branch')
    workspace = inward_workspace()
    a2, a3, t1 = workspace.map(*(palm[k] for k in ('u1', 'u2', 'u3')))[0]
    if a2 == 0. and a3 == 0. and t1 == 0.:
        return np.zeros(6), 1
    for t2, t3, a1, rotation_error, _ in workspace.solver.solve_remaining(a2, a3, t1):
        if root_branch(workspace.solver, a3, t3) != branch:
            continue
        if not -23.6-1e-9 <= a1 <= 1e-9 or rotation_error > 1e-9:
            continue
        return model_palm_angles(a1, a2, a3, t1, t2, t3, previous), 1
    raise ValueError('The closing_only plus_acos branch is unavailable; hold previous pose')


def command_pose(command,model,report,previous,palm_input='angles',workspace_branch='plus_acos'):
    slider_fields(palm_input)  # Validate the input contract before solving.
    if workspace_branch != 'plus_acos':
        raise ValueError('closing_only permits only the plus_acos assembly branch')
    if set(command) != {'palm','fingers'}:
        raise ValueError('Command requires exactly palm and fingers')
    fingers=command['fingers']
    required={'index','middle','ring','little','thumb_root','thumb_bend'}
    if set(fingers) != required:
        raise ValueError('fingers requires '+', '.join(sorted(required)))
    q=np.zeros(model.nq)
    palm_old=np.array([previous[model.joint(f'palm_joint{i}').qposadr[0]] for i in range(1,7)])
    palm,branches=(solve_workspace_palm(command['palm'],palm_old,workspace_branch)
                   if palm_input=='workspace' else solve_palm(command['palm'],palm_old))
    for i,value in enumerate(palm,1):q[model.joint(f'palm_joint{i}').qposadr[0]]=value
    for prefix,kind,key in [('ind','common','index'),('mid','common','middle'),('rin','common','ring'),('lit','little','little'),('thu','thumb','thumb_bend')]:
        lo,hi=(9.44,82.27) if kind=='thumb' else (.17,84)
        theta=math.radians(check_angle(key,fingers[key],lo,hi))
        angles=finger_angles(kind,theta)[1:]
        delta=angles-np.array(report['fits'][kind]['reference_angles_rad'])
        start=2 if kind=='thumb' else 1
        for index,value in enumerate(delta,start):q[model.joint(f'{prefix}_joint{index}').qposadr[0]]=value
    root_reference=float(report['coordinate_reference']['thumb_root_zero_source_deg'])
    q[model.joint('thu_joint1').qposadr[0]]=math.radians(
        check_angle('thumb_root',fingers['thumb_root'],-133.5,-25)-root_reference)
    return q,branches


class CommandState:
    """Transactional pose updates shared by JSON and native Control edits."""

    def __init__(self, model, reference, palm_input='angles', branch='plus_acos'):
        if branch != 'plus_acos':
            raise ValueError('closing_only permits only plus_acos')
        self.model, self.reference = model, reference
        self.palm_input, self.branch = palm_input, branch
        self.q = model.key_qpos[0].copy()
        initial = copy.deepcopy(EXAMPLE)
        if palm_input == 'workspace':
            initial['palm'] = {'u1': 0., 'u2': 0., 'u3': 0.}
        self.accept(initial)

    def accept(self, command):
        q, branches = command_pose(command, self.model, self.reference, self.q,
                                   self.palm_input, self.branch)
        controls = controls_from_command(command, self.model, self.palm_input)
        if not np.isfinite(q).all():
            raise ValueError('Pose contains nonfinite joint angles')
        self.command = copy.deepcopy(command)
        self.q, self.controls, self.branches = q, controls, branches

    def accept_controls(self, controls):
        self.accept(command_from_controls(controls, self.model, self.palm_input))
