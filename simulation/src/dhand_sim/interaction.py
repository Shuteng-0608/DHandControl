"""Dynamic contact scene derived from the reference hand, with degree controls."""
import copy
import json
import math
import xml.etree.ElementTree as ET

import mujoco
import numpy as np

from .control import CommandState, SLIDER_FIELDS
from .paths import model_path, reference_path, resource_root
from .workbench import add_moving_base, add_workbench


def numbers(values):
    return " ".join(format(float(value), ".15g") for value in values)


def scene_xml(config=None, absolute_meshdir=True, *, moving_base=False, first_person=False):
    """Keep native mechanics; add primitive colliders, a support and a free cube."""
    config = config or json.loads((resource_root()/"config/interaction.json").read_text())
    if first_person:
        # Leave space for the hand at its origin. The object starts 10 cm
        # to the left of the original grasp, between the hand and landing pad.
        config = copy.deepcopy(config)
        for name in ("object", "support"):
            config[name]["pos_m"][0] -= .10
    root = ET.parse(model_path()).getroot()
    root.set("model", "metamorphic_hand_contact")
    if absolute_meshdir:
        root.find("compiler").set("meshdir", str(model_path().parent/"meshes"))
    root.find("option").set("gravity", numbers(config["gravity_m_s2"]))
    root.find("option").set("timestep", str(config["timestep_s"]))
    root.find("option").set("cone", "elliptic")
    root.find("option").set("iterations", "100")
    for geom in root.iter("geom"):
        geom.set("contype", "0")
        geom.set("conaffinity", "0")
    bodies = {body.get("name"): body for body in root.iter("body")}
    for spec in config["collision_geoms"]:
        attrs = dict(name="collision_"+spec["body"], type=spec["type"],
                     size=numbers(spec["size"]), group="3", rgba="0.1 0.75 1 0.3",
                     density="0", contype="1", conaffinity=str(2 | (1 if config["self_collision"] else 0)
                         | (4 if config["hand_environment_collision"] else 0)),
                     friction=numbers(config["friction"]), solref=numbers(config["solref"]),
                     solimp=numbers(config["solimp"]), condim="4")
        attrs["fromto" if "fromto" in spec else "pos"] = numbers(spec.get("fromto", spec.get("pos")))
        ET.SubElement(bodies[spec["body"]], "geom", attrs)
    # The commanded inward assembly uses the negative theta_C2 root. This is
    # a software branch boundary, not a newly measured mechanical end stop.
    joint = next(j for j in root.iter("joint") if j.get("name") == "palm_joint4")
    joint.set("limited", "true")
    joint.set("range", numbers([-math.pi, 0]))
    joint.set("solreflimit", "0.001 1")
    joint.set("solimplimit", "0.99 0.999 0.0001")
    world = root.find("worldbody")
    shared = dict(contype="4", conaffinity="3", friction=numbers(config["friction"]),
                  solref=numbers(config["solref"]), solimp=numbers(config["solimp"]), condim="4")
    ET.SubElement(world, "geom", dict(shared, name="ground", type="plane",
        pos=numbers([0, 0, config["ground_z_m"]]), size="0.35 0.35 0.02", rgba="0.3 0.34 0.4 1"))
    support = config["support"]
    ET.SubElement(world, "geom", dict(shared, name="support", type="box",
        pos=numbers(support["pos_m"]), size=numbers(support["half_size_m"]), rgba="0.4 0.45 0.5 1"))
    obj = config["object"]
    body = ET.SubElement(world, "body", name="test_object", pos=numbers(obj["pos_m"]))
    ET.SubElement(body, "freejoint", name="object_free")
    ET.SubElement(body, "geom", name="test_object_geom", type="box", size=numbers(obj["half_size_m"]),
        mass=str(obj["mass_kg"]), rgba="0.95 0.65 0.12 1", contype="2", conaffinity="5",
        condim="4", friction=numbers(config["friction"]), solref=numbers(config["solref"]),
        solimp=numbers(config["solimp"]))

    # Affine transmissions expose source degrees in native Control without
    # ever changing ctrl units while mj_step runs. Effective joint kp/kv and
    # torque ceilings remain those of the reference radian actuators.
    ref = json.loads(reference_path().read_text())
    offsets = {"ind_drive": .17, "mid_drive": .17, "rin_drive": .17, "lit_drive": .17,
               "thu_drive": 9.44, "thumb_root_drive": ref["coordinate_reference"]["thumb_root_zero_source_deg"]}
    actuator = root.find("actuator")
    for old in list(actuator):
        name = old.get("name")
        gear = (-1 if name in ("palm_drive1", "palm_drive6") else 1)*180/math.pi
        kp, kv = float(old.get("kp")), float(old.get("kv"))
        gain, damping = kp/gear**2, kv/gear**2
        lo, hi = SLIDER_FIELDS[name][2:]
        forces = sorted(float(x)/gear for x in old.get("forcerange").split())
        attrs = dict(name=name, joint=old.get("joint"), gear=str(gear),
            gaintype="fixed", biastype="affine", gainprm=str(gain),
            biasprm=numbers([-gain*offsets.get(name, 0), -gain, -damping]),
            ctrllimited="true", ctrlrange=numbers([lo, hi]), forcelimited="true", forcerange=numbers(forces))
        actuator.remove(old)
        ET.SubElement(actuator, "general", attrs)
    from .control import EXAMPLE, controls_from_command
    reference_model = mujoco.MjModel.from_xml_path(str(model_path()))
    controls = controls_from_command(EXAMPLE, reference_model)
    key = root.find("keyframe/key")
    key.set("qpos", key.get("qpos")+" "+numbers([*obj["pos_m"], 1, 0, 0, 0]))
    key.set("ctrl", numbers(controls))
    if moving_base or first_person:
        add_moving_base(root)
    if first_person:
        add_workbench(root, config)
    ET.indent(root, space="  ")
    return ET.tostring(root, encoding="unicode")


class InteractionWorld:
    """Real dynamics: commands drive actuators; joint positions are not reset."""
    def __init__(self, config=None, *, state_factory=CommandState, moving_base=False, first_person=False):
        self.config = copy.deepcopy(config or json.loads((resource_root()/"config/interaction.json").read_text()))
        self.model = mujoco.MjModel.from_xml_string(
            scene_xml(self.config, moving_base=moving_base, first_person=first_person))
        self.data = mujoco.MjData(self.model)
        reference_model = mujoco.MjModel.from_xml_path(str(model_path()))
        self.state = state_factory(reference_model, json.loads(reference_path().read_text()))
        self.object_id = self.model.body("test_object").id
        self.landing_pair = ({self.model.geom("test_object_geom").id, self.model.geom("landing_stand").id}
                             if first_person else None)
        self.max_contact_force = 0.
        self.hand_object_contacts_seen = 0
        self.reset()

    def reset(self):
        from .control import EXAMPLE
        self.state.accept(EXAMPLE)
        mujoco.mj_resetDataKeyframe(self.model, self.data, 0)
        self.data.ctrl[:] = self.state.controls
        self.max_contact_force = 0.
        self.hand_object_contacts_seen = 0
        self._step_remainder = 0.
        mujoco.mj_forward(self.model, self.data)

    def set_command(self, command):
        self.state.accept(command)
        self.data.ctrl[:] = self.state.controls

    def set_controls(self, controls):
        self.state.accept_controls(controls)
        self.data.ctrl[:] = self.state.controls

    def step(self, duration=.03):
        duration = float(duration)
        if not math.isfinite(duration) or duration < 0:
            raise ValueError("Physics duration must be finite and nonnegative")
        self._step_remainder += duration/self.model.opt.timestep
        steps = int(self._step_remainder+1e-9)
        self._step_remainder = max(0., self._step_remainder-steps)
        self.data.ctrl[:] = self.state.controls
        for _ in range(steps):
            mujoco.mj_step(self.model, self.data)
            for i, contact in enumerate(self.data.contact):
                bodies = {int(self.model.geom_bodyid[contact.geom1]), int(self.model.geom_bodyid[contact.geom2])}
                if self.object_id in bodies and any(b not in (0, self.object_id) for b in bodies):
                    self.hand_object_contacts_seen += 1
                    force = np.empty(6)
                    mujoco.mj_contactForce(self.model, self.data, i, force)
                    self.max_contact_force = max(self.max_contact_force, float(force[0]))
        if not np.isfinite(self.data.qpos).all() or not np.isfinite(self.data.qvel).all():
            raise RuntimeError("Interaction physics produced nonfinite state")
        for warning in (mujoco.mjtWarning.mjWARN_BADQPOS, mujoco.mjtWarning.mjWARN_BADQVEL,
                        mujoco.mjtWarning.mjWARN_BADQACC):
            if self.data.warning[warning].number:
                raise RuntimeError("MuJoCo reported an unstable interaction state")

    def object_on_landing_stand(self):
        return self.landing_pair is not None and any(
            {contact.geom1, contact.geom2} == self.landing_pair for contact in self.data.contact)

    def report(self):
        joint_angles = {self.model.joint(i).name: float(np.degrees(self.data.qpos[self.model.jnt_qposadr[i]]))
                        for i in range(self.model.njnt) if self.model.jnt_type[i] == mujoco.mjtJoint.mjJNT_HINGE}
        return {**({"object_on_landing_stand": self.object_on_landing_stand()} if self.landing_pair else {}),
                "mode": "dynamic_contact", "time_s": float(self.data.time),
                "collision_proxies": len(self.config["collision_geoms"]),
                "self_collision": self.config["self_collision"], "contacts_now": int(self.data.ncon),
                "hand_object_contact_samples": self.hand_object_contacts_seen,
                "maximum_hand_object_normal_force_N": self.max_contact_force,
                "object_position_m": self.data.xpos[self.object_id].tolist(),
                "command_source_angles": self.state.command,
                "measured_model_joint_degrees": joint_angles,
                "warnings": [int(w.number) for w in self.data.warning],
                "parameter_status": self.config["status"]}
