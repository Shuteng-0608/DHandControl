"""Locate checkout or installed resources without archive/sibling dependencies."""
from pathlib import Path
import os
import site
import sys

SHARE_NAME = "dhand_sim"


def checkout_root():
    candidate = Path(__file__).resolve().parents[2]
    if (candidate / "pyproject.toml").is_file() and (
        candidate / "models/metamorphic_hand/coupled_hand.xml"
    ).is_file():
        return candidate
    return None


def resource_root():
    checkout = checkout_root()
    if checkout is not None:
        return checkout
    candidates = [
        Path(sys.prefix) / "share" / SHARE_NAME,
        Path(__file__).resolve().parents[1] / "share" / SHARE_NAME,
        Path(site.USER_BASE) / "share" / SHARE_NAME,
    ]
    for candidate in candidates:
        if (candidate / "models/metamorphic_hand/coupled_hand.xml").is_file():
            return candidate
    raise FileNotFoundError("dhand-sim model resources are missing; reinstall the project")


def model_path():
    return resource_root() / "models/metamorphic_hand/coupled_hand.xml"


def reference_path():
    return resource_root() / "config/kinematics_reference.json"


def default_input_path(palm_input="angles"):
    checkout = checkout_root()
    filename = "workspace_example.json" if palm_input == "workspace" else "active_angles.json"
    if checkout is not None:
        return checkout / "config" / filename
    # Installed package data is read-only; live inputs use the user config directory.
    user_root = Path(os.environ.get("XDG_CONFIG_HOME", Path.home() / ".config"))
    return user_root / SHARE_NAME / filename


def default_input_template(palm_input="angles"):
    filename = "workspace_example.json" if palm_input == "workspace" else "active_angles.json"
    return resource_root() / "config" / filename
