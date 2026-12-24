"""Manual source-degree Control/JSON input with dynamic contact and a free cube."""
import argparse
import copy
import json
from pathlib import Path
import time

import numpy as np

from .camera import set_hand_camera
from .control import EXAMPLE
from .interaction import InteractionWorld, scene_xml
from .paths import default_input_path


def demo_command(t):
    command = copy.deepcopy(EXAMPLE)
    command["fingers"]["middle"] = .17+min(1., max(0., (t-.3)/2.))*74.83
    return command


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--input", type=Path, help="Source-angle JSON; same format as the pose viewer")
    parser.add_argument("--config", type=Path, help="Override interaction.json")
    parser.add_argument("--headless", action="store_true")
    parser.add_argument("--seconds", type=float, default=3.)
    parser.add_argument("--demo", action="store_true", help="Explicit middle-finger contact demonstration")
    parser.add_argument("--show-collision", action="store_true")
    parser.add_argument("--export-scene", type=Path, help="Export a standalone XML with absolute mesh directory")
    args = parser.parse_args(argv)
    if not np.isfinite(args.seconds) or args.seconds <= 0:
        parser.error("--seconds must be finite and positive")
    config = json.loads(args.config.read_text()) if args.config else None
    world = InteractionWorld(config)
    if args.export_scene:
        args.export_scene.write_text(scene_xml(world.config)+"\n")
    filename = args.input or default_input_path("angles")
    content = None

    def update_input():
        nonlocal content
        current = filename.read_text()
        if current != content:
            content = current
            world.set_command(json.loads(current))

    if args.headless:
        try:
            if not args.demo:
                update_input()
            while world.data.time < args.seconds-1e-9:
                if args.demo:
                    world.set_command(demo_command(world.data.time))
                world.step(min(.02, args.seconds-world.data.time))
        except (ValueError, TypeError, KeyError, OSError, RuntimeError) as error:
            print(json.dumps({"valid": False, "error": str(error)}, ensure_ascii=False))
            return 2
        print(json.dumps(dict(valid=True, **world.report()), ensure_ascii=False, indent=2))
        return 0

    from mujoco import viewer
    print("Dynamic contact mode. Control inputs are source degrees. R resets the scene.")
    print("JSON:", filename)
    print("Collision bodies are approximate; mass, friction and drives are not calibrated.")
    reset_requested = False

    def key_callback(key):
        nonlocal reset_requested
        if key in (ord("R"), ord("r")):
            reset_requested = True

    with viewer.launch_passive(world.model, world.data, key_callback=key_callback) as view:
        set_hand_camera(view.cam, interaction=True)
        view.opt.geomgroup[3] = int(args.show_collision)
        while view.is_running():
            started = time.monotonic()
            with view.lock():
                if reset_requested:
                    world.reset()
                    reset_requested = False
                try:
                    if args.demo:
                        world.set_command(demo_command(world.data.time))
                    else:
                        update_input()
                        if not np.array_equal(world.data.ctrl, world.state.controls):
                            world.set_controls(world.data.ctrl.copy())
                except (ValueError, TypeError, KeyError, OSError) as error:
                    world.data.ctrl[:] = world.state.controls
                    print("Rejected input; holding previous target:", error)
                world.step(1/30)
            view.sync()
            time.sleep(max(0., 1/30-(time.monotonic()-started)))
    return 0
