"""First-person MuJoCo pixels for the existing avp_stream WebRTC connection."""

import mujoco
import numpy as np

from .workbench import CAMERA


class AvpVideo:
    """Own GL on the simulation thread. The SDK callback only reads complete BGR frames."""

    WIDTH = 960
    HEIGHT = 540
    FPS = 30

    def __init__(self, model, show_collision=False):
        self.renderer = mujoco.Renderer(model, width=self.WIDTH, height=self.HEIGHT)
        self.option = mujoco.MjvOption()
        self.option.geomgroup[3] = int(show_collision)
        self.latest = None
        self.rendered = self.requested = 0

    def render(self, data):
        self.renderer.update_scene(data, camera=CAMERA, scene_option=self.option)
        rgb = self.renderer.render()
        # Do not share a mutable MuJoCo framebuffer with the encoder thread.
        self.latest = np.ascontiguousarray(rgb[:, :, ::-1])
        self.rendered += 1

    def frame(self, blank):
        self.requested += 1
        return self.latest if self.latest is not None else blank

    def start(self, streamer, data):
        self.render(data)
        streamer.register_frame_callback(self.frame)
        streamer.configure_video(device=None, size=f"{self.WIDTH}x{self.HEIGHT}",
                                 fps=self.FPS, stereo=False)
        if not streamer.start_webrtc(blocking=False):
            raise RuntimeError("Could not start AVP WebRTC video")
        print(f"AVP video ready: {self.WIDTH}x{self.HEIGHT} @ {self.FPS} Hz, "
              "mono first-person view. Waiting for a receiver.", flush=True)

    def close(self):
        self.renderer.close()
        self.latest = None
