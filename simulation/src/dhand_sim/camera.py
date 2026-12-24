"""Consistent oblique views for the hand and the tabletop scene."""


def set_hand_camera(camera, *, interaction=False):
    # Look past the support to see the cube when the fingers close.
    camera.azimuth = 40. if interaction else 135.
    camera.elevation = -20.
    camera.distance = .52
    camera.lookat[:] = [0., -.033 if interaction else -.045, .038]
