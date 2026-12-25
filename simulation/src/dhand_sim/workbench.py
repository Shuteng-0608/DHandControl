"""Optional operator view built into a runtime copy of the MuJoCo scene."""
import math
import xml.etree.ElementTree as ET


CAMERA = "first_person"


def numbers(values):
    return " ".join(format(float(value), ".15g") for value in values)


def add_moving_base(root):
    """Let forces act on the hand. Only the tracking target is kinematic."""
    world = root.find("worldbody")
    palm = world.find("body[@name='palm_base']")
    ET.SubElement(palm, "freejoint", name="wrist_free")
    ET.SubElement(world, "body", name="wrist_target", mocap="true")
    ET.SubElement(root.find("equality"), "weld", name="wrist_drive", body1="palm_base",
                  body2="wrist_target", relpose="0 0 0 1 0 0 0",
                  solref="0.014 1", solimp="0.97 0.99 0.001", torquescale="1")
    # The new root precedes the 21 hinge coordinates and the original free cube.
    key = root.find("keyframe/key")
    key.set("qpos", "0 0 0 1 0 0 0 " + key.get("qpos"))


def add_workbench(root, config):
    """First-person perspective, a gridded work mat and a second physical stand."""
    world = root.find("worldbody")
    floor = config["ground_z_m"]
    ET.SubElement(root.find("asset"), "texture", type="skybox", builtin="gradient",
                  width="256", height="256", rgb1=".34 .47 .56", rgb2=".14 .21 .25")
    top = config["support"]["pos_m"][2] + config["support"]["half_size_m"][2]
    target_x, target_y = -.245, -.055
    # MuJoCo cameras look down local -Z. The SDK's world is already Z-up.
    pitch = math.radians(64.) / 2
    eye = ET.SubElement(world, "body", name="operator_head", mocap="true",
                        pos="-.086 -.425 .30", quat=numbers([math.cos(pitch), math.sin(pitch), 0, 0]))
    ET.SubElement(eye, "camera", name=CAMERA, fovy="58")
    ET.SubElement(root.find("visual"), "headlight", ambient=".39 .40 .43",
                  diffuse=".42 .42 .42", specular=".17 .17 .17")
    ET.SubElement(root.find("visual"), "map", znear=".005", zfar="12", shadowscale=".72")
    ET.SubElement(root.find("visual"), "quality", shadowsize="2048", offsamples="4")
    light = world.find("light")
    light.attrib.update(pos="-.35 -.22 .85", dir=".3 .2 -1", cutoff="48",
                        diffuse=".76 .71 .63", specular=".25 .23 .21", castshadow="true")
    ET.SubElement(world, "light", pos=".46 .25 .55", dir="-.7 -.3 -1",
                  diffuse=".20 .28 .37", specular=".2 .2 .2", castshadow="false")
    # All trim and markings are visual only. Only the stands and the table
    # participate in addition to the original hand proxies and free object.
    def box(pos, size, color, **kw):
        ET.SubElement(world, "geom", type="box", pos=numbers(pos), size=numbers(size),
                      rgba=color + " 1", contype="0", conaffinity="0", **kw)

    mat = ".115 .196 .235"
    grid = ".18 .28 .32"
    edge = ".10 .15 .19"
    metal = ".38 .46 .50"
    teal = ".12 .78 .65"
    orange = "1 .47 .08"
    ground = world.find("geom[@name='ground']")
    ground.set("rgba", ".51 .38 .26 1")
    ground.set("size", "1.5 1.5 .02")
    box((-.08, .02, floor - .002), (.5, .33, .0021), mat)
    for i in range(-9, 10):
        box((i*.05-.08, .02, floor+.0002), (.00032, .317, .00006), grid)
    for i in range(-6, 7):
        box((-.08, i*.05+.02, floor+.0002), (.487, .00032, .00006), grid)
    for y in (-.30, .34):
        box((-.08, y, floor+.0003), (.49, .001, .00008), metal)
    for x in (-.57, .41):
        box((x, .02, floor+.0003), (.001, .32, .00008), metal)
    for i in range(-40, 41):
        length = .009 if i % 5 == 0 else .004
        box((-.08 + i*.01, -.21 + length/2, floor+.0004),
            (.00045, length/2, .0001), metal)

    # Raised contact surfaces have the same top height, so the same grasp
    # can be used at either site. A ring marks the landing area.
    stand = world.find("geom[@name='support']")
    stand.set("rgba", ".32 .39 .44 1")
    dest = ET.SubElement(world, "geom", dict(stand.attrib))
    dest.attrib.update(name="landing_stand",
                       pos=numbers([target_x, target_y, (top + floor)/2]),
                       size=numbers([.045, .045, (top - floor)/2]), rgba=".14 .31 .34 1")
    x0, y0, _ = config["support"]["pos_m"]
    # The stock support is suspended above its plane. Extend it to the mat.
    stand.set("pos", numbers([x0, y0, (top+floor)/2]))
    stand.set("size", numbers([*config["support"]["half_size_m"][:2], (top-floor)/2]))
    for x, y, half, accent in ((x0, y0, config["support"]["half_size_m"][0], orange),
                               (target_x, target_y, .045, teal)):
        box((x, y, floor+.003), (half+.008, half+.008, .003), edge)
        box((x, y, top-.011), (half+.0003, half+.0003, .0024), accent)
        box((x, y, top-.004), (half+.0004, half+.0004, .003), edge)
        for sign in (-1, 1):
            box((x + sign*(half-.0045), y-half-.0001, (top+floor)/2-.002),
                (.0014, .00015, (top-floor)*.385), edge)
            box((x, y+sign*(half-.004), top+.0001), (half-.003, .001, .0001), accent)
            box((x+sign*(half-.004), y, top+.0001), (.001, half-.003, .0001), accent)
    ET.SubElement(world, "geom", type="cylinder", pos=numbers([target_x, target_y, top+.0002]),
                  size=".015 .0001", rgba=teal+" 1", contype="0", conaffinity="0")
    world.find(".//geom[@name='test_object_geom']").set("rgba", "1 .48 .055 1")

    # A stationary perimeter makes head motion visible even with a still hand.
    box((-.08, .53, .38), (1.4, .025, .85), ".55 .63 .67")
    box((-.08, .493, .085), (1.3, .012, .175), ".24 .32 .37")
    for x in (-.985, -.68, -.375, -.08, .215, .52, .825):
        box((x, .478, .085), (.15, .004, .17), ".30 .39 .44")
        box((x, .472, -.016), (.121, .002, .006), edge)
    box((-.08, .466, .255), (1.3, .022, .011), edge)
    box((-.08, .443, .249), (1.25, .002, .002), ".89 .93 .86")
    box((-.08, .452, floor+.013), (1.3, .023, .013), edge)
    for x in (-1.12, .96):
        box((x, -.38, .53), (.018, .91, .87), ".47 .55 .60")
        box((x, -.38, .10), (.034, .91, .16), ".24 .33 .38")
    box((-.08, -1.29, .53), (1.1, .02, .87), ".44 .52 .55")
