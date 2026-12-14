"""GearBox_3to1: 12T input driving a 36T output between two 1x11 beams.

Shafts run along Z. Input at X = -60, output at X = 0; the rear face (Z = -30) is flat so the
box can be pinned flush against another module.
"""

from brickagent import spin

from .model import Model, Motion, turn

INPUT_X, OUTPUT_X = -60, 0
PLATE = turn(z="+X", y="+Z")  # beam along X, holes along Z
ALONG = turn(x="+Z", y="+Y")  # pins and axles along Z
HALF_TOOTH = 5  # degrees; puts a 36T gap where the 12T tooth points


def build() -> Model:
    m = Model("GearBox_3to1", "SPIKE Prime 3:1 Torque Gearbox")
    about = lambda deg: spin((0, 0, 1), deg)

    back = m.root("32525", (0, 0, -20), PLATE)
    ties = [m.join("6558", back, (x, 0, 0), ALONG) for x in (-100, 60, 100)]
    m.join("32523", ties[0], (-100, 0, 0), turn(z="+Y", y="+Z"))
    m.join("32523", ties[1], (80, 0, 0), PLATE)
    m.step()

    shafts = {}
    for x, gear, deg in ((INPUT_X, "32270", 0), (OUTPUT_X, "32498", HALF_TOOTH)):
        axle = m.join("32073", back, (x, 0, 20), about(deg) @ ALONG)
        shafts[gear] = axle, m.join(gear, axle, (x, 0, 0), about(deg)), deg
    m.meshes.append((shafts["32270"][1], shafts["32498"][1]))
    m.step()

    front = m.join("32525", ties[0], (0, 0, 20), PLATE)
    bushes = [m.join("3713", axle, (axle.pose.t[0], 0, 40), about(deg)) for axle, _, deg in shafts.values()]
    m.step()

    m.motion = Motion("input shaft", "deg", 0, 90, [
        ([*shafts["32270"][:2], bushes[0]], lambda q: spin((0, 0, 1), q, about=(INPUT_X, 0, 0))),
        ([*shafts["32498"][:2], bushes[1]], lambda q: spin((0, 0, 1), -q / 3, about=(OUTPUT_X, 0, 0))),
    ])

    m.port("input_axle", shafts["32270"][0], (INPUT_X, 0, 69.5), "+Z")
    m.port("output_axle", shafts["32498"][0], (OUTPUT_X, 0, 69.5), "+Z")
    for face, plate, axis, z in (("rear", back, "-Z", -30), ("front", front, "+Z", 30)):
        for label, x in (("left", -40), ("right", 40), ("outer_left", -80), ("outer_right", 80)):
            m.port(f"{face}_frame_{label}", plate, (x, 0, z), axis)
    return m
