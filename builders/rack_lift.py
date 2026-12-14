"""RackPinionLift: large motor, 12T pinion and 1x13 rack raising a carriage on two guide axles.

The motor stands upright with its output at (0, 0) facing +Z and its back (Z = -30) as the rear
mounting face. The carriage slides on two vertical 11L axles and is modelled at mid-stroke;
TRAVEL is its full stroke.
"""

from math import degrees

from brickagent import move, spin

from .model import Model, Motion, turn

TRAVEL = 80
PITCH_RADIUS = 15  # LDU, 12T
FLAT = turn(x="+Z", y="+Y")  # axles and pins along Z
UP = turn(x="+Y", z="+Z")  # axles along Y


def build() -> Model:
    m = Model("RackPinionLift", "SPIKE Prime Rack and Pinion Lift Stage")
    mid = 80  # carriage centre, at mid-stroke

    # 1. Motor and the two uprights.
    motor = m.root("54675", (0, 0, 0), turn(y="-Z", z="+Y"))
    uprights, through = {}, {}
    for x in (-40, 40):
        through[x] = m.join("6558", motor, (x, 0, 40), FLAT)
        for y in (80, 120):
            m.join("61332", motor, (x, y, 30), FLAT)
        uprights[x] = m.join("40490", through[x], (x, 80, 40), turn(z="+Y", y="+Z"))
        m.join("61332", uprights[x], (x, 160, 50), FLAT)
    m.step()

    # 2. Upper frame, rack backstop, pinion shaft.
    deck = turn(z="+X", y="+Y")  # 5x7 frame lying flat, 7 studs along X
    top = m.join("64179", through[-40], (0, 0, 100), deck)
    m.join("32054", top, (60, 0, 100), turn(x="+X", z="+Z"))
    shaft = m.join("32073", motor, (0, 0, 80), FLAT)
    rotor = [shaft, m.join("3713", shaft, (0, 0, 80)), m.join("32270", shaft, (0, 0, 100)),
             m.join("3713", shaft, (0, 0, 120))]
    m.step()

    # 3. Guide axles through the upper frame, capped by bushes.
    guides = {x: m.join("23948", top, (x, 80, 140), UP) for x in (-20, 20)}
    for x, guide in guides.items():
        m.join("3713", guide, (x, -20, 140), turn(z="+Y", x="+X"))
    m.step()

    # 4. Carriage: two 3x3 blocks riding the guides, tied by 1x3 beams, with the rack pinned behind.
    first = len(m.asm.children)
    block = turn(x="+Z", y="+Y")
    upper = m.join("39793", guides[-20], (0, mid - 20, 140), block)
    lower = m.join("39793", guides[-20], (0, mid + 20, 140), block)
    for x in (-20, 20):
        tie = m.join("61332", upper, (x, mid - 20, 170), FLAT)
        m.join("61332", lower, (x, mid + 20, 170), FLAT)
        plate = m.join("32523", tie, (x, mid, 180), turn(z="+Y", y="+Z"))
        m.port(f"carriage_{'left' if x < 0 else 'right'}", plate, (x, mid, 190), "+Z")
    stub = m.join("3749", lower, (20, mid + 20, 110), turn(x="-Z", y="+Y"))
    m.join("64781", stub, (20, mid - 80, 100), turn(x="+Y", y="+X"))
    carriage = list(m.asm.children[first:])
    m.step()

    # 5. Lower frame closes the tower.
    bottom = m.join("64179", guides[-20], (0, 160, 100), deck)
    for x, guide in guides.items():
        m.join("3713", guide, (x, 180, 140), turn(z="+Y", x="+X"))
    m.step()

    m.motion = Motion("carriage height", "LDU", -TRAVEL / 2, TRAVEL / 2, [
        (carriage, lambda q: move(0, -q, 0)),
        (rotor, lambda q: spin((0, 0, 1), -degrees(q / PITCH_RADIUS))),
    ], motor, rotor)

    for row, y in (("upper", 0), ("middle", 80), ("lower", 120)):
        for side, x in (("left", -40), ("right", 40)):
            m.port(f"rear_{row}_{side}", motor, (x, y, -30), "-Z")
    return m
