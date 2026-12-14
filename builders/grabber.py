"""SimpleGrabber: one large motor closing two mirrored jaws through a bevel idler.

Two equal kit gears only mesh an odd number of half studs apart, which no pair of on-grid pivots
gives. Instead both 28T jaw gears lie in one plane, 4 studs apart, and a 12T double-bevel idler
on a crosswise shaft meshes with each from above. The motor turns the left gear; the idler turns
the right gear by the same angle in the opposite direction.
"""

from brickagent import spin

from .model import Model, Motion, turn

PIVOT = 40
IDLER_PHASE = 15  # degrees; a 12T gap faces down, where both 28T gears present a tooth
MAX_OPEN = 60  # degrees each jaw can swing outwards
MAX_CLOSE = 5  # degrees each jaw can swing inwards before the fingertips touch
LAT = turn(x="+X", z="+Z")
DOWN = turn(x="+Y", z="+Z")
FLAT = turn(x="+Z", y="+Y")


def build() -> Model:
    m = Model("SimpleGrabber", "SPIKE Prime Single-Motor Symmetric Grabber")

    # 1. Motor with the rear mounting beams and the bearing beam for the right jaw.
    motor = m.root("54675", (-PIVOT, 0, 0), turn(y="-Y", z="+X"))
    rails = {}
    for row, y in (("upper", -20), ("lower", 20)):
        pins = [m.join("61332", motor, (x, y, -50), FLAT) for x in (-60, -20, 60)]
        rails[row] = m.join("40490", pins[0], (0, y, -60), turn(z="+X", y="+Z"))
    m.step()

    hang = [m.join("6558", motor, (PIVOT, 40, z), DOWN) for z in (-40, 40)]
    bearing = m.join("32316", hang[0], (PIVOT, 40, 0))
    carrier = m.join("14720", hang[0], (20, 60, 0))
    tilt = spin((1, 0, 0), IDLER_PHASE)
    shaft = m.join("32062", carrier, (10, 60, 0), tilt @ LAT)
    idler = m.join("32270", shaft, (0, 60, 0), tilt @ turn(z="+X", y="+Y"))
    m.step()

    # 2. Jaws, mirrored about X = 0; `s` is the side.
    upright = turn(z="+Y", x="+X")  # gears and bushes on vertical axles
    axles, jaws = {}, {}
    for s in (-1, 1):
        first = len(m.asm.children)
        x = s * PIVOT
        axles[s] = axle = m.join("44294", motor if s < 0 else bearing, (x, 100, 0), DOWN)
        if s < 0:  # 3L pins carry the motor torque: output hub -> 1x3 beam -> gear.
            drive = [m.join("6558", motor, (x, 60, z), DOWN) for z in (-20, 20)]
            m.join("32523", drive[0], (x, 60, 0))
        else:
            m.join("3713", axle, (x, 60, 0), upright)
        gear = m.join("46372", axle, (x, 80, 0), upright)
        pins = [m.join("61332", gear, (x + dx, 90, 0), DOWN) for dx in (-20, 20)]
        # L-beam: short leg across the gear, long leg running forward on the outside.
        inward = "+X" if s < 0 else "-X"
        outer = s * (PIVOT + 20)
        ell = m.join("32526", pins[0], (outer, 100, 80), turn(z="-Z", x=inward))
        tips = [m.join("61332", ell, (outer, 110, z), DOWN) for z in (40, 80)]
        m.join("32271", tips[0], (outer, 120, 20), turn(z="+Z", x=inward))
        m.join("3713", axle, (x, 120, 0), upright)
        jaws[s] = list(m.asm.children[first:])
        m.step()

    # 3. Tie beam keeps the pivots parallel; bushes close both shafts.
    m.join("32316", axles[-1], (0, 140, 0), turn(z="+X", y="+Y"))
    for s in (-1, 1):
        jaws[s].append(m.join("3713", axles[s], (s * PIVOT, 160, 0), upright))
    m.step()

    # Positive q opens: each jaw swings outwards about its own pivot.
    m.motion = Motion("jaw opening", "deg", -MAX_CLOSE, MAX_OPEN, [
        (jaws[-1], lambda q: spin((0, 1, 0), -q, about=(-PIVOT, 0, 0))),
        (jaws[1], lambda q: spin((0, 1, 0), q, about=(PIVOT, 0, 0))),
        ([shaft, idler], lambda q: spin((1, 0, 0), q * 28 / 12, about=(0, 60, 0))),
    ], motor, jaws[-1])

    for row, y in (("upper", -20), ("lower", 20)):
        for label, x in (("left", -40), ("center", 0), ("right", 40)):
            m.port(f"rear_{row}_{label}", rails[row], (x, y, -70), "-Z")
    return m
