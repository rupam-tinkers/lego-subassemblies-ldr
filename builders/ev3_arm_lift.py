"""EV3_ArmLift: a medium motor turns an arm with two hooks, for loads near the ground.

No rack or gear can break at the end of the travel: the arm meets the ground or the brick, and the
motor stalls. Ground plane is Y = 0 when the module hangs on the rear of EV3_DriveBase; +Z points
away from the drive base. Modelled with the arm level.
"""

from brickagent import spin

from .kit import EV3
from .model import Model, Motion, turn

PIVOT = (0, -114, 60)  # on the motor's axis, which runs along X
LAT = turn(x="+X", z="+Z")
ACROSS = turn(z="+X", y="+Y")
# The beam's last hole is turned by 53.13 degrees (its bend), and so are the hooks. They are level
# when the arm points down by that angle.
BEND = 53.130102354156
END = (0, PIVOT[1] - 32, PIVOT[2] + 144)


def build() -> Model:
    m = Model("EV3_ArmLift", "MINDSTORMS EV3 Arm Lift with Two Hooks", EV3)
    x_axis = (1, 0, 0)
    _, y, z = PIVOT
    tilt = spin(x_axis, BEND)

    motor = m.root("99455", (70, y, z), turn(z="-X", y="-Y"))
    m.step()

    # The stop on this axle keeps the arm on it.
    first = len(m.asm.children)
    axle = m.join("87083", motor, (94, y, z), LAT)
    m.join("3713", axle, (80, y, z), ACROSS)
    arm = m.join("32271", axle, (100, y, z), turn(x="-Y", z="+Z"))
    m.join("3713", axle, (120, y, z), ACROSS)
    m.step()

    bar = m.join("55013", arm, (34, *END[1:]), tilt @ LAT)
    for x in (80, -20):
        m.join("32140", bar, (x, *END[1:]), tilt @ turn(x="-Y", z="+Z"))
    m.join("3713", bar, (60, *END[1:]), tilt @ ACROSS)
    for x in (-5, -35):
        m.join("32123b", bar, (x, *END[1:]), tilt @ ACROSS)
    m.step()

    m.motion = Motion("arm angle", "degrees", -BEND, 60, [
        (list(m.asm.children[first:]), lambda q: spin(x_axis, q, about=PIVOT))], motor, [axle])
    for side, x in (("left", 0), ("right", 40)):
        m.port(f"rear_{side}", motor, (x, y - 40, z - 30), "-Z")
    m.port("side", motor, (70, y, z - 20), "+X")
    return m
