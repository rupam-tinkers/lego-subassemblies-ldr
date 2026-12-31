"""EV3_DriveBase: EV3 Brick on two direct-drive large motors, with two support wheels in front.

Ground plane is Y = 0 and the wheel axle is at Y = -54, Z = 0. The robot drives towards +Z.
Two beams hold the motors side by side. The brick rests on a 5x7 frame at the back, which hangs on the
tops of the motors, and on a strut at each side in front, so brick and motors are one block.
"""

from .kit import EV3
from .model import Model, turn

AXLE_Y = -54
SUPPORT_Y = -14
BRICK_Y = -274
MOTOR_X = 60
WHEEL_X = 140
LAT = turn(x="+X", z="+Z")  # pins along X
VERT = turn(x="-Y", z="+Z")  # pins along Y, native +X end up
FORE = turn(x="+Z", y="+Y")  # pins along Z
ACROSS = turn(z="+X", y="+Y")  # wheels and bushes on an axle along X


def build() -> Model:
    m = Model("EV3_DriveBase", "MINDSTORMS EV3 2-Wheel Differential Drive Base", EV3)

    # 1. Motors, output hubs at the back, held side by side by two beams across the front.
    # The beams leave the cable sockets free, which stick out between them.
    motors = {"left": m.root("95658", (-MOTOR_X, AXLE_Y, 0), turn(x="-X", z="-Z"))}
    beams = {y: m.join("40490", m.join("2780", motors["left"], (-MOTOR_X, y, 210), FORE), (0, y, 220),
                       turn(z="+X", y="+Z")) for y in (-154, -74)}
    m.step()
    pins = [m.join("2780", beam, (MOTOR_X, y, 210), FORE) for y, beam in beams.items()]
    motors["right"] = m.join("95658", pins[0], (MOTOR_X, AXLE_Y, 0), turn(x="-X", z="-Z"))
    m.step()

    # 2. Rear frame, tied to the top of both motors. The left beam is an L: its end holds a lift motor.
    ties = [m.join("2780", motors[side], (s * 70, -114, 40), LAT) for side, s in (("left", -1), ("right", 1))]
    left = m.join("32526", ties[0], (-80, -114, -40), turn(y="+X", z="+Z"))
    right = m.join("32523", ties[1], (80, -134, 40), turn(y="+X", z="+Y"))
    rear_pins = [m.join("2780", beam, (s * 70, -154, 40), LAT) for beam, s in ((left, -1), (right, 1))]
    rear = m.join("64179", rear_pins[0], (0, -154, 20), ACROSS)
    m.step()

    # 3. Support wheels under the front, and a strut up to the brick on each side.
    struts = {}
    for side, s in (("left", -1), ("right", 1)):
        pin = m.join("2780", motors[side], (s * 90, AXLE_Y, 140), LAT)
        long_pin = m.join("6558", motors[side], (s * 100, AXLE_Y, 180), turn(x="+X" if s < 0 else "-X", z="+Z"))
        leg = m.join("32526", pin, (s * 100, AXLE_Y, 140), turn(y="-X", z="+Z"))
        axle = m.join("3673", leg, (s * 90, SUPPORT_Y, 220), LAT)
        m.join("42610", axle, (s * 80, SUPPORT_Y, 220), ACROSS)
        struts[side] = m.join("32525", long_pin, (s * 120, -154, 180), turn(y="+X", z="+Y"))
    m.step()

    # 4. Brick, one stud above the frame: the rechargeable battery is 18 LDU thicker than the AA lid.
    tops = []
    for x in (-60, 60):
        tops.append(m.join("6558", rear, (x, -174, -20), VERT))
        m.join("2780", rear, (x, -164, 60), VERT)
        m.join("32316", tops[-1], (x, -174, 20))
    brick = m.join("95646", tops[0], (0, BRICK_Y, 100), turn(x="-X", y="+Y"))
    m.step()
    for side, s in (("left", -1), ("right", 1)):
        pins = [m.join("6558", struts[side], (s * 100, y, 180), turn(x="+X" if s < 0 else "-X", z="+Z"))
                for y in (-254, -234)]
        m.join("32523", pins[0], (s * 100, -234, 180), turn(y="+X", z="+Y"))
    m.step()

    # 5. Drive wheels, one and a half studs out from the motors, so that a lift motor fits between them.
    # The stop on each axle and the bush inside keep the wheel in place.
    for side, s in (("left", -1), ("right", 1)):
        axle = m.join("55013", motors[side], (s * 84, AXLE_Y, 0), turn(x="+X" if s > 0 else "-X", y="+Y"))
        for bush, x in (("3713", 20), ("3713", 100), ("32123b", 115), ("3713", 150)):
            m.join(bush, axle, (s * x, AXLE_Y, 0), ACROSS)
        rim = m.join("56145", axle, (s * WHEEL_X, AXLE_Y, 0), turn(z="+X" if s > 0 else "-X", y="+Y"))
        m.tyre("44309", rim)
        m.wheels[side] = (rim, 1.0)
    m.step()

    for side, x in (("left", -40), ("center", 0), ("right", 40)):
        m.port(f"rear_{side}", rear, (x, -154, -30), "-Z")
    m.port("rear_side", left, (-70, -114, -40), "+X")
    for row, y in (("upper", -154), ("lower", -74)):
        for side, x in (("left", -20), ("center", 0), ("right", 20)):
            m.port(f"front_{row}_{side}", beams[y], (x, y, 230), "+Z")
    return m
