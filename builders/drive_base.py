"""DriveBase_2Wheel: Large Hub on a 7x11 frame, two direct-drive medium motors, rear ball castor.

Ground plane is Y = 0 and the wheel axle is at Y = -70, Z = 80. The robot drives towards +Z.
"""

from .model import Model, turn

AXLE_Y, AXLE_Z = -70, 80
FRAME = (0, -110, 40)
LAT = turn(x="+X", z="+Z")  # pins along X
VERT = turn(x="-Y", z="+Z")  # pins along Y, native +X end up


def build() -> Model:
    m = Model("DriveBase_2Wheel", "SPIKE Prime 2-Wheel Differential Drive Base")

    # 1. Spine beam between the motors; its 3L pins tie both motor backs together.
    spine = m.root("32525", (0, AXLE_Y, 0), turn(y="+X", z="+Z"))
    spine_pins = [m.join("6558", spine, (0, AXLE_Y, z), LAT) for z in (100, -60)]
    m.step()

    # 2-3. Motors: output hubs outboard, bodies towards the rear.
    motors = {}
    for side, s in (("left", -1), ("right", 1)):
        motors[side] = m.join("54696p01", spine_pins[0], (s * 40, AXLE_Y, AXLE_Z),
                              turn(y="+X" if s < 0 else "-X", z="-Z"))
        m.step()

    # 4. Castor: two side beams clamp the spine tail and the castor beam.
    cheek = m.join("32316", m.join("6558", spine, (0, AXLE_Y, -80), LAT), (-20, AXLE_Y, -120), turn(y="+X", z="+Z"))
    m.join("6558", spine, (0, AXLE_Y, -100), LAT)
    front, rear = (m.join("6558", cheek, (0, AXLE_Y, z), LAT) for z in (-120, -160))
    m.join("39370c01", front, (0, AXLE_Y, -160))
    m.join("32316", rear, (20, AXLE_Y, -120), turn(y="+X", z="+Z"))
    m.step()

    # 5. Pins standing in the motor tops. 3L pins run motor -> frame -> hub.
    long_pins = []
    for side, s in (("left", -1), ("right", 1)):
        for z in (100, -60):
            long_pins.append(m.join("6558", motors[side], (s * 60, -110, z), VERT))
        m.join("61332", motors[side], (s * 60, -100, 60), VERT)
        m.join("61332", motors[side], (s * 20, -100, -60), VERT)
    m.step()

    # 6. Frame.
    frame = m.join("39794", long_pins[0], FRAME)
    for s in (-1, 1):
        m.join("61332", frame, (s * 60, -120, 140), VERT)
    m.step()

    # 7. Hub.
    hub = m.join("45601", long_pins[0], (0, -120, 40))
    m.step()

    # 8. Wheels: one axle and two pins into each motor output hub.
    for side, s in (("left", -1), ("right", 1)):
        axle = m.join("32062", motors[side], (s * 90, AXLE_Y, AXLE_Z), LAT)
        for dy in (-20, 20):
            m.join("61332", motors[side], (s * 90, AXLE_Y + dy, AXLE_Z), LAT)
        wheel = m.join("39367p01", axle, (s * 100, AXLE_Y, AXLE_Z), turn(z="+X" if s > 0 else "-X", y="+Y"))
        m.wheels[side] = (wheel, 1.0)
    m.step()

    for face, axis, z in (("front", "+Z", 150), ("rear", "-Z", -70)):
        m.port(f"{face}_frame_center", frame, (0, -110, z), axis)
        for side, x in (("left", -40), ("right", 40)):
            m.port(f"{face}_frame_{side}", frame, (x, -110, z), axis)
            for row, y in (("lower", -130), ("middle", -150), ("upper", -170)):
                m.port(f"{face}_hub_{row}_{side}", hub, (x, y, z), axis)
    for end, z in (("front", 140), ("rear", -60)):
        for side, x in (("left", -60), ("right", 60)):
            m.port(f"top_{end}_{side}", hub, (x, -200, z), "-Y")
    return m
