"""ColorSensorMount: SPIKE Color Sensor looking straight down, 1 stud above the mat.

Ground plane is Y = 0. The rear ports sit at Y = -110, the height of DriveBase_2Wheel's frame
ports, so bolting the bracket to the drive base keeps the sensing gap.
"""

from .model import Model, turn

SENSOR_Y = -70  # sensor hole plane; the lens face is 49 LDU below it
LAT = turn(x="+X", z="+Z")
VERT = turn(x="-Y", z="+Z")
FLAT = turn(x="+Z", y="+Y")


def build() -> Model:
    m = Model("ColorSensorMount", "SPIKE Prime Downward Color Sensor Mount")

    sensor = m.root("37308", (0, SENSOR_Y, 0), turn(x="-X", z="-Y"))
    arms = {}
    for x in (-40, 40):
        for z in (-20, 20):
            pin = m.join("61332", sensor, (x * 0.75, SENSOR_Y, z), LAT)
        cheek = m.join("48989", pin, (x, SENSOR_Y, 0), turn(y="+Z", z="-Y"))
        arms[x] = m.join("32316", cheek, (x, -90, -20))
    m.step()

    for x, arm in arms.items():
        pins = [m.join("61332", arm, (x, -100, z), VERT) for z in (-40, -60)]
    bridge = m.join("14720", pins[0], (0, -110, -40), turn(z="+X", y="+Y"))
    m.step()

    studs = [m.join("6558", bridge, (x, -110, -60), FLAT) for x in (-20, 20)]
    m.join("32523", studs[0], (0, -110, -60), turn(z="+X", y="+Z"))
    rear = m.join("32316", studs[0], (0, -110, -80), turn(z="+X", y="+Z"))
    m.step()

    for label, x in (("left", -40), ("center", 0), ("right", 40)):
        m.port(f"rear_mount_{label}", rear, (x, -110, -90), "-Z")
    return m
