"""EV3_ColorSensorMount: EV3 Color Sensor looking straight down, 24 LDU (about 10 mm) above the mat.

Ground plane is Y = 0. The rear ports sit at Y = -74, the height of the lower front beam of
EV3_DriveBase, so bolting the bracket to the drive base keeps the sensing gap.
"""

from .kit import EV3
from .model import Model, turn

SENSOR_Y = -94  # cross hole of the sensor; its lens is 70 LDU below
LAT = turn(x="+X", z="+Z")


def build() -> Model:
    m = Model("EV3_ColorSensorMount", "MINDSTORMS EV3 Downward Color Sensor Mount", EV3)

    sensor = m.root("95650", (0, SENSOR_Y, 10), turn(z="-Y", y="-Z"))
    m.step()

    # The axle sits in cross holes on both sides, so the sensor cannot tilt.
    axle = m.join("4519", sensor, (0, SENSOR_Y, 10), LAT)
    m.step()

    for side, x in (("left", -20), ("right", 20)):
        bracket = m.join("42003", axle, (x, SENSOR_Y + 20, 10))
        m.port(f"rear_{side}", bracket, (x, SENSOR_Y + 20, 0), "-Z")
    m.step()
    return m
