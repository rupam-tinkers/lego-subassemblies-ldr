"""Deterministic builders for the SPIKE Prime (45678-1) and MINDSTORMS EV3 (31313-1) sub-assembly library."""

from functools import lru_cache

from . import drive_base, ev3_arm_lift, ev3_drive_base, ev3_sensor_mount, gearbox, grabber, rack_lift, sensor_mount
from .model import Model

MODULES = (drive_base, gearbox, rack_lift, sensor_mount, grabber,
           ev3_drive_base, ev3_arm_lift, ev3_sensor_mount)


@lru_cache(maxsize=1)
def build_all() -> dict[str, Model]:
    """{sub-assembly name: built model}, in catalogue order."""
    return {m.name: m for m in (module.build() for module in MODULES)}
