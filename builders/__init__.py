"""Deterministic builders for the SPIKE Prime (45678-1) sub-assembly library."""

from functools import lru_cache

from . import drive_base, gearbox, grabber, rack_lift, sensor_mount
from .model import Model

MODULES = (drive_base, gearbox, rack_lift, sensor_mount, grabber)


@lru_cache(maxsize=1)
def build_all() -> dict[str, Model]:
    """{sub-assembly name: built model}, in catalogue order."""
    return {m.name: m for m in (module.build() for module in MODULES)}
