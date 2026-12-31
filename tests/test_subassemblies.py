"""Collision, kit-inventory, mechanism, port and SHACL checks on the exported sub-assemblies.

Everything physical is measured on the committed .ldr text, not on the in-memory builder state.
"""

import json
import os
from collections import Counter
from functools import lru_cache
from itertools import product
from math import dist
from pathlib import Path

import brickagent as ba
import numpy as np
import pytest
from brickagent import move
from bricknet.data import load_catalog
from bricknet.graph import _part_info
from pyshacl import validate
from rdflib import Graph

from builders import build_all, kit
from builders.__main__ import manifest
from builders.model import AXES, EXPANSION, STUDIO, anchors, bodies, collisions, joints, read, turn, turtle

EV3_NAMES = ["EV3_DriveBase", "EV3_ArmLift", "EV3_ColorSensorMount"]
NAMES = ["DriveBase_2Wheel", "GearBox_3to1", "RackPinionLift", "ColorSensorMount", "SimpleGrabber", *EV3_NAMES]
DRIVE_BASES = ["DriveBase_2Wheel", "EV3_DriveBase"]
MECHANISMS = ["GearBox_3to1", "RackPinionLift", "SimpleGrabber", "EV3_ArmLift"]
PORTS = json.loads((kit.ROOT / "ports.json").read_text())
PIN, BUSH = "61332", "3713"

# Recommended way to bolt each module to DriveBase_2Wheel: (module port, drive base port) pairs.
MOUNTS = {
    "GearBox_3to1": [("rear_frame_left", "front_frame_left"), ("rear_frame_right", "front_frame_right")],
    "ColorSensorMount": [("rear_mount_left", "front_frame_left"), ("rear_mount_right", "front_frame_right")],
    "RackPinionLift": [("rear_lower_left", "front_hub_lower_left"), ("rear_lower_right", "front_hub_lower_right"),
                       ("rear_middle_left", "front_hub_upper_left"), ("rear_middle_right", "front_hub_upper_right")],
    "SimpleGrabber": [("rear_lower_left", "front_hub_upper_left"), ("rear_lower_right", "front_hub_upper_right")],
}


def part(name, ldraw_id):
    """The kit part that a module uses."""
    return kit.part(ldraw_id, build_all()[name].kit_id)


def text(name):
    return (kit.ROOT / "subassemblies" / f"{name}.ldr").read_text()


def items(name):
    return bodies(read(text(name)))


def ports(name):
    return {p["port_name"]: p for p in PORTS[name]["ports"]}


def probe(port, shift=0.0):
    """A pin half inserted in a Pin port, or a bush pushed onto an Axle port."""
    facing = next(k for k, v in AXES.items() if v == tuple(port["axis"]))
    side = "+Z" if facing[1] == "Y" else "+Y"
    at = move(*(np.array(port["position_ldu"]) + shift * np.array(AXES[side])))
    if port["connector_family"] == "Axle":
        return BUSH, at @ turn(z=facing, y=side) @ move(0, 0, -10)
    return PIN, at @ turn(x=facing, y=side)


def lowest(placed):
    """Largest Y (LDraw points down) reached by any part."""
    return max(pose(c)[1] for stem, pose in placed for c in product(*zip(*ba.measure(stem))))


# --- files --------------------------------------------------------------------------


def test_catalogue_is_complete():
    assert list(build_all()) == NAMES == list(PORTS)
    assert sorted(p.stem for p in (kit.ROOT / "subassemblies").glob("*.ldr")) == sorted(NAMES)


@pytest.mark.parametrize("name", NAMES)
def test_ldr_is_regenerated_exactly(name):
    assert text(name) == build_all()[name].ldr(), "run `python -m builders`"


def test_ports_json_is_regenerated_exactly():
    assert (kit.ROOT / "ports.json").read_text() == manifest(), "run `python -m builders`"


@pytest.mark.parametrize("name", NAMES)
def test_ldraw_header_steps_and_colors(name):
    lines = text(name).splitlines()
    assert f"0 Name: {name}.ldr" in lines
    assert "0 Author: rupam-tinkers" in lines
    assert "0 !LDRAW_ORG Unofficial_Model" in lines
    body = [l for l in lines if l.startswith("1 ") or l == "0 STEP"]
    assert body.count("0 STEP") >= 3 and body[-1] == "0 STEP"
    assert all(not (a == b == "0 STEP") for a, b in zip(body, body[1:])), "empty step"
    codes = set(load_catalog().color_to_code.values())
    assert {leaf.color for leaf in read(text(name))} <= codes


# --- BrickLink Studio copies --------------------------------------------------------

STUDIO_DIR = Path(os.environ.get("STUDIO_LDRAW_DIR", "/Applications/Studio 2.0/ldraw"))
needs_studio = pytest.mark.skipif(not STUDIO_DIR.is_dir(), reason="BrickLink Studio is not installed")


def studio_text(name):
    return (kit.ROOT / "subassemblies" / "StudioCompatible" / f"{name}.ldr").read_text()


@lru_cache(maxsize=1)
def studio_library():
    """{lower-case file name: path} for Studio's parts and primitives."""
    files = {}
    for sub in ("parts", "UnOfficial/parts", "p", "p/8", "UnOfficial/p"):
        for pattern in ("*.dat", "s/*.dat", "48/*.dat"):
            for path in (STUDIO_DIR / sub).glob(pattern):
                files.setdefault(path.relative_to(STUDIO_DIR / sub).as_posix().lower(), path)
    return files


@lru_cache(maxsize=None)
def studio_vertices(file):
    """Triangle and quad corners of one of Studio's parts, in the part's frame."""
    out = [np.zeros((0, 3))]
    path = studio_library().get(file.lower().replace("\\", "/"))
    for t in map(str.split, path.read_text(errors="ignore").splitlines() if path else ()):
        if t and t[0] == "1":
            v = np.array(t[2:14], float)
            out.append(studio_vertices(" ".join(t[14:])) @ v[3:].reshape(3, 3).T + v[:3])
        elif t and t[0] in ("3", "4"):
            out.append(np.array(t[2:2 + 3 * int(t[0])], float).reshape(-1, 3))
    return np.vstack(out)


def test_studio_folder_is_complete():
    folder = kit.ROOT / "subassemblies" / "StudioCompatible"
    assert sorted(p.stem for p in folder.glob("*.ldr")) == sorted(NAMES)


@pytest.mark.parametrize("name", NAMES)
def test_studio_copy_is_the_same_model(name):
    """Regenerated exactly, with the same steps, and every body where the checked .ldr has it."""
    assert studio_text(name) == build_all()[name].ldr(studio=True), "run `python -m builders`"
    assert [l[:2] for l in studio_text(name).splitlines()] == [l[:2] for l in text(name).splitlines()]
    ids = STUDIO | {"39370c01": "39370", "95646": "95646c01"}
    checked = [(ids.get(s, s), p.matrix) for s, p in items(name)]
    copied = [(l.ldraw_id, l.pose.matrix) for l in read(studio_text(name))
              if l.ldraw_id != "52629"]
    assert [s for s, _ in copied] == [s for s, _ in checked]
    assert np.allclose([m for _, m in copied], [m for _, m in checked], atol=1e-6)


@needs_studio
@pytest.mark.parametrize("name", NAMES)
def test_studio_has_every_part(name):
    """A missing file is what Studio draws as a NullBrick."""
    assert {l.ldraw_id for l in read(studio_text(name)) if f"{l.ldraw_id}.dat" not in studio_library()} == set()


@needs_studio
@pytest.mark.parametrize("stem", sorted({s for n in NAMES for s, _ in items(n)} - {"39370c01"}))
def test_studio_part_has_the_same_origin(stem):
    """Studio's mesh fills the same box, so the part is not drawn shifted."""
    mesh = studio_vertices(f"{STUDIO.get(stem, stem)}.dat")
    assert np.allclose((mesh.min(0), mesh.max(0)), ba.measure(stem), atol=1.5)


# --- kit ----------------------------------------------------------------------------


@pytest.mark.parametrize("name", NAMES)
def test_parts_are_in_the_kit_within_quantity(name):
    for ldraw_id, used in Counter(leaf.ldraw_id for leaf in read(text(name))).items():
        assert used <= part(name, ldraw_id).quantity, ldraw_id


@pytest.mark.parametrize("name", MOUNTS)
def test_drive_base_plus_one_module_is_buildable_from_one_kit(name):
    used = Counter(leaf.ldraw_id for n in ("DriveBase_2Wheel", name) for leaf in read(text(n)))
    used[PIN] += len(MOUNTS[name])
    assert {i: n for i, n in used.items() if n > kit.part(i).quantity} == {}


# --- geometry -----------------------------------------------------------------------


@pytest.mark.parametrize("stem", [s for s in EXPANSION if s not in ("39370c01", "95646")])
def test_collider_body_matches_the_kit_part(stem):
    """The cable-less BrickNet body has the same connectors as the KG part it stands in for."""
    (ldraw_id, offset), = EXPANSION[stem]
    ids = load_catalog().stem_to_id
    body, full = _part_info(ids[stem]).frames, _part_info(ids[ldraw_id]).frames
    assert np.allclose(body, offset.matrix @ full, atol=1e-6)


@pytest.mark.parametrize("name", NAMES)
def test_no_interpenetration(name):
    assert collisions(items(name)) == []


@pytest.mark.parametrize("name", NAMES)
def test_collision_check_can_fail(name):
    """Negative control: pushing the first part 4 LDU off its joints must be reported."""
    placed = items(name)
    placed[0] = placed[0][0], move(4, 4, 4) @ placed[0][1]
    assert collisions(placed)


@pytest.mark.parametrize("name", NAMES)
def test_every_part_is_connected_by_exact_joints(name):
    assert len(joints(items(name)).components) == 1
    ba.check(build_all()[name].asm, stability=False)  # Raises on any authored joint that is off by > 1e-8.


@pytest.mark.parametrize("name", MECHANISMS)
def test_mechanism_is_clear_over_its_full_stroke(name):
    m = build_all()[name]
    motion = m.motion
    coupled = {frozenset((motion.motor.index, p.index)) for p in motion.driven} if motion.motor else set()
    for q in np.linspace(motion.lo, motion.hi, 41):
        assert collisions(m.posed(q), coupled) == [], f"{motion.name} = {q:g} {motion.unit}"


def motor_anchors(name):
    placed = items(name)
    graph = joints(placed)
    return [len(anchors(placed, graph, i)) for i, (stem, _) in enumerate(placed) if stem in ("54696p01", "54675", "95658", "99455")]


@pytest.mark.parametrize("name, motors", [("DriveBase_2Wheel", 2), ("RackPinionLift", 1), ("SimpleGrabber", 1),
                                          ("EV3_DriveBase", 2)])
def test_motors_have_two_or_more_anchor_pins(name, motors):
    found = motor_anchors(name)
    assert len(found) == motors and min(found) >= 2


# --- per-module requirements --------------------------------------------------------


def test_drive_base_layout():
    parts = Counter(leaf.ldraw_id for leaf in read(text("DriveBase_2Wheel")))
    assert parts["45601"] == 1 and parts["54696p01c01"] == 2 and parts["39367p01"] == 2
    left, right = sorted(pose.t for stem, pose in items("DriveBase_2Wheel") if stem == "39367p01")
    assert left == pytest.approx((-right[0], *right[1:]))
    faces = {(p["port_name"].split("_")[0], tuple(p["axis"])) for p in PORTS["DriveBase_2Wheel"]["ports"]}
    assert faces == {("front", (0, 0, 1)), ("rear", (0, 0, -1)), ("top", (0, -1, 0))}


def test_drive_base_stands_on_wheels_and_castor():
    placed = items("DriveBase_2Wheel")
    for stem in ("39367p01", "39370c01"):
        assert lowest([x for x in placed if x[0] == stem]) == pytest.approx(0, abs=0.1)
    assert lowest(placed) == pytest.approx(0, abs=0.1)
    ba.check(build_all()["DriveBase_2Wheel"].asm, stability=True)  # Two seconds of simulated gravity.


def test_gearbox_ratio_and_spacing():
    (driver, driven), = build_all()["GearBox_3to1"].meshes
    assert kit.part(driven.what).teeth / kit.part(driver.what).teeth == 3
    at = {stem: pose.t for stem, pose in items("GearBox_3to1")}
    assert dist(at[driver.what], at[driven.what]) == pytest.approx(60)
    assert [p["connector_family"] for p in PORTS["GearBox_3to1"]["ports"]].count("Axle") == 2


def test_lift_uses_the_kit_rack_and_moves_four_studs():
    assert "Rack" in kit.part("64781").classes
    assert "64781" in {leaf.ldraw_id for leaf in read(text("RackPinionLift"))}
    motion = build_all()["RackPinionLift"].motion
    assert motion.hi - motion.lo == 80


def test_color_sensor_looks_down_from_one_to_two_studs():
    pose = next(pose for stem, pose in items("ColorSensorMount") if stem == "37308")
    assert pose.dir((0, 0, -1)) == pytest.approx((0, 1, 0))  # The lens is the native -Z face.
    gap = -lowest([("37308", pose)])
    assert 20 <= gap <= 40 and lowest(items("ColorSensorMount")) == pytest.approx(-gap)


def test_grabber_jaws_mirror_each_other_at_every_angle():
    m = build_all()["SimpleGrabber"]
    for q in (m.motion.lo, 0, m.motion.hi):
        tips = [pose((32, 0, 144)) for stem, pose in m.posed(q) if stem == "32271"]
        assert len(tips) == 2
        assert tips[0] == pytest.approx((-tips[1][0], *tips[1][1:]))


# --- EV3 rover --------------------------------------------------------------------

# Where the modules go on EV3_DriveBase, and the port pairs that must meet there.
EV3_ROVER = {
    "EV3_ArmLift": (ba.spin((0, 1, 0), 180),
                    [("rear_right", "rear_left"), ("rear_left", "rear_center"), ("side", "rear_side")]),
    "EV3_ColorSensorMount": (move(0, 0, 230),
                             [("rear_left", "front_lower_left"), ("rear_right", "front_lower_right")]),
}


def ev3_rover(arm=0.0):
    """The drive base with both modules and the connecting pins, and the index pairs that turn with the lift motor."""
    base, lift = ports("EV3_DriveBase"), build_all()["EV3_ArmLift"]
    robot = items("EV3_DriveBase")
    coupled = {frozenset(len(robot) + i.index for i in (lift.motion.motor, driven)) for driven in lift.motion.driven}
    for name, (place, pairs) in EV3_ROVER.items():
        robot += [(stem, place @ pose) for stem, pose in (lift.posed(arm) if name == lift.name else items(name))]
        robot += [("2780", probe(base[b])[1]) for _, b in pairs]
    return robot, coupled


@pytest.mark.parametrize("name", EV3_ROVER)
def test_ev3_module_ports_meet_the_drive_base(name):
    place, pairs = EV3_ROVER[name]
    for a, b in pairs:
        mine, theirs = ports(name)[a], ports("EV3_DriveBase")[b]
        assert place(mine["position_ldu"]) == pytest.approx(theirs["position_ldu"])
        assert np.add(place.dir(mine["axis"]), theirs["axis"]) == pytest.approx(0)


def test_ev3_rover_is_one_piece_and_buildable_from_one_set():
    robot, coupled = ev3_rover()
    assert collisions(robot, coupled) == [] and len(joints(robot).components) == 1
    used = Counter(EXPANSION[stem][0][0] if stem in EXPANSION else stem for stem, _ in robot)
    assert {i: n for i, n in used.items() if n > kit.part(i, kit.EV3).quantity} == {}


def test_ev3_arm_is_clear_of_the_robot_over_its_full_travel():
    motion = build_all()["EV3_ArmLift"].motion
    for q in np.linspace(motion.lo, motion.hi, 24):
        assert collisions(*ev3_rover(q)) == [], f"arm at {q:g} degrees"


def test_ev3_drive_base_stands_on_two_wheels_and_two_supports():
    placed = items("EV3_DriveBase")
    for stem in ("44309", "42610"):
        assert lowest([x for x in placed if x[0] == stem]) == pytest.approx(0, abs=0.1)
    assert lowest(placed) == pytest.approx(0, abs=0.1)
    ba.check(build_all()["EV3_DriveBase"].asm, stability=True)


def test_ev3_brick_leaves_room_for_the_rechargeable_battery():
    """It reaches 108 LDU below the brick's origin, the AA lid only 90. LDraw 95656, |x| <= 50, |z| <= 111."""
    placed = items("EV3_DriveBase")
    _, brick = next(x for x in placed if x[0] == "95646")
    for stem, pose in placed:
        (x0, y0, z0), (x1, _, z1) = (f(c) for f, c in (
            (lambda v: np.min(v, 0), [brick.inv(pose(c)) for c in product(*zip(*ba.measure(stem)))]),
            (lambda v: np.max(v, 0), [brick.inv(pose(c)) for c in product(*zip(*ba.measure(stem)))])))
        if stem != "95646" and x0 < 50 and x1 > -50 and z0 < 111 and z1 > -111:
            assert y0 >= 107, stem


def test_ev3_hooks_are_level_just_above_the_ground_when_lowered():
    lift = build_all()["EV3_ArmLift"]
    hooks = [pose for stem, pose in lift.posed(lift.motion.lo) if stem == "32140"]
    assert len(hooks) == 2
    for pose in hooks:
        assert pose.dir((0, 0, 1)) == pytest.approx((0, 0, 1))
        assert pose((0, 0, 0))[1] + 9 == pytest.approx(-9)


def test_ev3_color_sensor_looks_down_from_one_to_two_studs():
    pose = next(pose for stem, pose in items("EV3_ColorSensorMount") if stem == "95650")
    assert pose.dir((0, 0, -1)) == pytest.approx((0, 1, 0))  # The lens is the native -Z face.
    assert 20 <= -pose((0, -46, -70))[1] <= 40


# --- ports --------------------------------------------------------------------------


@pytest.mark.parametrize("name", NAMES)
def test_port_schema(name):
    entry = PORTS[name]
    assert set(entry) == {"ldr_file", "ports"} and (kit.ROOT / entry["ldr_file"]).is_file()
    assert len(ports(name)) == len(entry["ports"]) >= 2, "port names must be unique"
    for p in entry["ports"]:
        assert set(p) == {"port_name", "connector_family", "position_ldu", "axis"}
        assert p["connector_family"] in {"Pin", "Axle", "Stud", "Hinge", "Ball"}
        assert len(p["position_ldu"]) == 3 and np.linalg.norm(p["axis"]) == pytest.approx(1)
    if name not in DRIVE_BASES:
        assert sum(p["connector_family"] == "Pin" and p["axis"] == [0, 0, -1] for p in entry["ports"]) >= 2


@pytest.mark.parametrize("name, port", [(n, p) for n in NAMES for p in ports(n)])
def test_port_is_a_free_connector(name, port):
    """A pin (or bush) fits the port and forms a typed joint there, and one 4 LDU aside does not fit."""
    placed, p = items(name), ports(name)[port]
    assert collisions([*placed, probe(p)]) == []
    joined = {i for e in joints([*placed, probe(p)]).edges for i in (e["a"], e["b"])}
    assert len(placed) in joined
    assert collisions([*placed, probe(p, shift=4)])


@pytest.mark.parametrize("name", MOUNTS)
def test_module_mounts_on_the_drive_base(name):
    """Snapping ports together (positions equal, axes opposed) gives a collision-free robot above the ground."""
    base, module = ports("DriveBase_2Wheel"), ports(name)
    offsets = [np.subtract(base[b]["position_ldu"], module[a]["position_ldu"]) for a, b in MOUNTS[name]]
    assert np.allclose(offsets, offsets[0])
    assert all(np.allclose(np.add(module[a]["axis"], base[b]["axis"]), 0) for a, b in MOUNTS[name])
    mounted = [(stem, move(*offsets[0]) @ pose) for stem, pose in items(name)]
    robot = [*items("DriveBase_2Wheel"), *mounted, *(probe(base[b]) for _, b in MOUNTS[name])]
    assert collisions(robot) == []
    assert len(joints(robot).components) == 1
    assert lowest(mounted) < 0


# --- SHACL --------------------------------------------------------------------------


def conforms(ttl, kit_id=kit.SPIKE):
    data = kit.graph(kit_id) + Graph().parse(data=ttl, format="turtle")
    ok, _, report = validate(data, shacl_graph=Graph().parse(kit.SHAPES, format="turtle"), advanced=True)
    return ok, report


@pytest.mark.parametrize("name", [n for n in NAMES if n != "EV3_ArmLift"])
def test_design_conforms_to_the_kg_shapes(name):
    ok, report = conforms(turtle(build_all()[name]), build_all()[name].kit_id)
    assert ok, report


def test_ev3_arm_lift_motor_is_anchored_by_the_drive_base():
    """The pins that hold this motor are the ones that attach the module, so only the whole robot conforms."""
    ok, report = conforms(turtle(build_all()["EV3_ArmLift"]), kit.EV3)
    assert not ok and report.count("Source Shape: ") == report.count("Source Shape: lrsh:MotorDualAnchorShape") == 1
    robot, _ = ev3_rover()
    graph = joints(robot)
    assert [len(anchors(robot, graph, i)) for i, (stem, _) in enumerate(robot) if stem == "99455"] == [3]


def test_shacl_check_can_fail():
    ttl = turtle(build_all()["GearBox_3to1"])
    assert not conforms(ttl.replace("lr:centerDistanceLDU 60.000", "lr:centerDistanceLDU 80.000"))[0]
