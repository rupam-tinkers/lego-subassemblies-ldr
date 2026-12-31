"""Grid-checked typed assembly on top of brickagent, plus LDraw / port / SHACL export.

Frame (LDraw, LDU): +X right, +Y down, +Z front; 20 LDU = 1 stud.

`Model.join` is the only way a part is added after the first one. The builder states where
the part belongs on the stud grid; join finds the pair of BrickNet connectors that makes
that placement a real joint and attaches through it, so a coordinate that does not
correspond to a typed connection raises instead of producing a floating part.
"""

from collections import Counter
from collections.abc import Callable
from dataclasses import dataclass, field
from math import dist

import numpy as np

import brickagent as ba
from brickagent import Pose, move
from bricknet import parse_ldr
from bricknet.collision import colliding_pairs
from bricknet.data import load_catalog

from . import kit

# BrickNet stem -> kit parts it stands for, as (KG lr:ldrawId, pose in the stem's frame).
# The KG ids ending in c01 are LDraw shortcuts "body + coiled cable"; BrickNet ships convex
# colliders for the rigid bodies only. The castor ball has a collider only as part of 39370c01.
# The cable is flexible, so its fixed LDraw rest pose is not collision-checked.
EXPANSION: dict[str, tuple[tuple[str, Pose], ...]] = {
    "54696p01": (("54696p01c01", ba.ID),),
    "54675": (("54675c01", ba.ID),),
    "37308": (("37308c01", move(0, 0, 49)),),
    "39370c01": (("39370", ba.ID), ("52629", move(0, 46, 0))),
    "95646": (("95646c01", ba.ID),),  # The EV3 Brick without its battery door.
}
# BrickNet stem -> BrickLink Studio's file for the same part, in the same frame. Studio has its own
# library: it shows an id it lacks as a red "?" NullBrick, and its 37308c01 has a different origin
# from LDraw's. Stems not listed have the same id and frame in both libraries.
STUDIO = {
    "61332": "2780",
    "45601": "bb1142c01",
    "39367p01": "39367pb01",
    "54696p01": "54696",
    "54675": "54675",
    "37308": "37308c01",
}
CONTRACTION = {e[0][0]: (stem, e[0][1], e[1:]) for stem, e in EXPANSION.items()}

FAMILY = {"pin": "Pin", "socket": "Pin", "axle": "Axle", "cross": "Axle", "stud": "Stud", "hole": "Stud",
          "hinge": "Hinge", "ball": "Ball"}
AXES = {s + a: tuple((1.0 if s == "+" else -1.0) * (i == j) for j in range(3))
        for s in "+-" for i, a in enumerate("XYZ")}


def turn(**local: str) -> Pose:
    """Quarter-turn rotation from two local axes, e.g. turn(x="+Z", y="-Y")."""
    cols = {k: np.array(AXES[v]) for k, v in local.items()}
    if len(cols) != 2:
        raise ValueError("Give exactly two of x, y, z")
    for k, (a, b) in {"x": ("y", "z"), "y": ("z", "x"), "z": ("x", "y")}.items():
        if k not in cols:
            cols[k] = np.cross(cols[a], cols[b])
    return Pose(tuple(np.column_stack([cols[k] for k in "xyz"]).ravel()))


@dataclass
class Port:
    port_name: str
    connector_family: str
    position_ldu: list[float]
    axis: list[float]


@dataclass
class Motion:
    """One degree of freedom, for checking clearance over the whole stroke.

    `groups` pairs the parts that move together with their displacement at coordinate q.
    `driven` lists parts that turn with the motor's output hub: LDraw fuses the hub into the
    motor body, so those parts are not compared with the motor away from the modelled pose.
    """

    name: str
    unit: str
    lo: float
    hi: float
    groups: list[tuple[list, Callable[[float], Pose]]]
    motor: ba.Occurrence | None = None
    driven: list = field(default_factory=list)


@dataclass
class Model:
    """A sub-assembly under construction."""

    name: str
    title: str
    kit_id: str = kit.SPIKE
    asm: ba.Assembly = field(init=False)
    steps: list[int] = field(default_factory=list)  # part count at the end of each step
    ports: list[Port] = field(default_factory=list)
    meshes: list[tuple] = field(default_factory=list)  # (driver, driven)
    wheels: dict[str, tuple] = field(default_factory=dict)  # side -> (wheel, effective gear ratio)
    motion: Motion | None = None

    def __post_init__(self) -> None:
        self.asm = ba.Assembly(self.name)

    # --- building --------------------------------------------------------------------

    def _color(self, stem: str) -> int:
        return kit.part(EXPANSION.get(stem, ((stem, None),))[0][0], self.kit_id).color

    def root(self, stem: str, at, orient: Pose = ba.ID) -> ba.Occurrence:
        """First part of the assembly."""
        if self.asm.children:
            raise ValueError("Only the first part may be placed without a connector")
        return self.asm.add(stem, pose=move(*at) @ orient, color=self._color(stem))

    def join(self, stem: str, to: ba.Occurrence, at, orient: Pose = ba.ID) -> ba.Occurrence:
        """Attach `stem` to `to` with its origin at `at`, through the best-engaged typed connector pair."""
        want = move(*at) @ orient
        best = None
        for a in to.connectors():
            if a.kind != "axle":
                continue
            for b in ba.connectors(stem):
                if not ba.compatible(a, b):
                    continue
                frame = want @ b.pose
                delta = np.subtract(frame.t, a.at)
                along = float(delta @ a.axis)
                if np.linalg.norm(delta - along * np.array(a.axis)) > 1e-6 or \
                        abs(abs(np.dot(frame.rot[1::3], a.axis)) - 1) > 1e-9:
                    continue
                overlap = min(a.length + b.length - abs(along), 2 * a.length, 2 * b.length)
                if overlap > 5 and (best is None or overlap > best[0] + 1e-6):
                    best = overlap, a, b, along
        if best is None:
            raise ba.NoMate(f"{self.name}: {stem} at {tuple(at)} shares no typed joint with {to.what}")
        _, a, b, along = best
        placed = self.asm.attach(stem, to=a, by=b, orient=orient, seat="center", slide=along,
                                 color=self._color(stem))
        if dist(placed.pose.t, want.t) > 1e-6 or not np.allclose(placed.pose.rot, want.rot, atol=1e-9):
            raise AssertionError(f"{stem} landed at {placed.pose.t}, wanted {at}")
        return placed

    def tyre(self, stem: str, rim: ba.Occurrence) -> ba.Occurrence:
        """Put a tyre on a rim. BrickNet types this joint "fixed": both parts share one origin."""
        a, b = (next(c for c in cs if c.kind == "fixed") for cs in (rim.connectors(), ba.connectors(stem)))
        placed = self.asm.attach(stem, to=a, by=b, color=self._color(stem))
        if dist(placed.pose.t, rim.pose.t) > 1e-6:
            raise AssertionError(f"{stem} landed at {placed.pose.t}, not on {rim.what} at {rim.pose.t}")
        return placed

    def step(self) -> None:
        """End the current instruction step."""
        self.steps.append(len(self.asm.children))

    def port(self, name: str, part: ba.Occurrence, at, axis: str) -> None:
        """Expose a free pin hole (its mouth) or axle end (its tip) at `at`, pointing out along `axis`."""
        out = np.array(AXES[axis])
        for c in part.connectors():
            if c.type not in ("socket", "axle") or abs(np.dot(c.axis, out)) < 1 - 1e-9:
                continue
            reach = c.length
            if c.type == "axle":  # BrickNet's axle label stops at the bevel; the port is the physical tip.
                lo, hi = ba.measure(part)
                reach = float(max(np.multiply(np.subtract(hi, c.at), out).sum(),
                                  np.multiply(np.subtract(lo, c.at), out).sum()))
            mouth = np.add(c.at, reach * out)
            if np.linalg.norm(mouth - at) < 1e-6:
                self.ports.append(Port(name, FAMILY[c.type], [round(float(v), 3) + 0.0 for v in mouth],
                                       [float(v) + 0.0 for v in out]))
                return
        raise ba.NoMate(f"{self.name}: no free-standing {part.what} connector opens at {tuple(at)} along {axis}")

    def posed(self, q: float) -> list[tuple[str, Pose]]:
        """Collider bodies with the mechanism moved to coordinate q."""
        items = bodies(read(self.ldr()))
        for group, displacement in self.motion.groups:
            for occurrence in group:
                stem, pose = items[occurrence.index]
                items[occurrence.index] = stem, displacement(q) @ pose
        return items

    # --- export ----------------------------------------------------------------------

    def ldr(self, studio: bool = False) -> str:
        """Flat LDraw text with the repository header and a 0 STEP after every step.

        Parts carry KG lr:ldrawId ids, or BrickLink Studio's file names if `studio`.
        """
        if not self.steps or self.steps[-1] != len(self.asm.children):
            raise AssertionError("Every part must belong to a closed step")
        lines = [f"0 {self.title}", f"0 Name: {self.name}.ldr", "0 Author: rupam-tinkers",
                 "0 !LDRAW_ORG Unofficial_Model", "0 BFC CERTIFY CCW", ""]
        table = EXPANSION | {stem: ((i, ba.ID),) for stem, i in STUDIO.items()} if studio else EXPANSION
        start = 0
        for end in self.steps:
            for p in ba.parts(self.asm)[start:end]:
                for ldraw_id, offset in table.get(p.stem, ((p.stem, ba.ID),)):
                    world = p.pose @ offset
                    lines.append(line(p.color if ldraw_id != "52629" else kit.part(ldraw_id, self.kit_id).color,
                                      world, ldraw_id))
            lines.append("0 STEP")
            start = end
        return "\n".join(lines) + "\n"


def line(color: int, pose: Pose, ldraw_id: str) -> str:
    numbers = " ".join(f"{v + 0.0:.9f}".rstrip("0").rstrip(".") for v in (round(x, 9) for x in (*pose.t, *pose.rot)))
    return f"1 {color} {numbers} {ldraw_id}.dat"


# --- reading an exported .ldr back ---------------------------------------------------


@dataclass(frozen=True)
class Leaf:
    """One type-1 line: the KG part id and its pose."""

    ldraw_id: str
    color: int
    pose: Pose


def read(text: str) -> list[Leaf]:
    leaves = []
    for raw in text.splitlines():
        t = raw.split()
        if t and t[0] == "1":
            v = list(map(float, t[2:14]))
            r = np.reshape(v[3:], (3, 3))
            u, _, w = np.linalg.svd(r)  # Re-orthogonalise the 9-decimal rotation.
            if np.abs(u @ w - r).max() > 1e-6:
                raise ValueError(f"Not a rigid placement: {raw}")
            leaves.append(Leaf(t[14].removesuffix(".dat"), int(t[1]), Pose(tuple((u @ w).ravel()), tuple(v[:3]))))
    return leaves


def bodies(leaves: list[Leaf]) -> list[tuple[str, Pose]]:
    """Leaves as BrickNet stems with colliders, undoing EXPANSION. Every leaf must be accounted for."""
    out, pending = [], list(leaves)
    extras = []
    for leaf in pending:
        if leaf.ldraw_id in CONTRACTION:
            stem, offset, rest = CONTRACTION[leaf.ldraw_id]
            pose = leaf.pose @ offset.inv
            out.append((stem, pose))
            extras += [(ldraw_id, pose @ o) for ldraw_id, o in rest]
        elif leaf.ldraw_id not in {i for e in EXPANSION.values() for i, _ in e[1:]}:
            out.append((leaf.ldraw_id, leaf.pose))
    for leaf in pending:
        if leaf.ldraw_id in {i for e in EXPANSION.values() for i, _ in e[1:]}:
            hit = next((x for x in extras if x[0] == leaf.ldraw_id and dist(x[1].t, leaf.pose.t) < 1e-3), None)
            if hit is None:
                raise ValueError(f"{leaf.ldraw_id} is not seated in its host part, so it cannot be collision-checked")
            extras.remove(hit)
    if extras:
        raise ValueError(f"Missing {extras[0][0]}")
    return out


def collisions(items: list[tuple[str, Pose]], ignore: set[frozenset[int]] = frozenset()) -> list[tuple[str, str]]:
    """Interpenetrating part pairs by BrickNet's convex colliders, except the index pairs in `ignore`."""
    ids = [load_catalog().stem_to_id[s] for s, _ in items]
    pairs = colliding_pairs(ids, np.array([p.matrix for _, p in items]))
    if pairs is None:
        raise RuntimeError("A part has no collider, so the model was not fully checked")
    return [tuple(f"{items[i][0]}@{tuple(round(v, 1) for v in items[i][1].t)}" for i in pair)
            for pair in pairs if frozenset(pair) not in ignore]


def joints(items: list[tuple[str, Pose]]):
    """BrickNet's detected connection graph."""
    return parse_ldr("0 x\n" + "\n".join(line(16, pose, stem) for stem, pose in items) + "\n")


# --- SHACL design --------------------------------------------------------------------


def turtle(model: Model) -> str:
    """The sub-assembly as an lr:RobotDesign, with quantities and joints measured from the geometry."""
    ns = f"https://rupam-tinkers.github.io/lego-subassemblies-ldr/designs/{model.name}#"
    leaves = read(model.ldr())
    items = bodies(leaves)
    graph = joints(items)
    kg = {stem: EXPANSION.get(stem, ((stem, None),))[0][0] for stem, _ in items}
    uri = {i: str(kit.part(i, model.kit_id).uri) for i in {leaf.ldraw_id for leaf in leaves}}
    motors = [i for i, (stem, _) in enumerate(items) if "Motor" in kit.part(kg[stem], model.kit_id).classes]

    def tag(ldraw_id: str) -> str:
        return f"d:part_{ldraw_id}"

    has = {"hasPartUsage": [], "hasConnection": [], "hasGearMesh": [], "hasMotorMount": [], "hasDriveWheel": []}
    body = []
    motor_ids = {kg[items[i][0]] for i in motors}
    for ldraw_id, n in sorted(Counter(leaf.ldraw_id for leaf in leaves).items()):
        if ldraw_id not in motor_ids:  # Motors get one usage each, so each needs its own mount.
            has["hasPartUsage"].append(tag(ldraw_id))
            body.append(f"{tag(ldraw_id)} a lr:PartUsage ; lr:usesPart <{uri[ldraw_id]}> ; lr:usedQuantity {n} .")
    usage = {}
    for n, i in enumerate(motors, 1):
        usage[i] = f"d:motor_{n}"
        has["hasPartUsage"].append(usage[i])
        body.append(f"{usage[i]} a lr:PartUsage ; lr:usesPart <{uri[kg[items[i][0]]]}> ; lr:usedQuantity 1 .")
        has["hasMotorMount"].append(f"d:mount_{n}")
        body.append(f"d:mount_{n} a lr:MotorMount ; lr:motorUsage {usage[i]} ; "
                    f"lr:anchorCount {len(anchors(items, graph, i))} .")
    seen = {}
    for e in graph.edges:
        types = [(j, connector(items, j, c).type) for j, c in ((e["a"], e["a_conn"]), (e["b"], e["b_conn"]))]
        male = next((x for x in types if x[1] in ("pin", "axle", "stud")), types[0])
        female = types[1] if male is types[0] else types[0]
        ends = [usage.get(j, tag(kg[items[j][0]])) for j, _ in (male, female)]
        # An axle turning in a round hole is a bearing: BrickNet types it axle-in-pin-hole, the KG's
        # families would call it a mismatch, so only same-family joints are asserted.
        # A tyre on its rim is not a connector joint at all.
        if male[1] in FAMILY and FAMILY[male[1]] == FAMILY.get(female[1]):
            seen[(*ends, FAMILY[male[1]])] = None
    for n, (a, b, family) in enumerate(seen, 1):
        has["hasConnection"].append(f"d:joint_{n}")
        body.append(f'd:joint_{n} a lr:PortConnection ; lr:fromUsage {a} ; lr:toUsage {b} ; '
                    f'lr:connectorFamily "{family}" ; lr:targetSocketFamily "{family}" .')
    for n, (driver, driven) in enumerate(model.meshes, 1):
        has["hasGearMesh"].append(f"d:mesh_{n}")
        body.append(f"d:mesh_{n} a lr:GearMesh ; lr:driverPart <{uri[driver.what]}> ; lr:drivenPart "
                    f"<{uri[driven.what]}> ; lr:centerDistanceLDU {dist(driver.pose.t, driven.pose.t):.3f} .")
    for side, (wheel, ratio) in model.wheels.items():
        has["hasDriveWheel"].append(f"d:{side}_wheel")
        body.append(f'd:{side}_wheel a lr:DriveWheel ; lr:side "{side}" ; lr:wheelPart <{uri[wheel.what]}> ; '
                    f"lr:effectiveGearRatio {ratio} .")
    links = " ;\n    ".join(f"lr:{p} " + " , ".join(v) for p, v in has.items() if v)
    return "\n".join([
        "@prefix lr: <https://rupam-tinkers.github.io/lego-robotics-kg/ontology#> .",
        "@prefix rdfs: <http://www.w3.org/2000/01/rdf-schema#> .",
        f"@prefix d: <{ns}> .", "",
        f'd:design a lr:RobotDesign ;\n    rdfs:label "{model.title}" ;\n    {links} .', "", *body]) + "\n"


def connector(items, i: int, native: int) -> ba.Connector:
    return ba.connectors(items[i][0])[native]


def on_output_hub(motor: str, hole: ba.Connector) -> bool:
    """Whether a motor's pin hole turns with its output instead of being part of the housing."""
    x, y, z = hole.at
    if motor == "95658":  # EV3 large: four holes around the shaft, which runs along X.
        return abs(hole.axis[0]) > 0.9 and np.hypot(y, z) < 25
    if motor == "99455":  # EV3 medium: only the cross hole turns.
        return False
    return y < -35 and abs(hole.axis[1]) > 0.9  # SPIKE: holes along the shaft, y = -40.


def anchors(items, graph, motor: int) -> set[int]:
    """Pins that fix a motor's housing to at least one other part (its output hub does not count)."""
    neighbours: dict[int, list[tuple[int, int]]] = {}  # part -> (own connector, other part)
    for e in graph.edges:
        neighbours.setdefault(e["a"], []).append((e["a_conn"], e["b"]))
        neighbours.setdefault(e["b"], []).append((e["b_conn"], e["a"]))
    out = set()
    for c, pin in neighbours.get(motor, ()):
        hole = connector(items, motor, c)
        if hole.type == "socket" and not on_output_hub(items[motor][0], hole) and any(j != motor for _, j in neighbours[pin]):
            out.add(pin)
    return out
