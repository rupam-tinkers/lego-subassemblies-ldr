"""Read-only view of the SPIKE Prime and EV3 kits in the lego-robotics-kg knowledge graph.

The KG checkout is $LEGO_KG_DIR, defaulting to the sibling ../lego-robotics-kg (the
same convention as lego-kg-mcp). Nothing from the KG is copied into this repository.
"""

import os
from dataclasses import dataclass
from functools import lru_cache
from pathlib import Path

from rdflib import Graph, URIRef

ROOT = Path(__file__).resolve().parents[1]
KG_DIR = Path(os.environ.get("LEGO_KG_DIR", ROOT.parent / "lego-robotics-kg")).resolve()
ONTOLOGY = KG_DIR / "ontology" / "robotics_ontology.ttl"
SPIKE, EV3 = "45678-1", "31313-1"
KITS = {SPIKE: KG_DIR / "data" / "spike_prime_45678.ttl", EV3: KG_DIR / "data" / "ev3_31313.ttl"}
SHAPES = KG_DIR / "ontology" / "constraints.shacl.ttl"

PREFIXES = """
PREFIX lr: <https://rupam-tinkers.github.io/lego-robotics-kg/ontology#>
PREFIX rdf: <http://www.w3.org/1999/02/22-rdf-syntax-ns#>
PREFIX rdfs: <http://www.w3.org/2000/01/rdf-schema#>
"""

# The KG stores Rebrickable's headline colour. These electric parts have the accent colour
# (azure back, yellow base) baked into their LDraw files, and colour 16 paints the white shell.
SHELL_COLOR = {"54696p01c01": 15, "54675c01": 15, "37308c01": 15, "45601": 15}


@dataclass(frozen=True)
class KitPart:
    uri: URIRef
    ldraw_id: str
    name: str
    quantity: int
    color: int
    teeth: int | None
    classes: frozenset[str]


@lru_cache(maxsize=None)
def graph(kit_id: str = SPIKE) -> Graph:
    """Ontology plus one kit's instance graph."""
    missing = [p for p in (ONTOLOGY, KITS[kit_id], SHAPES) if not p.is_file()]
    if missing:
        raise FileNotFoundError(f"{missing[0]} not found; set LEGO_KG_DIR to a lego-robotics-kg checkout")
    g = Graph()
    for path in (ONTOLOGY, KITS[kit_id]):
        g.parse(path, format="turtle")
    return g


@lru_cache(maxsize=None)
def parts(kit_id: str = SPIKE) -> dict[str, KitPart]:
    """{ldrawId: KitPart} for every part of a kit."""
    out = {}
    for row in graph(kit_id).query(PREFIXES + """
        SELECT ?p ?ld ?name ?q ?c ?t WHERE {
          ?p lr:ldrawId ?ld ; lr:partName ?name ; lr:inKitQuantity ?q ; lr:ldrawColorCode ?c .
          OPTIONAL { ?p lr:hasToothCount ?t }
        }"""):
        classes = frozenset(
            str(r.c).rsplit("#", 1)[-1]
            for r in graph(kit_id).query(PREFIXES + "SELECT ?c WHERE { ?p rdf:type/rdfs:subClassOf* ?c }",
                                   initBindings={"p": row.p})
            if isinstance(r.c, URIRef)
        )
        ld = str(row.ld).removesuffix(".dat")
        out[ld] = KitPart(row.p, ld, str(row.name), int(row.q), SHELL_COLOR.get(ld, int(row.c)),
                          None if row.t is None else int(row.t), classes)
    return out


def part(ldraw_id: str, kit_id: str = SPIKE) -> KitPart:
    try:
        return parts(kit_id)[ldraw_id]
    except KeyError:
        raise KeyError(f"{ldraw_id} is not an lr:ldrawId in the {kit_id} kit graph") from None
