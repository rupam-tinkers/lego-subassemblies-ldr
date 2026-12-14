"""Regenerate subassemblies/*.ldr, their BrickLink Studio copies and ports.json, or print a SHACL design.

    python -m builders                    # write the .ldr files, StudioCompatible/ and ports.json
    python -m builders --turtle NAME      # print NAME as an lr:RobotDesign
"""

import argparse
import json

from . import build_all
from .kit import ROOT
from .model import bodies, collisions, read, turtle


def manifest() -> str:
    """ports.json text."""
    return json.dumps({
        name: {"ldr_file": f"subassemblies/{name}.ldr", "ports": [vars(p) for p in m.ports]}
        for name, m in build_all().items()
    }, indent=2) + "\n"


def main() -> None:
    parser = argparse.ArgumentParser(prog="builders", description=__doc__.splitlines()[0])
    parser.add_argument("--turtle", metavar="NAME", choices=list(build_all()))
    args = parser.parse_args()
    if args.turtle:
        print(turtle(build_all()[args.turtle]), end="")
        return
    out = ROOT / "subassemblies"
    (out / "StudioCompatible").mkdir(exist_ok=True)
    for name, m in build_all().items():
        text = m.ldr()
        if hits := collisions(bodies(read(text))):
            raise SystemExit(f"{name}: not written, parts interpenetrate: {hits}")
        (out / f"{name}.ldr").write_text(text, newline="\n")
        (out / "StudioCompatible" / f"{name}.ldr").write_text(m.ldr(studio=True), newline="\n")
        print(f"{name}: {len(read(text))} parts, {len(m.steps)} steps, {len(m.ports)} ports")
    (ROOT / "ports.json").write_text(manifest(), newline="\n")


if __name__ == "__main__":
    main()
