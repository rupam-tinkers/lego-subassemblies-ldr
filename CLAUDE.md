# CLAUDE.md — lego-subassemblies-ldr

## Repository Purpose
Standalone library of collision-checked, kit-grounded mechanical sub-assemblies for LEGO Education SPIKE Prime (`45678-1`) and MINDSTORMS EV3 (`31313-1`) in LDraw (`.ldr`) format, paired with a machine-readable port manifest (`ports.json`). Downstream consumers—specifically `lego-kg-mcp` (`assemble_submodels`) and `lego-robotics-ai` (Three.js 3D viewer)—rely on the `.ldr` files and `ports.json` contract in this repository.

## Python Runtime
Always use the `lego-ai` Conda environment interpreter (which includes `bricknet`, `brickagent`, and `pybullet`):
- Interpreter: `/opt/homebrew/Caskroom/miniconda/base/envs/lego-ai/bin/python`
- Pytest: `/opt/homebrew/Caskroom/miniconda/base/envs/lego-ai/bin/pytest`

## Directory Layout
- `builders/` — One deterministic module per sub-assembly, each exposing `build() -> Model`, plus `model.py` (typed joins, collision checks, LDraw/port/SHACL export), `kit.py` (read-only KG access via `LEGO_KG_DIR`, default `../lego-robotics-kg`) and `render.py`.
- `subassemblies/` — Exported `.ldr` models with `0 STEP` markers, using KG `lr:ldrawId` part ids. Source of truth for `ports.json`, Three.js `LDrawLoader` and all checks.
- `subassemblies/StudioCompatible/` — Generated copies of the same models with BrickLink Studio's part ids. For opening in Studio only; never edit by hand or feed to KG tools.
- `ports.json` — Machine-readable manifest of external attachment ports per sub-assembly.
- `renders/` — Multi-angle PNG renders generated via `ldraw-mcp` (headless Blender) for visual verification.
- `tests/` — `pytest` suite verifying `bricknet` convex-collider clearance, `ports.json` schema validity, and the part limits of each module's set.

## `ports.json` Contract
Every sub-assembly in `subassemblies/*.ldr` must have a matching top-level key in `ports.json` following this schema:
```json
{
  "DriveBase_2Wheel": {
    "ldr_file": "subassemblies/DriveBase_2Wheel.ldr",
    "ports": [
      {
        "port_name": "front_center_pin",
        "connector_family": "Pin",
        "position_ldu": [0.0, 0.0, 80.0],
        "axis": [0.0, 0.0, 1.0]
      }
    ]
  }
}
```
- `connector_family` MUST be one of BrickNet's 5 canonical values: `"Pin"`, `"Axle"`, `"Stud"`, `"Hinge"`, or `"Ball"`.
- `position_ldu` is in LDraw Units (`20 LDU = 1 stud`) relative to the sub-assembly's local origin.
- `axis` is a unit direction vector pointing outward from the socket/connector.
- `Pin` ports are round holes and `position_ldu` is the hole mouth; `Axle` ports are protruding axles and `position_ldu` is the tip. Mated ports have equal positions and opposite axes.
- Module rear ports use X = ±40 LDU so they match the front of `DriveBase_2Wheel`. Frame: +X right, +Y down, +Z front.

## Engineering Rules & Guardrails
1. **Kit-Grounded Parts Only:** Query `lego-kg-mcp` (`list_remaining_parts` / `query_kg_sparql`) before writing builders. Never use `.dat` part IDs absent from the module's kit graph (`Model.kit_id`: `kit.SPIKE` or `kit.EV3`, in `lego-robotics-kg/data/`) or exceed `:inKitQuantity`.
2. **Typed Connector Assembly:** Use `brickagent` / `bricknet` typed attachment APIs rather than hand-coding 9-value LDraw rotation matrices.
3. **Zero Part Interpenetration:** Every `.ldr` file must pass `bricknet` convex-collider checks with zero collisions before committing.
4. **LDraw & Instruction Formatting:** Include standard LDraw headers (`0 Name:`, `0 Author: rupam-tinkers`, `0 !LDRAW_ORG Unofficial_Model`), valid LDraw color codes, and `0 STEP` markers between logical assembly steps.
5. **Keep `ports.json` Synchronized:** Any change to `builders/*.py` or `subassemblies/*.ldr` must regenerate `ports.json` and pass `pytest`.

6. **Add parts with `Model.join`:** give the grid position and a `turn(...)` orientation; it attaches through the matching BrickNet connectors and raises `NoMate` if there is no real joint. Only the first part uses `Model.root`. Close every instruction step with `Model.step()`.
7. **KG ids vs. colliders:** `54696p01c01`, `54675c01` and `37308c01` have no BrickNet collider. Build with the cable-less bodies (`54696p01`, `54675`, `37308`); `EXPANSION` in `model.py` writes the KG id on export. The castor is built as `39370c01` and exported as `39370` + `52629`.
8. **Mechanisms declare a `Motion`:** list the moving groups and stroke so the tests can check clearance over the whole range.
9. **Motor output hubs are one stud deep:** an axle that goes further collides with the motor body. Equal-size kit gears never mesh at whole-stud spacing (see `grabber.py`).
10. **Studio ids:** Studio draws ids missing from its library as "?" NullBricks. When a builder uses a new part, the `test_studio_*` tests show whether it needs an entry in `STUDIO` in `model.py`.

11. **EV3 modules:** names start with `EV3_`. The motors' cable sockets must stay free: they are part of the colliders, the cables are not. Keep 1 stud under the brick for the rechargeable battery (LDraw `95656`), which its collider leaves out. The first real build showed that the motor cables end at the back, next to the moving arm: leave them a route on the side without the arm. Put tyres on with `Model.tyre`. An axle and the parts keyed to it by a cross hole must have the same angle; the colliders show it when they do not.

## Common Commands
- Regenerate `.ldr` files, `StudioCompatible/` and `ports.json`: `/opt/homebrew/Caskroom/miniconda/base/envs/lego-ai/bin/python -m builders`
- Regenerate renders: `/opt/homebrew/Caskroom/miniconda/base/envs/lego-ai/bin/python -m builders.render [NAME ...]`
- Print a design for `validate_design_shacl`: `/opt/homebrew/Caskroom/miniconda/base/envs/lego-ai/bin/python -m builders --turtle NAME`
- Run collision and schema tests: `/opt/homebrew/Caskroom/miniconda/base/envs/lego-ai/bin/pytest`
- Inspect `brickagent` / `bricknet` API: `/opt/homebrew/Caskroom/miniconda/base/envs/lego-ai/bin/python -c "import bricknet, brickagent; print(dir(bricknet), dir(brickagent))"`
