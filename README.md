# lego-subassemblies-ldr

A reusable library of collision-checked, kit-grounded mechanical robotics sub-assemblies for LEGO Education SPIKE Prime (`45678-1`) and MINDSTORMS EV3 (`31313-1`) in **LDraw (`.ldr`)** format, complete with a machine-readable **external attachment port manifest (`ports.json`)**.

Instead of asking an LLM to calculate raw 3D rotation matrices from scratch, this repository provides pre-validated building blocks—built with [`BrickNet` / `BrickAgent`](https://github.com/kulits/BrickNet)—that higher-level agents and MCP tools can compose deterministically by snapping typed connectors (`Pin`, `Axle`, `Stud`, `Hinge`, `Ball`).

> **Live Showcase & 3D Viewer:** [rupam-tinkers.github.io/lego-robotics-ai](https://rupam-tinkers.github.io/lego-robotics-ai/)

---

## Sub-Assembly Catalog

Each sub-assembly uses only the parts of one set. Names that start with `EV3_` are for **MINDSTORMS EV3 (`31313-1`)**, the others for the **SPIKE Prime Core Set (`45678-1`)**. All pass convex-collider intersection checks, and include `0 STEP` markers for automatic instruction generation in BrickLink Studio.

| Sub-Assembly | Parts | Mechanical Function | Exposed Ports |
| :--- | :--- | :--- | :--- |
| [`DriveBase_2Wheel`](subassemblies/DriveBase_2Wheel.ldr) | 33 | Large Hub on a 7×11 frame, two medium motors held by 6 pins each, direct-drive wheels and a rear ball castor | 22 `Pin`: front, rear, top |
| [`GearBox_3to1`](subassemblies/GearBox_3to1.ldr) | 13 | 12T driving 36T at 60 LDU between two 1×11 beams; flat rear face | Input and output `Axle`, 8 frame `Pin` (front, rear) |
| [`RackPinionLift`](subassemblies/RackPinionLift.ldr) | 34 | Large motor, 12T pinion and 1×13 gear rack lift a carriage 4 studs along two guide axles | 6 rear `Pin`, 2 `Pin` on the moving carriage |
| [`ColorSensorMount`](subassemblies/ColorSensorMount.ldr) | 18 | Holds the Color Sensor facing down, lens 21 LDU (1 stud) above the mat | 3 rear `Pin` |
| [`SimpleGrabber`](subassemblies/SimpleGrabber.ldr) | 40 | Large motor closes two mirrored jaws, synchronised by a bevel idler; each jaw swings 65° | 6 rear `Pin` |
| [`EV3_DriveBase`](subassemblies/EV3_DriveBase.ldr) | 54 | EV3 Brick on two large motors, direct-drive wheels at the back, two support wheels in front | 10 `Pin`: front, rear |
| [`EV3_ArmLift`](subassemblies/EV3_ArmLift.ldr) | 11 | Medium motor turns an arm with two hooks, from the ground to 60° above level | 3 `Pin` |
| [`EV3_ColorSensorMount`](subassemblies/EV3_ColorSensorMount.ldr) | 4 | Holds the EV3 Color Sensor facing down, lens 24 LDU (about 1 cm) above the mat | 2 rear `Pin` |

| | |
| :---: | :---: |
| ![Drive base](renders/DriveBase_2Wheel.png) | ![Gearbox](renders/GearBox_3to1.png) |
| ![Rack lift](renders/RackPinionLift.png) | ![Color sensor mount](renders/ColorSensorMount.png) |
| ![Grabber](renders/SimpleGrabber.png) | ![EV3 drive base](renders/EV3_DriveBase.png) |
| ![EV3 arm lift](renders/EV3_ArmLift.png) | ![EV3 color sensor mount](renders/EV3_ColorSensorMount.png) |

### Building a Robot From One SPIKE Prime Set

The drive base uses both medium motors, so the lift and the grabber both use the kit's single large motor: pick one per robot. The drive base plus any one module fits within one set, as does drive base + lift + sensor mount. Drive base + sensor mount + gearbox is one blue 3L pin (`6558`) short, and drive base + sensor mount + grabber is short two `6558` and two 1×5 beams (`32316`).

Tested ways to attach each module to the front of the drive base:

| Module ports | Drive base ports |
| :--- | :--- |
| `ColorSensorMount` `rear_mount_left/right` | `front_frame_left/right` (keeps the 21 LDU sensing gap) |
| `GearBox_3to1` `rear_frame_left/right` | `front_frame_left/right` |
| `RackPinionLift` `rear_lower_*` and `rear_middle_*` | `front_hub_lower_*` and `front_hub_upper_*` |
| `SimpleGrabber` `rear_lower_left/right` | `front_hub_upper_left/right` |

### Building the EV3 Rover

`EV3_DriveBase`, `EV3_ArmLift` and `EV3_ColorSensorMount` together fit within one 31313 set. The rover passes the collision, stock and stability checks. It was **built with real bricks** on 1 January 2027: everything went together as designed, and it is solid and stable. It has not run a program yet. See the [photos](https://rupam-tinkers.github.io/lego-robotics-ai/story.html#ev3-build) and the [build report](https://github.com/rupam-tinkers/lego-robotics-kg/blob/main/docs/physical_audit_ev3_rover.md).

| Module ports | Drive base ports |
| :--- | :--- |
| `EV3_ArmLift` `rear_right`, `rear_left` and `side` | `rear_left`, `rear_center` and `rear_side` (the module faces backwards) |
| `EV3_ColorSensorMount` `rear_left/right` | `front_lower_left/right` |

- **Lift:** it has no gear or rack that can break. The arm stops on the ground or on the brick, and the motor stalls. Start the program with the arm level, and keep it within 50° each way.
- **Its motor** is held by the three pins that attach the module, so the module alone does not pass the two-pin motor rule; the whole robot does.
- **Batteries:** the brick sits one stud above its frame, so the thicker rechargeable battery fits too.
- **Cables** are not drawn. The motors' sockets are at the front, the brick's motor ports at the back. The sensor's socket points up. All ports are easy to reach, but the motor cables end at the back, where the arm moves. Run them along the right side, between the brick and the motors, because the arm is on the left. Then move the arm by hand through its whole travel to check that nothing catches.
- **Color sensor:** its last steps show the sensor before the parts that hold it. Look at the finished model first.

---

## Repository Structure

```text
lego-subassemblies-ldr/
├── builders/
│   ├── drive_base.py, gearbox.py, rack_lift.py, sensor_mount.py, grabber.py
│   ├── ev3_drive_base.py, ev3_arm_lift.py, ev3_sensor_mount.py
│   ├── model.py              # Grid-checked typed joints, collision checks, LDraw/port/SHACL export
│   ├── kit.py                # Read-only access to the lego-robotics-kg graph
│   └── render.py             # PNG renders through ldraw-mcp
├── subassemblies/            # Exported .ldr models with 0 STEP directives (LDraw part ids)
│   └── StudioCompatible/     # The same models with BrickLink Studio's part ids
├── renders/                  # Three-angle PNG renders
├── tests/test_subassemblies.py
├── ports.json                # External attachment port coordinates (LDU) and orientation axes
├── CLAUDE.md                 # Agent conventions and schema guardrails
└── README.md
```

---

## Port Manifest (`ports.json`)

`ports.json` exposes each sub-assembly's valid connection interfaces in LDraw Units (`20 LDU = 1 stud`) so composition tools in `lego-kg-mcp` can snap modules together mathematically:

```json
{
  "ColorSensorMount": {
    "ldr_file": "subassemblies/ColorSensorMount.ldr",
    "ports": [
      {
        "port_name": "rear_mount_left",
        "connector_family": "Pin",
        "position_ldu": [-40.0, -110.0, -90.0],
        "axis": [0.0, 0.0, -1.0]
      },
      {
        "port_name": "rear_mount_right",
        "connector_family": "Pin",
        "position_ldu": [40.0, -110.0, -90.0],
        "axis": [0.0, 0.0, -1.0]
      }
    ]
  }
}
```

*(The center port is omitted here.)*

- **Frame:** LDraw axes, +X right, +Y down, +Z front. `DriveBase_2Wheel` and `ColorSensorMount` have the ground at Y = 0.
- **`Pin` ports are round holes.** `position_ldu` is the mouth of the hole, exactly where the collar of a half-inserted `61332` pin sits. **`Axle` ports are protruding axles**, and the position is the tip.
- **To mate two `Pin` ports,** move one module until the positions coincide and the axes point in opposite directions, then add one `61332` pin centred on that point. For the EV3 modules use the same pin's other version, `2780`. Use at least two ports per module.
- The carriage ports of `RackPinionLift` are given at mid-stroke and move ±40 LDU in Y.

---

## Quickstart & Verification

### 1. Prerequisites
- **Python 3.11** with `bricknet`, `brickagent`, `pybullet`, `rdflib`, `pyshacl`, and `pytest` installed
- BrickNet mesh colliders downloaded (`python -m bricknet fetch-meshes`)
- A [`lego-robotics-kg`](https://github.com/rupam-tinkers/lego-robotics-kg) checkout next to this repository, or `LEGO_KG_DIR` pointing to one
- *(Optional)* Blender, the LDraw library, `fastmcp` and `ldraw-mcp` to regenerate renders
- *(Optional)* [BrickLink Studio](https://www.bricklink.com/v3/studio/download.page) to inspect `.ldr` files and export printable PDF instructions

### 2. Run Collision & Schema Tests

```bash
pytest
```

The suite reads the committed `.ldr` files and checks collisions, joints, kit quantities, SHACL rules and ports. It also moves each mechanism through its full stroke and mounts every module on the drive base.

### 3. Regenerate

```bash
python -m builders                     # .ldr files, StudioCompatible/ and ports.json
python -m builders.render              # renders/*.png
python -m builders --turtle SimpleGrabber   # the design as RDF for validate_design_shacl
```

### 4. Open in BrickLink Studio
Open the files in [`subassemblies/StudioCompatible/`](subassemblies/StudioCompatible/) in **BrickLink Studio** to inspect the 3D geometry, run Studio's built-in collision/connectivity check, or switch to **Instruction Maker** to view the auto-stepped build manual.

Do not use the files directly under `subassemblies/` in Studio. They use official LDraw part ids, which the knowledge graph, collision checks and renders rely on. Studio has its own part library, so it draws five of those ids as red "?" **NullBricks** and shows the Color Sensor 49 LDU out of place. The `StudioCompatible/` copies have the same geometry and steps, with these ids:

| Part | LDraw id | Studio id |
| :--- | :--- | :--- |
| Friction pin | `61332` | `2780` |
| SPIKE Prime hub | `45601` | `bb1142c01` |
| Drive wheel | `39367p01` | `39367pb01` |
| Medium motor | `54696p01c01` | `54696` (no cable) |
| Large motor | `54675c01` | `54675` (no cable) |
| Color Sensor | `37308c01` | `37308c01` (no cable, different origin) |

If Studio is installed, `pytest` checks every part against its library. Set `STUDIO_LDRAW_DIR` if it is not in `/Applications/Studio 2.0/ldraw`.

---

## What the Checks Do Not Cover

- **Cables.** The kit's motors and Color Sensor are LDraw shortcuts that include a coiled cable in one fixed pose. BrickNet has colliders for the rigid bodies only, so cables are not collision-checked; route them by hand.
- **Bevel and rack meshes in SHACL.** `lr:GearMesh` describes parallel gears with tooth counts. The grabber's right-angle bevel meshes and the lift's rack mesh do not fit that shape, so they are checked geometrically but not declared in the RDF designs.
- **Strength and friction.** Nothing here measures payload, grip force or backlash.

---

## Related Repositories

- [`rupam-tinkers/lego-robotics-kg`](https://github.com/rupam-tinkers/lego-robotics-kg) — W3C OWL ontology, Rebrickable ETL, SPIKE Prime RDF dataset, and SHACL shapes
- [`rupam-tinkers/lego-kg-mcp`](https://github.com/rupam-tinkers/lego-kg-mcp) — Standalone `FastMCP` server for SPARQL queries, `pySHACL` validation, and sub-assembly composition
- [`rupam-tinkers/lego-robotics-ai`](https://github.com/rupam-tinkers/lego-robotics-ai) — Project showcase, interactive 3D viewer, and build logs