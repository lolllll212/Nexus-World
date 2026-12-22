# Nexus-World — Godot AI Virtual Lab (v3.3)

A Godot 4.x multi-dimensional lab built on top of the live Nexus
Trunk: a lit 3D stage (procedural sky, infinite shader grid, soft
shadows, damped orbital camera) where you can place **2D workplanes,
3D primitives, live-projected 4D hyper-objects, imported GLBs and
Nexus voxel prototypes**, attach composable **tech components**
(thrusters, hinges, sensors, logic gates, force-field emitters,
energy conduits, PID stabilizers), and run **SIMULATE** physics
tests with snapshot metrics. Everything an AI agent says is
validated before it touches the stage, scenes serialize to plain
JSON, and a headless batch runner evaluates many designs at once.

## Run it (Windows-friendly, 3 steps)

1. Build the engine (repo root): `make` — or on Windows with MSVC,
   build the CMake target (`nexus_world.dll`) and point Python at it
   (`NEXUS_WORLD_LIB` / the loader in `python/nexus_env.py`).
2. Start the bridge: `python python/godot_bridge.py`
   (listens on `127.0.0.1:31337`, exports `godot/world.glb`).
3. Open `godot/project.godot` in Godot 4.x and press **Play**.

Without effects of order: the UI also works if you open it first —
it shows "Bridge offline" and reconnects as soon as the bridge
starts.

## The stage

- **`SubViewportContainer` viewport** — Forward+ renderer,
  procedural sky, one directional light with soft shadows, and an
  infinite-grid shader floor (minor/major lines fading to the
  horizon). The Nexus world GLB hot-reloads into the stage whenever
  the bridge bumps its revision counter.
- **Orbital camera rig** — middle/right-drag orbit, `Shift`+drag
  pan, wheel zoom, all damped; `F` focuses the selection (or the
  agent). The camera can follow the agent (toggle in the Nexus
  tab, on by default).
- **Picking & dragging** — click objects (sphere-approximated
  raycast, works for every dimension). Drag to move along the
  ground plane (height is set in the Inspector). Snapping has an
  on/off toggle with 0.25 / 0.5 / 1 m steps, plus 15° / 45° /
  off rotation snapping. `Ctrl+D` duplicates, `Delete` removes
  (Nexus prototypes clear their voxels too), `Esc` exits SIMULATE.
- **Undo/redo** — coalesced per interaction (a whole drag or slider
  sweep is one entry). `Ctrl+Z` / `Ctrl+Shift+Z` / `Ctrl+Y`.

## Dimensions

Every object is dimension-tagged (2, 3 or 4):

- **2D** — planar workplanes (`XZ` ground plane or `XY` wall) for
  sketches, conveyor layouts and puzzle-style mechanisms.
- **3D** — box/sphere/cylinder/capsule/torus primitives.
- **4D** — tesseract, 5-cell, 16-cell and hypersphere projected
  live from 4D: six plane rotations (XY/XZ/XW/YZ/YW/ZW angles +
  speeds you can animate), a **W-slice** scrubber that moves the
  object through its 4th axis so cross-sections swell and shrink,
  and perspective projection distance. Wireframe + translucent
  faces render the projection.

## Inspector + hierarchy

The right panel has a **Hierarchy** tree (click to select, `+`
expands components) and tabs for the **Inspector**:

- transform (position/rotation/scale), material (albedo/roughness/
  metallic), physics (mass/friction/bounce/static/energy pool),
- attached tech components with their live parameter editors
  (float/bool/enum/vec3 schemas),
- 4D controls (angles, speeds, W-slice, projection distance) for
  hyper-objects,
- Nexus prototype info (stamped cells, voxel-clear on delete).

Edits are undoable and validated: malformed values are rejected
with a log line instead of breaking the stage.

## Scenes (validated JSON)

- **Save / Load** a `nexus_scene` v1.0 document (menu in the left
  panel's Files section). Loading runs `SceneSerializer.validate()`
  first — schema, ids, ranges, tech params — and refuses invalid
  data with readable errors, so AI-generated scenes can never crash
  the lab.
- **Export stage GLB** writes the current editor objects as one
  `.glb`; **Import GLB** drops a model onto the stage as an
  editable object (re-imported from disk on scene load).

## Tech components

Attach modules to any object; in SIMULATE they act on real
RigidBodies every physics tick:

| Component | Behaviour |
|---|---|
| `thruster` | Force (N) along a local direction; optional PID scaling and logic gating; drains the assembly energy pool |
| `hinge_actuator` | Torque about a local axis; optional sine oscillation — wheels, joints, rotors |
| `proximity_sensor` | 0..1 output by distance to the nearest other object (feeds logic gates) |
| `force_field_emitter` | Repel/attract field with linear falloff over a radius |
| `energy_conduit` | Transfers J/s from a linked source object into this assembly |
| `logic_gate` | AND/OR/NOT/XOR over linked sensor input or manual A/B |
| `pid_stabilizer` | Tilt/spin feedback factor for linked thrusters |

## AI blueprint bridge

Nexus (or any client) drives the lab through the same TCP bridge:

- `ai_push {blueprint}` — queue a structured assembly
  (`{"op":"assemble", "base":{...}, "components":[...],
  "extra_objects":[...]}`) or `{"text": "build a drone with four
  600N thrusters wired to a PID stabilizer"}`.
- The UI polls `poll_ai`, builds the blueprint (unknown techs are
  skipped, params clamped to schema), and reports back with
  `ai_result {ok, message, objects}` — readable by Nexus from any
  status snapshot.
- The left panel has the same tools for humans: preset buttons
  (Quadcopter / Rover / Station) and a natural-language box. The
  text parser understands counts ("four thrusters"), sides
  ("rear-mounted"), thrust values ("600N"), materials/colors,
  sensors, gates, hinges, conduits and batteries.

## SIMULATE + snapshot testing

`Enter SIMULATE` wraps every editor object in a physics body
(dynamic or static per its physics settings), spawns the floor,
and runs the tech components. The metrics readout tracks sim time,
**max tilt (°), max displacement (m), top speed (m/s), cumulated
component energy and physics steps**; exiting logs a one-line
summary. A time-scale slider (×0.25–×20) fast-forwards via
`Engine.time_scale`. `Exit SIMULATE` restores the exact pre-test
snapshot — nothing is destroyed.

## Headless batch runner (Phase 5)

Evaluate many designs without opening the editor:

```
godot --headless --path godot --script res://scripts/batch_runner.gd -- \
    --designs designs.json --out results.json --seconds 3 --timescale 20
```

`designs.json` is `{"designs": [{"name": ..., "blueprint": {...} |
"scene": <nexus_scene> | "text": "..."}]}`; `results.json` carries
per-design `{name, ok, verdict (stable/moved/unstable), metrics,
errors}`. The in-editor **Run Batch Test** button runs the same
pipeline on the current blueprint.

## Nexus Trunk panel

Previous capabilities are unchanged and live on the left/right
panels: environment (weather/gravity/wind/time-of-day), world
generation by seed, every engine tool (spawn/sculpt/collect/place/
ignite/creature/blast/rope/grab/weld/rotate/repair/wire), the
**prototype library** (stamp built-ins or Nexus-saved structures,
capture the 5×4×5 around the agent), live telemetry/perf, WASD
movement with auto-run follow, and the egocentric occupancy
minimap with height-slice selection. `apply_prototype` /
`save_prototype` responses now also include `proto_cells` +
`proto_origin`, which the lab uses to register stamped prototypes
as first-class editor objects.

## How it works

```
Godot lab (godot/scripts/main.gd + modules)
  │  TCP 127.0.0.1:31337, newline-delimited JSON
  ▼
python/godot_bridge.py ── NexusWorld (the Trunk, ctypes → C engine)
  │  exports world.glb on every structural revision
  ▼
godot/world.glb ──▶ hot-reloaded into the stage (GLTFDocument)
```

Bridge commands: `ping`, `status`, `reset{seed}`, `act{tool_op,
tool_param, move, look}`, `step{n}`, `set_weather`, `set_gravity`,
`set_wind`, `set_time`, `set_substeps`, `gen_terrain`,
`gen_structures`, `apply_prototype{name}`, `save_prototype{name}`,
`delete_prototype`, `list_prototypes`, `export`, `ai_push`,
`poll_ai`, `ai_result`. Every response is a full status snapshot
(tick/hash/agent pose/proprio/telemetry/occ bitstring/revision/
perf, plus `ai_result`/`ai_queued`).

## Files

- `Main.tscn` — root scene (TopBar, LeftPanel, SubViewport stage,
  RightPanel with Hierarchy + Inspector/Nexus tabs; all content
  built in code).
- `scripts/main.gd` — stage, bridge client, picking/dragging,
  undo, panels, SIMULATE control.
- `scripts/camera_rig.gd` — damped orbit/pan/zoom/focus rig.
- `scripts/editor_object.gd` / `editor_factory.gd` — object model
  and dictionary→node constructors (incl. GLB re-import).
- `scripts/hyper_object_4d.gd` — 4D polytopes + projection.
- `scripts/tech_component.gd` + `scripts/tech/*.gd` — the seven
  composable tech modules.
- `scripts/scene_serializer.gd` — `nexus_scene` schema + validation.
- `scripts/blueprint_builder.gd` — structured/NL blueprint compiler
  + presets (quadcopter, rover, station).
- `scripts/sim_harness.gd` — SIMULATE wrapping + metrics.
- `scripts/batch_runner.gd` — headless multi-design evaluator.
- `scripts/occ_minimap.gd` — top-down occupancy minimap control.
- `shaders/infinite_grid.gdshader` — the stage floor shader.
- `prototypes/` — saved prototypes (`example_arch.json` included).
- `world.glb` — generated by the bridge at runtime (git-ignored).

## Test the bridge without Godot

`python3 tests/test_godot_bridge.py` — dispatch unit checks plus a
real socket round-trip (status, spawn, creature proprio, prototype
capture/apply, AI queue/result channel). The Godot side itself
needs Godot 4.x to run.
