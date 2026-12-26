# Nexus-World

A genuinely novel **embodied research engine** for Nexus / Netron-AGI:
a deterministic, pointer-free C99 simulation core (XPBD physics, sparse
copy-on-write voxel chunks, structural stress, composable goals,
physics-native perception) with a zero-copy Python training layer —
calibrated for a **Ryzen 5 7535HS / 16 GB DDR5 / RTX 3050 4 GB** machine.

One persistent **Live Trunk** world; training and planning run in cheap
**Dreaming Forks** that share voxel pages copy-on-write and can be merged
back chunk-by-chunk. Plans can be **verified before they touch the Trunk**
by a CEGIS-style blueprint gate that returns deterministic counterexamples
(witness hash + offending entity + violated invariant) for Netron-AGI/Z3
repair loops. Rewards are never recompiled in — Nexus composes new
curricula at runtime through a flat **GoalVM** descriptor.

```
nexus_world.h (flat C ABI v2, zero deps)
├── Trunk world ──WAL──▶ persistent replayable history (seed + actions + hashes)
│   └── Dreaming Forks (CoW chunk pages, ~64–256 KB hot slabs)
│        ├── XPBD physics (1/240 s substeps, sleeping islands, weld-merge)
│        ├── stress/fracture load propagation + shelter ray-escape score
│        ├── GoalVM (8 composable primitives, runtime curricula)
│        └── perception: 512 B occ cube (+ optional 64×64 AVX2-packet rays)
├── blueprint_gate ──▶ Netron-AGI/Z3 (python/netron_bridge.py)
├── SHM snapshot bus ─▶ viewer (read-only) / trainer / MCP bridge
└── .glb export ──▶ inspect any checkpoint in a glTF viewer
```

## Quickstart

Build (Windows/MSVC, or MinGW/GCC, or Linux):

```bat
cmake -S . -B build -DNEXUS_VIEWER=ON
cmake --build build --config Release
build\test_determinism.exe
```

```sh
make test                 # builds lib + tests and runs the C gate
python3 tests/test_python_smoke.py
python3 examples/quickstart.py
```

Python (single world, batched worlds, goals, verification):

```python
import sys; sys.path.insert(0, "python")
import numpy as np
from nexus_env import NexusWorld, NexusBatchEnv, make_goal, TOOL_SPAWN_BLOCK, MAT_WOOD

with NexusBatchEnv(12, seed=1000) as env:          # 12 worlds, 1 C call/step
    env.reset()                                     # occ-only: fastest path
    acts = np.zeros((12, 9), dtype=np.float32); acts[:, 0] = 0.6
    out = env.step_batch(acts)                      # zero-copy NumPy views
    print(out["occ"].shape, out["proprio"].shape)   # (12,64) (12,48)

with NexusWorld(seed=42) as w:
    w.reset(42)
    w.set_goal(make_goal([{"op": 1, "weight": 1.0, "threshold": 1.2,
                           "target_xyz": (0.0, 1.0, 6.0)},
                          {"op": 6, "weight": 0.5, "threshold": 1.0}], max_ticks=900))
    fork = w.fork()                                 # dream safely
    for _ in range(150): fork.step([0.8, 0, 0, 0, 0, 0, 0, 0, 0])
    fork.close()
    rep = w.verify_blueprint([])                    # Netron pre-commit gate
    assert rep.passed
    w.export_glb("nexus_world.glb")
```

C:

```c
#include "nexus_world.h"
NexusWorldConfig cfg = {0};
cfg.abi_version = NEXUS_WORLD_ABI_VERSION; cfg.seed = 42; cfg.substeps = 4;
NexusWorld *w; nexus_world_create(&cfg, &w);
NexusObs obs; nexus_world_reset(w, 42, NW_OBS_FLAG_OCC_ONLY, &obs);
NexusAction a = {0}; a.move[0] = 0.6f;
nexus_world_step(w, &a, 1, NW_OBS_FLAG_OCC_ONLY, &obs);
uint64_t h = nexus_world_state_hash(w);             // fork/replay audits
```

## What's inside

### Simulation core (`src/`)
| Module | Role |
|---|---|
| `core/world.c` | lifecycle, starter scene, step/batch orchestration, CoW forks, hot snapshots |
| `core/arena.c` | refcounted 4 KiB voxel-chunk page pool, CoW cloning, coord hash table |
| `core/determinism.c` | PCG32 RNG, FNV-1a 64 state hash, field-wise hot-state/WAL/replay serialisation |
| `core/shm_win32.c` | lock-free seqlock SHM snapshot segment (Win32 + POSIX) |
| `sim/chunk_world.c` | sparse 16³ chunks, 10 materials, sculpt/signal voxel logic, flowing water, procedural terrain, entity slab |
| `sim/xpbd_physics.c` | XPBD positional dynamics @ 1/240 s, sleeping islands, tools (grab/spawn/sculpt/**weld-merge**/wire/repair/blast/rope), wind + day/night drain |
| `sim/stress_shelter.c` | top-down load propagation → stress ratio → fracture; CoM margins; ray-escape enclosure; BFS egress |
| `sim/goal_vm.c` | 8 composable goal primitives evaluated per tick (see header) |
| `perception/raycast_avx2.c` | voxel DDA + entity slab sweep with AVX2 8-wide packet path (scalar fallback) |
| `perception/local_occ.c` | 512 B egocentric occupancy cube + octahedral normals + proprio/telemetry assembly |
| `verify/blueprint_gate.c` | non-mutating plan verification on a private fork → counterexample report |
| `export/glb_writer.c` | dependency-free binary glTF 2.0 export (greedy-meshed, per-vertex colour) |

### Python layer (`python/`)
- `nexus_env.py` — ctypes mirror of the ABI (sizes asserted), single +
  **batched zero-copy** envs (structured NumPy views onto C buffers, one
  OpenMP-parallel C call per batch step), fork/hot-state/WAL/GLB/verify,
  plus `GymNexusEnv` for Gymnasium/RL stacks when gymnasium is installed.
- `world_model.py` — pixel-free latent world model on
  `(occ-summary, proprio, telemetry)`: a NumPy ridge predictor (zero deps)
  and a small PyTorch MLP (`train_torch_model`, a few MB on the RTX 3050),
  plus a **surprise hook** that flags ticks where Trunk physics diverges
  from prediction (unexpected collapses → priority dreaming memories).
- `netron_bridge.py` — turns gate counterexamples into JSON constraint sets
  (`peak_stress≤1`, `CoM margin≥0`, `egress`, `energy≤100`), checked with
  Z3 when available, plain Python otherwise; emits CEGIS repair hints.
- `mcp_adapter.py` — dependency-free tool dispatch (`trunk_status`,
  `fork_dream`, `verify_blueprint`, `step_trunk`, `export_glb`, `set_goal`,
  `save_wal`, `load_wal`); registers a real FastMCP server if `mcp` is installed.

### Key design decisions
- **Determinism:** fixed-point-free but discipline-bound — no fast-math
  (`/fp:precise` / `-fno-fast-math -ffp-contract=off`), contact pairs in
  sorted `(i<j)` order, PCG32, FNV-1a hash over canonical fields (chunk
  pages hashed in coordinate order). Same seed + actions ⇒ same hash.
- **Forks:** entities are a flat pointer-free slab (hot state ≈ 21.8 KB
  for the starter scene); voxel pages are refcounted and cloned on first
  write. `sync_dirty_chunks` commits dirty pages **and** energy/signal
  accounting back to the Trunk; entity state is *not* merged there (use
  hot-state transfer for full-state copies).
- **Welding** fuses two blocks into one compound rigid body (union AABB,
  summed mass/inertia) instead of stiff spring joints that explode at
  spawn-overlap.
- **Stress** is an intentionally cheap load model: mass propagates down
  the support graph; ratio > 1 sustained 0.75 s crushes the entity — a
  14-high wooden tower really does collapse its base (tested).
- **Signals:** per-voxel sensor→wire/actuator→door networks solved to a
  fixpoint each tick (v2.1); a WIRE_SIGNAL action injects into its chunk's
  network. Shelter score = fraction of 14 escape rays blocked within 4 m
  — survival pressure with real geometry behind it.

## v3.2 — Godot UI (`godot/`)

A proper Godot 4.x front-end for the live Trunk (see `godot/README.md`):
3D viewport with the world hot-reloaded from the bridge-exported
`world.glb`, orbit/follow camera, environment controls (weather,
gravity, wind, time-of-day), terrain/structure generation by seed, a
Create Objects panel exposing every engine tool (spawn/sculpt/collect/
place/ignite/creature/blast/rope/grab/weld/rotate/repair/wire), live
telemetry + perf readouts and an egocentric occupancy minimap — plus a
**prototype library**: stamp built-in templates (shelter, house, tower,
bridge, tree, campfire) or Nexus-saved structures at the agent, and
capture the voxels around the agent as new reusable prototypes.
Everything runs through `python/godot_bridge.py` (localhost TCP,
newline-JSON): start the bridge, open `godot/project.godot`, press
Play. Bridge dispatch + socket round-trip are covered by
`tests/test_godot_bridge.py` and the Python smoke.

## v3.3 — Godot AI virtual lab (`godot/`, 6-phase upgrade)

The v3.2 UI grew into a full multi-dimensional lab (see
`godot/README.md`): a lit Forward+ `SubViewport` stage (procedural
sky, soft shadows, infinite-grid shader floor, damped orbital rig)
editing dimension-tagged objects — 2D workplanes, 3D primitives,
live-projected 4D hyper-objects (six rotation planes + W-slice),
imported GLBs and Nexus voxel prototypes — with raycast picking,
ground-plane dragging, snapped/coalesced undo-redo, a hierarchy
tree and a schema-bound inspector. Seven composable tech
components (thruster, hinge actuator, proximity sensor, logic
gate, force-field emitter, energy conduit, PID stabilizer) run on
real physics bodies in **SIMULATE** mode with snapshot metrics
(tilt/displacement/speed/energy) and ×0.25–×20 time scale. Scenes
serialize to a validated `nexus_scene` v1 JSON schema, and the
bridge gained an **AI blueprint channel** (`ai_push` → `poll_ai`
→ `ai_result`): structured assemblies or natural-language designs
("four 600N thrusters wired to a PID") compile (params clamped to
component schemas) into live objects, with presets (quadcopter,
rover, station) and a headless batch runner
(`scripts/batch_runner.gd`) that fast-forwards many designs and
writes stable/moved/unstable verdicts. `apply_prototype` /
`save_prototype` also return `proto_cells` + `proto_origin` so
stamped prototypes register as editor objects. The Godot client
needs Godot 4.x to run (unavailable in the CI sandbox — the bridge
side is fully tested: 73 Python smoke + 17 bridge checks, C suite
151/151; the Windows/MSVC build is CI-verified (below)).

## v3.3.1 — integrity & raycast follow-up

- **Replay v2 is self-contained:** 60 B `NRP4` header — magic, ABI
  version, seed, tick count, action count, final state hash, **initial**
  state hash, and a config fingerprint (substeps / max entities / max
  chunks). `nexus_world_replay_verify` rejects seed/config drift
  *before* stepping and reports mid-replay divergence distinctly.
  Legacy v1 (`NRP3`, 52 B) files still replay. (The old 52 B probe
  was header-only — 0 recorded actions, because the recorder only
  appends when called and Python defaults `enable_wal=False`; the
  export was never broken, and the new header proves it.)
- **Hot-state slab is 64 B aligned** (21,962 → **22,016 B**); the save
  zeroes the padding tail so snapshots are byte-stable (the state
  hash itself is field-wise and unaffected).
- **CMake MSVC:** `/O2 /arch:AVX2 /fp:precise /openmp` — never
  `/fp:fast` or `/fp:contract`.
- **Raycast profiled first, then optimised.** Sampled rdtsc phase
  counters in `NexusPerfStats` (voxel DDA / chunk lookup / entity /
  packing cycles per ray, 1-in-64 sampling — full-rate timing itself
  regressed the fan ~2.7×). Optimisations: two-level skipping
  (level-1: maintained per-chunk `solid_count` jumps empty 16³
  chunks; level-2: a fan-local table jumps whole empty 64³
  superchunks), bounding-sphere broadphase before the AVX2 slab test,
  voxels-first evaluation with tie-to-entity (entity index returned
  directly — no per-hit id scan). Before → after (2-core sandbox):
  raycast **409 → 1,041 steps/s single**, **921 → 1,783 batch×12**;
  est. per-ray cost ~2,563 → ~1,011 cycles (−61%), chunk-cache misses
  22.4 → 4.8 per ray. One golden observation checksum moved
  (`8a8156…` → `e4bfbc…`): jump stepping re-derives `t` at the nudged
  exit face, shifting 613 depth pixels by ≤1.9e-05 m — zero
  semantic/normal/stress diffs; documented in the test.
- **Surprise hook (prediction error only):** `SurpriseMonitor`
  (`world_model.py`) z-scores the physics telemetry error channels
  (peak stress, CoM margin, enclosure, energy delta, latent norm)
  against running RMS with an adaptive EMA threshold
  (mean + k·std), and queues flagged ticks by score for dreaming —
  exposed as MCP tools `surprise_poll` / `surprise_stats`
  (`mcp_adapter.py`). State-hash divergence is **never** surprise:
  it is a determinism bug on a separate strict channel
  (`check_hash` / `assert_hash_equal`, replay verifier).

- **Windows validation (CI-verified, same release):** GitHub Actions
  `windows-latest` builds MSVC `/O2 /arch:AVX2 /fp:precise /openmp`
  with `-DNEXUS_VIEWER=ON` clean; C gate (151) + differential ray
  fuzz + Python smoke (73) + bridge (17) all green, and the M0
  scenario hash is **bit-identical to Linux** (`7b3face2afbd32e1`).
  CI bench on the shared VM (not target hardware): occ ~19.5k/s
  single / ~49.3k batch×12; raycast ~773/s / ~1,608. For real
  7535HS figures run `scripts/windows_validation.ps1` (builds,
  tests, logs bench to `windows_bench_log.txt`, and soaks the
  read-only viewer against a live SHM publisher for 60 s).
- **Hardening found by the Windows pass:** OpenMP-2.0 signed batch
  loop index; bench timer ported off `clock_gettime`; new public
  `nexus_world_voxel_get` export (the bridge had bound an internal
  symbol that the Windows DLL never exported — `save_prototype`
  was silently broken there); SHM true read-only attach
  (`OpenFileMappingA(FILE_MAP_READ)` / POSIX `O_RDONLY`) with a
  publish-through-read-only guard; NRP4 header offsets pinned by
  packed-struct static asserts + a runtime layout audit;
  differential ray fuzz in `tests/test_ray_fuzz.c` (20k rays vs an
  independent reference DDA — exact identity within a hit kind,
  1 epsilon tie-flip; `solid_count` brute-force audits after
  sculpt/weld/hot-load/sync); `SurpriseMonitor` Winsorized EMA
  updates + streak-triggered regime re-baseline + burst dedup.

## v3.1 upgrades — optimization & tuning

- **Zero steady-state tick allocations:** per-world grow-once scratch
  buffers replace per-tick `malloc`/`free` in the stress pass, signal
  solve, cellular water/fire updates, state-hash chunk sorting, and the
  blueprint gate's egress BFS.
- **Stress pass computes supporters once** (was 3× per entity per tick:
  load loop + two margin queries), with single-pass voxel support;
  semantics and all 108 prior checks unchanged. Provable via the new
  `stress_supports` counter: exactly 1 scan per entity per tick.
- **One-entry chunk page cache** in `nw_chunk_find` (invalidated on every
  page-table mutation) — ~1/3 of lookups hit it in the C test workload.
- **Signal relaxation** reads same-page neighbours directly instead of
  re-hashing per neighbour per sweep.
- **New tuning APIs:** `nexus_world_set_gravity` (hashed/serialised —
  moon/space scenarios) and `nexus_world_set_substeps` (accuracy/speed
  knob at runtime), plus `nexus_world_perf_stats` diagnostics
  (ticks/substeps/lookups/cache hits/raycasts/signal cells/supports).
- Test gate: 108 → **119 C checks**; Python smoke extended.

## v3.0 upgrades

- **Fire materials** (`NW_MAT_FIRE`, `NW_MAT_LEAF`, `NW_MAT_SNOW`):
  cellular burning with per-voxel burn-down timers (sparse-hashed and
  serialised with chunks). Fire spreads wood→leaf with deterministic
  per-tick probabilities, drains the agent like hazard while adjacent,
  and is extinguished by neighbouring water. Snow is a granular solid:
  it falls, piles up, and melts next to water.
- **Weather system** (`nexus_world_set_weather`): clear / rain / storm /
  snow with intensity 0..1. Precipitation spawns real water/snow voxels
  around the agent (seeded PCG, so replays match), storms add gusting
  wind, lightning flashes (`telemetry[15]`, near-strikes damage exposed
  agents), wet nights chill faster, and cloud cover dims the sun channel.
- **Creature entities** (`NW_TOOL_SPAWN_CREATURE`): autonomous wandering
  bodies whose heading is derived deterministically from `(id, tick phase)`
  — no stored wander state, so forks and hot-loads agree. They hop
  obstacles, feel wind/water, and are counted on `proprio[39]`.
- **Inventory loop** (`NW_TOOL_COLLECT` / `NW_TOOL_PLACE_INVENTORY`):
  harvest voxels within reach into per-material counts (exposed on
  `proprio[25..36]`, hashed, serialised, fork-copied) and place them
  back — no free sculpting required for honest building.
- **Procedural structures** (`nexus_world_gen_structures`): trees,
  boulders, ruined pillars and scatter mounds over the current surface,
  deterministic per seed, never overwriting voxels or the spawn area.
- **GoalVM +2 ops:** `INVENTORY_COUNT` (collect curriculum) and
  `CREATURE_NEAR` (approach/companion tasks). MCP gains `set_weather`,
  `gen_terrain`, `gen_structures` tools; the occ stamper now stamps
  sub-cell bodies (creatures) via a nearest-cell fallback.
- Test gate: 86 → **108 C checks**, Python smoke extended for every
  system above. See `REPORT.md` for the full from-the-start report.

## v2.4 upgrades

- **Environment systems:** wind (`nexus_world_set_wind`) applies a
  mass-scaled acceleration to loose blocks (light bodies blow away,
  metal barely creeps); storm-strength gusts (|w| > 15 m/s) wake
  sleeping islands each tick. A **day/night clock**
  (`nexus_world_set_time`, one day = 3600 ticks = 60 s at 60 Hz) exposes
  sun elevation on `proprio[24]` and drains unsheltered agents at night
  through the hazard-damage channel — the ray-escape enclosure score is
  the insulation, so building shelter is survival (tested: open agent
  takes ~4.6 damage/100 ticks at midnight, stone-ring shelter ~0).
- **Procedural terrain** (`nexus_world_gen_terrain(seed, max_height)`):
  deterministic value-noise heightmap (splitmix64 lattice) over the
  starter platform region, flattened near spawn so episodes stay fair;
  same seed ⇒ identical state hash (tested in C and Python).
- Wind/time are hashed, serialised in hot-state/WAL, and copied by
  forks — environment state is part of the deterministic contract.
- Test gate: 75 → **86 C checks**, Python smoke extended (terrain
  determinism, wind displacement, night drain).

## v2.3 upgrades

- **XPBD rope joints** (`NW_TOOL_ROPE`): toggle a taut-only distance
  constraint between the nearest loose block and the agent (grapple) or
  its nearest neighbour block (`tool_param[0] > 0.5`). Ropes are hashed +
  serialised in hot-state/WAL, copied by forks, and pruned when a body
  fractures. C/Python-tested: a grappled metal block is dragged along
  behind a walking agent while an unroped control block stays behind.
- **Flowing water** (`NW_MAT_WATER`): cellular fluid (down → down-diagonal
  → sideways-across-floor, deterministic tick-rotated spreading) confined
  to allocated chunks, plus buoyancy/drag on submerged bodies and
  swim-up thrust for the agent. Water occupies cells in the occ cube but
  is non-solid for physics/raycast and doesn't grow the world.
- Test gate: 71 → **75 C checks**, Python smoke extended (rope + water).

## v2.2 upgrades

- **Hazard material** (`NW_MAT_HAZARD=8`): solid lava/toxic voxels that
  damage the agent 0.25/tick while adjacent (exposed as `proprio[23]`,
  fatal at 25 → `done_reason=2`), with hazard proximity folded into
  `telemetry[3]`. Serialised in hot-state/WAL and hashed, so forks,
  snapshots and replays all agree on damage.
- **`NW_TOOL_BLAST` (8)**: carves a sphere of voxels (radius from
  `tool_param[3]`, default 2 m, energy = 2×radius) and flings nearby
  loose bodies with a deterministic impulse.
- **Material restitution**: landing impacts above 1.5 m/s bounce with a
  per-material coefficient (metal 0.25, stone 0.15, wood 0.05, wire/
  sensor/hazard 0) — decaying geometrically so stacks still settle and
  sleep (C-tested: dropped metal block bounces, occ goes stable).
- **`tools/nexus_cli.c`**: scriptable `hash` / `glb` / `audit` / `version`
  commands (audit exits 0 on MATCH, 2 on mismatch) — built by both
  Makefile and CMake, covered by the Python smoke test.
- **`GymNexusEnv`** (`nexus_env.py`): proper Gymnasium env — `Dict`
  observation space (occ/proprio/telemetry), `Box(11)` actions with
  tool_op/signal in slots 9/10, seeded reset, 5-tuple step, and an
  `rgb_array` top-down occupancy render. Passes
  `gymnasium.utils.env_checker.check_env`; see `examples/gym_random.py`.
- Test gate: 64 → **71 C checks**, Python smoke extended (gym + CLI).

## v2.1 upgrades

- **Per-voxel signal networks** (`sim/chunk_world.c`): sensors emit when an
  entity is near, wires/actuators conduct across chunk boundaries to a
  fixpoint, doors open only when a neighbouring conductor is powered.
  The field is derived state (recomputed each tick; excluded from hashes
  and hot-state), and shared CoW pages are cloned before stamping.
  C-tested end-to-end: sensor→wire→door opens, removing sensor shuts it.
- **Greedy-meshed GLB export**: coplanar same-material faces merge into
  maximal rectangles — starter world exports at **13.4 KB / 300 vertices**
  (naive cube-per-voxel was ~1 MB / ~24k vertices).
- **`NW_TOOL_ROTATE` (7)**: quarter-turns the held (or nearest) block —
  elongated welded compounds can now span gaps along either axis.
- **Replay auditing**: `nexus_world_replay_verify()` re-simulates a
  flight-recorder file under its recorded config fingerprint
  (substeps/entity/chunk caps now stored in the file) and compares
  hashes; exposed in Python as `replay_verify()` and as the MCP
  `audit_replay` tool.
- **SHM from Python**: `world.publish_shm(name)` / `read_shm_snapshot(name)`
  round-trip the seqlock snapshot bus (tick/hash/occ/proprio/telemetry)
  for external viewers and trainers.
- Test gate grew from 54 → 64 C checks, all passing (71 after v2.2).

## Performance (measured)

On this repo's 2-core CI sandbox (starter scene + 12 spawned blocks,
4 XPBD substeps, `-O3 -mavx2 -fopenmp`) — scale ~3–6× for batch on the
target 6C/12T 7535HS:

| Metric | Measured (sandbox) | Target (7535HS) |
|---|---|---|
| physics + 16³ occ, single | **22,568 steps/s** | 15k–40k+ |
| physics + 16³ occ, batch ×12 | **41,029 steps/s** | — |
| physics + 64×64 rays, single | 489 steps/s | 1.5k–6k+ (batch) |
| physics + 64×64 rays, batch ×12 | 1,083 steps/s | frame-skip 2–4 ticks |
| CoW fork create+destroy | 0.8 µs | hot slab ~64–256 KB |
| hot-state (starter world) | 21,962 B | — |

Run `build/bench_throughput` on your machine for your numbers. The
engine is CPU-only (0 MB VRAM headless), leaving the RTX 3050 4 GB
free for the PyTorch world model / policy.

## Tests

```sh
make test                          # C: 151 checks + ray fuzz (determinism kernel gate)
./build/bench_throughput           # budgets above, live
python3 tests/test_python_smoke.py # ctypes/NumPy, batch, gate, GLB, WAL, MCP
```

The C gate proves the Milestone-0 contract (1,500 scripted ticks →
hot-save → reload → replay ⇒ identical hash), fork CoW isolation +
dirty sync hash equality, GoalVM completion, egress counterexample +
Trunk immutability under verification, WAL/replay/GLB round-trips,
NaN rejection, batch≡single hashes, the SHM bus, and stress fracture.

## Phased build status

All five milestones from the design are implemented:

- [x] **M0 Determinism kernel** — arena, hashing, hot state, `test_determinism.c`
- [x] **M1 Living physics & CoW voxels** — XPBD + weld-merge, sculpt, stress collapse; viewer (`viewer/win32_gl_viewer.c`, Windows-only, read-only SHM)
- [x] **M2 Fast perception & batching** — 512 B occ cube, AVX2-packet raycast, GoalVM, `nexus_env.py` zero-copy batches, benchmarks
- [x] **M3 Dreaming forks & Netron gate** — `nexus_world_fork`, stress/shelter, `blueprint_gate`, `netron_bridge.py` counterexamples
- [x] **M4 Embodied loop & world model** — `world_model.py` (NumPy + PyTorch latent), `mcp_adapter.py`, GLB checkpoints, flight-recorder replays

Honest limitations to know about: dynamics are axis-aligned boxes (no
free rotation integration — compound bodies use union AABBs, and the
ROTATE tool is a discrete quarter-turn); stress is a game-scale load
model, not FEM; raycasts pass through water (no refraction/surface
hits); water flows only within already-allocated chunks; determinism
hashes are guaranteed per-platform (same compiler/flags), which is
exactly what fork/replay audits need. Wind uses a cheap area/mass proxy
(not per-face aerodynamics) and terrain generation covers the starter
platform region only; the day/night cycle is a 60-second stylised clock,
not astronomy.

## Repo layout

```
include/nexus_world.h        flat C ABI v2 (single source of truth)
include/nexus_shm.h          SHM snapshot bus contract
src/{core,sim,perception,verify,export}/
viewer/win32_gl_viewer.c     optional read-only GL viewer (Windows)
tools/nexus_cli.c            hash/glb/audit CLI front-end
python/{nexus_env,world_model,netron_bridge,mcp_adapter,godot_bridge}.py
godot/                     Godot 4.x UI project (3D Trunk + prototypes)
tests/test_determinism.c  tests/bench_throughput.c  tests/test_python_smoke.py
examples/quickstart.py
CMakeLists.txt  Makefile (no-CMake fallback)
```
