# Nexus-World — Implementation Report

*A deterministic embodied research engine for Nexus / Netron-AGI,
calibrated for a Ryzen 5 7535HS / 16 GB DDR5 / RTX 3050 4 GB machine.*

This report documents everything implemented in the repository from the
first commit (`5489f33`, v1) through v3.3, the current HEAD of
`arena/bfe34841-nexus-world`.

---

## 1. What it is

`nexus_world` is a single-file-header C99 simulation core (zero
dependencies, flat C ABI v2) with a zero-copy Python training layer.
One persistent **Live Trunk** world runs the canonical simulation;
training, planning and verification happen in cheap **Dreaming Forks**
that share voxel pages copy-on-write (CoW). The engine is CPU-only —
it uses **0 MB of VRAM** — leaving the RTX 3050 entirely free for
PyTorch world models and policies.

Design pillars, in priority order:

1. **Determinism.** Same seed + same actions ⇒ bit-identical 64-bit
   state hash. No fast-math (`-fno-fast-math -ffp-contract=off`, MSVC
   `/fp:precise`), PCG32 RNG, FNV-1a hashing over canonical field order,
   contact pairs solved in sorted `(i, j)` order.
2. **Persistence without reset.** The Trunk is never reset for training;
   forks are ephemeral and disposable. WAL + flight-recorder replays make
   every tick auditable after the fact.
3. **Physics-native perception.** Agents see a 512-byte egocentric
   16³ occupancy cube plus optional 64×64 AVX2-packet raycasts — no
   rendering pipeline in the loop.
4. **Runtime-programmable reward.** A flat GoalVM descriptor (16 terms)
   composes curricula at runtime; nothing reward-shaped is compiled in.
5. **Verifiable plans.** A CEGIS-style blueprint gate runs plans on a
   private fork before they touch the Trunk and returns deterministic
   counterexamples (violations, witness hash, offending entity) for
   Netron-AGI/Z3 repair loops.

## 2. Architecture

```
include/nexus_world.h     flat C99 ABI v2, single source of truth (Obs 33,560 B, Action 52 B)
include/nexus_shm.h       seqlock SHM snapshot bus contract (808 B snapshot)
src/core/world.c          lifecycle, starter scene, step/batch, CoW forks, environment APIs
src/core/arena.c          refcounted 16³ chunk page pool, CoW cloning, coord hash table
src/core/determinism.c    PCG32, FNV-1a hash, hot-state/WAL/replay serialisation + audit
src/core/shm_win32.c      lock-free seqlock SHM segment (Win32 + POSIX)
src/sim/chunk_world.c     13 materials, sculpt/signal nets, cellular water/snow/fire,
                          procedural terrain + structures, entity slab, rope pruning
src/sim/xpbd_physics.c    XPBD @ 1/240 s, sleeping islands, weld-merge, ropes, 13 tools,
                          wind/weather gusts, creatures, day/night drain, hazard+fire field
src/sim/stress_shelter.c  load-propagation stress/fracture, CoM margins, ray-escape
                          enclosure score, BFS egress
src/sim/goal_vm.c         10 composable goal primitives, per-tick reward shaping
src/perception/local_occ.c 512 B occ cube (+Octahedral normals) + proprio/telemetry assembly
src/perception/raycast_avx2.c voxel DDA + AVX2 8-wide packet entity sweep (scalar fallback)
src/verify/blueprint_gate.c fork-based pre-commit verification → counterexample report
src/export/glb_writer.c   dependency-free binary glTF 2.0 export (greedy meshing)
tools/nexus_cli.c         CLI front-end: hash / glb / audit / version
viewer/win32_gl_viewer.c  optional read-only OpenGL viewer over SHM (Windows)
python/nexus_env.py       ctypes + NumPy zero-copy single/batch envs, Gymnasium wrapper, SHM + replay helpers
python/world_model.py     pixel-free latent world model (NumPy ridge + optional PyTorch) + surprise hook
python/netron_bridge.py   constraint extraction + CEGIS hints (Z3 when present, Python otherwise)
python/mcp_adapter.py     MCP-style tool dispatch over the Trunk (status/dream/verify/weather/worldgen…)
tests/test_determinism.c  C gate (Milestone-0 contract + every subsystem)
tests/bench_throughput.c  throughput budgets
tests/test_python_smoke.py end-to-end Python/ctypes/Gym/MCP smoke
examples/quickstart.py    blueprint → dream fork → world-model fit → GLB export, end to end
examples/gym_random.py    200 random Gymnasium steps + rgb render
```

### Observation (33,560 bytes)

| Field | Content |
|---|---|
| `depth[64×64]` | metric ray depth, `NW_FAR_DEPTH` = miss |
| `normal_oct`, `semantic`, `stress_afford` | octahedral normals, material ids, stress/affordance nibbles |
| `occ_16x16x16` | 512 B egocentric occupancy bitfield, bit = `lx + 16·ly + 256·lz` (water/fire occupy cells; powered doors don't) |
| `proprio[48]` | yaw/pitch, pos, vel, grounded, held id/mass, energy, CoM margin, signal, tick/3600, forward, speed, **hazard+fire damage** [23], **sun elevation** [24], **inventory counts per material** [25..36], **weather enum/intensity** [37–38], **creature count** [39], **burning-cell count** [40] |
| `telemetry[16]` | slip, peak stress, enclosure, hazard, ΔKE, min CoM margin, fractures, signal, defect distance, energy used, sleepers, held id, goal progress, entities above, peak tick, **lightning flash** [15] |

### Action (52 bytes)

`move[3]` (forward/strafe/jump), `look[2]`, `tool_param[4]`, `tool_op`
(1 grab/drop · 2 spawn block · 3 sculpt voxel · 4 weld-merge · 5 wire
signal · 6 repair stress · 7 rotate · 8 blast · 9 rope · 10 collect ·
11 place-from-inventory · 12 spawn creature · 13 ignite), `signal_out`,
`agent_id`. NaN/Inf actions are rejected with `NW_ERR_NAN_DETECTED`.

## 3. Version history — everything that was built

### v1 — Initial commit (`5489f33`)
The original research-engine sketch and repository layout.

### v2 — Clean engine kernel (`e48a7bc`)
Full rewrite as a deterministic C99 core: pointer-free entity slab,
refcounted CoW 16³ chunk pages, XPBD physics (1/240 s substeps, sleeping
islands, compound weld-merge with recomputed inertia instead of exploding
spring joints), structural stress with sustained-overload fracture
(a 14-high wooden tower really crushes its base), shelter ray-escape
score, 512 B occ cube, octahedral normals, GoalVM with 8 primitives,
Live Trunk + Dreaming Forks, WAL flight recorder, hot-state snapshots,
seqlock SHM bus, binary `.glb` export, blueprint gate with
counterexamples, batched stepping for Python/PyTorch, and an explicit
error-code ABI. **54 C checks.**

### v2.1 — Signal networks, replay audit, greedy GLB (`065ee9d`)
Per-voxel sensor→wire/actuator→door networks solved to a fixpoint each
tick (derived field: CoW-safe, unhashed, rebuilt after load); door-aware
raycast/occ; `NW_TOOL_ROTATE` quarter-turns; `nexus_world_replay_verify`
with a config fingerprint for tamper auditing; greedy-meshed GLB export
through the same public API. **64 C checks.**

### v2.2 — Hazard, blast, restitution, CLI, Gymnasium (`8381c1f`)
`NW_MAT_HAZARD` with adjacency damage (`proprio[23]`, fatal at 25);
`NW_TOOL_BLAST` sphere carving with radius-scaled energy and impulse;
per-material landing restitution with guaranteed settling;
`tools/nexus_cli.c` (`hash/glb/audit/version`); `GymNexusEnv` passing
Gymnasium `check_env`. **71 C checks.**

### v2.3 — Ropes and water (`307e961`)
XPBD taut-only rope joints (`NW_TOOL_ROPE`, grapple or block-to-block,
hashed/serialised/fork-copied, pruned on fracture) and cellular flowing
water (`NW_MAT_WATER`: down → down-diagonal → sideways-across-floor,
tick-rotated) with buoyancy, drag and swim-up thrust via a per-tick
cached submerged fraction. Per-chunk maintained cell counts keep tick
solves O(1)-skip for empty pages. **75 C checks.**

### v2.4 — Environment systems (`ecb4f3a`)
Wind (`nexus_world_set_wind`, mass-scaled acceleration, storm gusts wake
sleepers), a day/night clock (`nexus_world_set_time`, 3600 ticks/day;
sun on `proprio[24]`; unsheltered nights drain through the damage
channel with enclosure as insulation) and deterministic value-noise
procedural terrain (`nexus_world_gen_terrain`, flattening near spawn).
All hashed, serialised and fork-copied. **86 C checks.**

### v3.0 — Fire, weather, creatures, inventory (`HEAD`)
- **Materials:** `NW_MAT_FIRE` (cellular burning with per-voxel
  burn-down timers — hashed and serialised sparsely with chunks;
  deterministic wood→leaf spread probabilities; extinguished by
  neighbouring water; damages the agent like hazard), `NW_MAT_LEAF`
  (highly flammable foliage), `NW_MAT_SNOW` (granular solid that falls,
  piles up and melts next to water).
- **Weather:** clear/rain/storm/snow with intensity
  (`nexus_world_set_weather`). Precipitation spawns real water/snow
  voxels around the agent from the seeded PCG; storms add gusting wind
  and lightning flashes (`telemetry[15]`, near-strikes damage exposed
  agents); wet nights chill faster; cloud cover dims the sun channel.
- **Creatures:** `NW_TOOL_SPAWN_CREATURE` spawns autonomous wandering
  bodies whose heading derives deterministically from `(entity id,
  tick phase)` — zero stored wander state, so forks/hot-loads agree.
  They blended-steer, hop obstacles, feel wind and water, and are
  counted on `proprio[39]`. The occ stamper gained a nearest-cell
  fallback for sub-cell bodies.
- **Inventory:** `NW_TOOL_COLLECT` harvests voxels within reach into
  per-material counts (`proprio[25..36]`, hashed/serialised/copied);
  `NW_TOOL_PLACE_INVENTORY` builds from stock only. `NW_TOOL_IGNITE`
  lights wood/leaf targets.
- **Structures:** `nexus_world_gen_structures` scatters trees, boulders,
  ruined pillars and mounds over the current surface — deterministic
  per seed, never overwrites existing voxels or the spawn area.
- **GoalVM:** `INVENTORY_COUNT` and `CREATURE_NEAR` curriculum ops.
  MCP gains `set_weather` / `gen_terrain` / `gen_structures`.
  **108 C checks.**

### v3.1 — Optimization, tuning, diagnostics
- **Allocation-free steady state:** per-world grow-once scratch buffers
  (`nw_scratch`) replace per-tick malloc/free in stress, signal solve,
  cellular water/fire, state-hash chunk sorting, and egress BFS.
- **Stress pass:** supporter areas computed once per entity per tick
  (previously 3×: load loop + world margin + agent margin), single-pass
  voxel support scan, support arrays swap-maintained across fractures.
  Semantics unchanged — all pre-existing checks pass untouched.
- **Chunk page cache:** one-entry cache in `nw_chunk_find`, invalidated
  on every page-table mutation (rebuild/clear/CoW/sync); ~1/3 hit rate
  on the test workload. Signal relaxation reads same-page neighbours
  directly.
- **Tuning APIs:** `nexus_world_set_gravity` (world state, default
  9.81) and `nexus_world_set_substeps` (1..16, enters the hash), plus
  `nexus_world_perf_stats` cumulative diagnostics (substeps, chunk
  lookups/hits, raycasts, signal cells, stress supports) — the counters
  make the optimizations above directly measurable. **119 C checks.**

### v3.2 — Godot UI
- **`godot/` project** (Godot 4.x): main scene whose UI is built in
  code — 3D viewport (world hot-reloaded from bridge-exported
  `world.glb` via `GLTFDocument`, orbit/follow camera), top status bar
  (tick/hash/revision, reset/step/auto-run), Environment panel
  (weather, gravity, wind, time-of-day), World Generation panel
  (terrain + structures by seed), **Create Objects panel** (material
  picker, target offsets, and one button per engine tool incl.
  creature spawning and blast radius), telemetry/perf readouts, and
  an egocentric occupancy minimap with height-slice selection.
- **Prototype library ("Nexus memory"):** built-in templates
  (shelter/house/tower/bridge/tree/campfire) stamped at the agent as
  sculpt action sequences, plus user prototypes captured from live
  voxels (`nw_voxel_get` via ctypes) around the agent's feet and
  stored as JSON under `godot/prototypes/` — Nexus can build, save,
  and re-stamp structures while a human watches in the viewport.
- **`python/godot_bridge.py`:** persistent Trunk served over localhost
  TCP (newline-delimited JSON). Every response is a full status
  snapshot (tick, hex hash, agent pose, proprio/telemetry, 16³ occ as
  a 4096-char bitstring, weather/gravity/substeps/perf, world
  revision); structural commands re-export the GLB. Dispatch unit
  tests + a real socket round-trip live in
  `tests/test_godot_bridge.py`; smoke covers the dispatch core.
  The Godot client itself requires Godot 4.x to run (not available in
  the CI sandbox — bridge side is fully tested here).

### v3.3 — Godot AI virtual lab (6-phase upgrade)
- **Lit stage (Phase 1):** Forward+ `SubViewportContainer`,
  procedural sky, soft-shadow directional light, infinite-grid
  shader floor (`shaders/infinite_grid.gdshader`, material
  fallback), damped orbital camera rig (`camera_rig.gd`).
  `project.godot` → `res://Main.tscn` (1440×900), superseding the
  v3.2 Compatibility-renderer scene.
- **Multi-dimensional objects (Phase 2):** 2D workplanes, 3D
  primitives, imported GLBs, Nexus prototypes and 4D hyper-objects
  (`hyper_object_4d.gd`: tesseract/5-cell/16-cell/hypersphere,
  XY/XZ/XW/YZ/YW/ZW rotations, W-slice, perspective projection) —
  unified `EditorObject` model, sphere-approx raycast picking,
  ground-plane dragging.
- **Inspector / hierarchy / validated JSON (Phase 3):**
  `scene_serializer.gd` defines the `nexus_scene` v1.0 schema with
  strict range/type validation; invalid AI scenes are rejected
  with readable errors instead of crashing the stage. Undo/redo is
  coalesced per interaction; snapping covers translation
  (0.25/0.5/1 m) and rotation (15°/45°).
- **Tech components + AI bridge (Phase 4):** seven composable
  modules under `tech/` with schema-bound parameters; the Python
  bridge grew `ai_push`/`poll_ai`/`ai_result`, and
  `apply_prototype`/`save_prototype` now return `proto_cells` +
  `proto_origin`. `blueprint_builder.gd` compiles structured
  assemblies and natural-language designs (counts, sides, thrust
  values, materials) into live objects with clamped parameters;
  runtime GLTF import/export via `GLTFDocument`.
- **SIMULATE + batch (Phase 5):** `sim_harness.gd` wraps objects
  in physics bodies, runs components per tick, and reports
  tilt/displacement/top-speed/energy/step metrics with snapshot
  restore on exit; `batch_runner.gd` evaluates many designs
  headless with fast-forwarded physics and writes
  stable/moved/unstable verdicts.
- **Verification (Phase 6):** C 119/119, Python smoke 54, bridge
  17 checks (incl. AI queue/result + prototype cell payloads) —
  all green in the sandbox. The Godot client itself was **not**
  render-tested here (no Godot binary obtainable in the sandbox);
  GDScript was written + reviewed blind, with null-guards on all
  untrusted dictionary paths.

### v3.3.1 — Integrity & raycast follow-up (current HEAD)

- **Replay v2 self-contained header** (`NRP4`, 60 B): magic, ABI
  version, seed, tick count, action count, final hash, **initial**
  state hash (`init_hash`), config fingerprint (substeps/max
  entities/max chunks). The verifier rejects seed/config drift
  **before** stepping (untrustworthy file, not a divergence) and
  reports mid-replay divergence distinctly. v1 (`NRP3`, 52 B) files
  remain readable. The historical "52 B replay" mystery is explained:
  header-only, 0 recorded actions — the recorder appends only when
  called (Python `enable_wal=False` default); export was never broken.
- **Hot-state slab 64 B aligned:** `nexus_world_hot_state_size`
  rounds to cache-line alignment (21,962 → **22,016 B**); save zeroes
  the padding tail. The FNV-1a state hash stays field-wise (padding
  never hashed), so determinism semantics are unchanged.
- **CMake MSVC branch:** `/O2 /arch:AVX2 /fp:precise /W4 /openmp`
  (never `/fp:fast` / `/fp:contract`) — FP semantics identical to the
  GCC/Clang `-ffp-contract=off` build.
- **Raycast: profile first, then two-level skipping.** Sampled
  rdtsc phase counters (`NexusPerfStats.ray_*_cycles`, 1-in-64 rays;
  full-rate rdtsc regressed the fan 409 → 153 steps/s, hence
  sampling). Before: ~2,563 cy/ray — voxel DDA 93% (lookup 43.7% of
  it), chunk-cache misses **22.4/ray**, entity sweep 4.7%, packing
  2.1%. Optimisations: maintained per-chunk `solid_count` →
  level-1 empty-chunk jumps; fan-local superchunk table → level-2
  whole-64³ jumps; bounding-sphere broadphase before the AVX2 packet
  slab test; voxels-first with `limit = tv` + tie-to-entity; entity
  index returned directly (per-hit linear id scan deleted). After:
  **1,041 steps/s single (+154%)**, **1,783 batch×12 (+94%)**; ~1,011
  cy/ray (−61%); misses **4.8/ray**; lookup 30.2% of voxel phase,
  entity 15.2% of named phases, pack 6.9%. Occupancy fan unchanged
  (20,344/s single). Golden checksums @60/@120 bit-unchanged; @240
  re-pinned (`8a8156d691b2a9bd` → `e4bfbc36dabff5af`) after a Python
  pixel probe proved the jump stepping shifts only depth by
  ≤1.9e-05 m (613 pixels, 0 semantic/normal/stress diffs) — the
  jump re-derives `t` at the nudged exit face instead of accumulating
  DDA steps.
- **Surprise hook (prediction error only):** `SurpriseMonitor`
  (`python/world_model.py`) — per-channel running-RMS z-scores over
  the telemetry error vector (peak stress, CoM margin, enclosure,
  energy delta, latent norm), weighted-RMS combined score, adaptive
  threshold (EMA mean + k·std), flagged samples excluded from the
  EMA (no detector poisoning), bounded dreaming priority queue
  (evict-lowest). Wired into `mcp_adapter.py` as MCP tools
  `surprise_poll` / `surprise_stats` + in-process `observe_surprise`.
  **State-hash divergence is never fed to this channel:** it is a
  determinism bug, routed to a separate alert log with strict
  assert/dump semantics (`check_hash` strict mode,
  `assert_hash_equal`, replay verifier). Also fixed a latent
  `NumpyLatentPredictor.predict` single-sample crash on this path.
- **Verification:** C **151/151** + ray fuzz, Python smoke **73** checks,
  bridge 17 — all green.

#### Windows validation & hardening (v3.3.1, same release cycle)

- **CI-verified MSVC build:** `.github/workflows/windows.yml` runs on
  `windows-latest`: CMake `-DNEXUS_VIEWER=ON`, MSVC
  `/O2 /arch:AVX2 /fp:precise /W4 /openmp`. The OpenMP surface is the
  single `#pragma omp parallel for schedule(dynamic, 1)` in
  `nexus_world_step_batch` — OpenMP 2.0 legal after changing its loop
  variable to a signed `int32_t` (MSVC's OpenMP 2.0 runtime rejects
  unsigned iteration variables). Full gates green on Windows: C
  determinism **151/151**, differential ray fuzz, Python smoke
  **73**, bridge 17.
- **Cross-platform determinism confirmed:** the M0 scenario
  (seed 42, scripted 1500 ticks) hashes to `7b3face2afbd32e1` on
  **both** Linux/gcc and Windows/MSVC — the test prints an
  `M0HASH=` line and CI compares it against the Linux pin. MSVC
  `/fp:precise` + GCC `-ffp-contract=off` really are bit-identical
  here (the scenario is trig-fed, so this also covers libm ulp
  agreement for the exercised paths).
- **Bugs the Windows pass actually found (all fixed):**
  `bench_throughput.c` used POSIX `clock_gettime` (→ `GetTickCount64`
  under `_WIN32`); the Godot bridge bound the *internal*
  `nw_voxel_get`, absent from DLL exports (Linux `.so` default
  visibility hid it) — new public `nexus_world_voxel_get` export
  (additive ABI), `save_prototype` was silently broken on Windows;
  the viewer's `WinMain` needed `WIN32_EXECUTABLE` (else LNK2019);
  `test_determinism.c` used `unistd.h`/`getpid()` (→
  `process.h`/`_getpid`, portable tmp prefix); one compound literal
  removed; MSVC non-x64 rdtsc fallback added.
- **SHM read-only attach is now literal:** Win32 `create=0` uses
  `OpenFileMappingA(FILE_MAP_READ)` (previously `CreateFileMappingA`
  silently *created* the segment); POSIX readers open `O_RDONLY` +
  `PROT_READ`. Publishing through a read-only view returns an error
  instead of faulting. The viewer still renders from the seqlock
  snapshot stream and never stalls Trunk ticks.
- **Differential ray fuzz** (`tests/test_ray_fuzz.c`, links engine
  objects via `NW_API_EMPTY`): production `nw_raycast` vs an
  independent no-skip/no-broadphase reference DDA over 20,000 rays
  in a hostile world (absent/fluid-only/sparse/dense/wall/corner
  chunks, entities straddling chunk and superchunk boundaries,
  axis-aligned and face-grazing rays, fan mode on/off). Result:
  **zero hard mismatches** — hit/miss, material, entity id/index and
  normals exact within a kind; entity Δt = 0; voxel Δt ≤ 1.1e-4;
  exactly **1 epsilon tie-flip** (voxel face vs entity face 4e-6 m
  apart) inside the documented jump-epsilon band. `solid_count`
  brute-force audits pass after direct sculpt, public sculpt/weld
  tools, hot-state load, and fork sync.
- **SurpriseMonitor hardening:** warm-up gating pinned by test;
  **Winsorized** EMA updates (channel errors clamp at 3×RMS, score
  at mean+2σ — an isolated spike moves thresholds negligibly while
  a persistent shift still converges); first-sample seed inflation
  fixed (score re-seeded against just-seeded RMS); **streak-triggered
  regime re-baseline** after 48 consecutive flagged ticks so a new
  regime cannot freeze the threshold indefinitely; **burst dedup**
  folds consecutive same-channel flags into one spanned dreaming
  event (`count`/`end_tick`). Hash-divergence channel untouched.
- **Windows bench (CI VM, not target hardware):** occ ~19,549/s
  single / ~49,308/s batch×12; raycast (64×64) ~773/s / ~1,608/s.
  **7535HS figures are pending a local run** of
  `scripts/windows_validation.ps1`, which builds, tests, compares
  M0HASH, logs `bench_throughput` to `windows_bench_log.txt`, and
  soaks `nexus_viewer.exe` read-only against
  `scripts/shm_publisher.py` for 60 s while asserting the Trunk
  keeps ticking.

## 4. Determinism contract

Hashed (FNV-1a 64) and serialised in hot-state/WAL: tick, RNG state,
seed, yaw/pitch, signal/energy accounting, hazard damage, wind, time,
**gravity**, **substep count**, **weather + lightning**, **inventory**, fractured count, goal descriptor,
held link, every entity (adjacency-sorted slab order), rope joints, and
every chunk page (coordinate order) including **sparse burn timers**.
Recomputed on load (never serialised): maintained cell counts
(water/snow/fire/conductors), the signal field, submerged fractions.

Derived fields excluded from the hash hold no information that can't be
rebuilt from the hashed state, which is what makes
`save → steps → reload → replay ⇒ identical hash` hold exactly.

One deliberate semantic: `sync_dirty_chunks` commits chunk pages plus
energy/signal accounting back to the Trunk; **entity state is not merged
there** (use hot-state transfer for full copies). This is documented in
the header and covered by tests rather than hidden.

## 5. Measured performance (2-core CI sandbox)

`make` then `./build/bench_throughput` (starter scene + 12 blocks,
4 XPBD substeps, `-O3 -mavx2 -fopenmp`). Expect ~3–6× on the target
6C/12T 7535HS, especially batched.

| Metric | Measured |
|---|---|
| physics + occ, single | ~20,344 steps/s |
| physics + occ, batch ×12 | ~37,992 steps/s |
| physics + 64×64 rays, single | ~1,041 steps/s |
| physics + 64×64 rays, batch ×12 | ~1,783 steps/s |
| (Windows CI VM) physics + occ, single/batch×12 | ~19,549 / ~49,308 steps/s |
| (Windows CI VM) physics + 64×64 rays, single/batch×12 | ~773 / ~1,608 steps/s |
| CoW fork create+destroy | ~0.8 µs |
| hot-state (starter world) | 22,016 B, 64 B-aligned (burn timers are sparse) |
| greedy `.glb` (starter world) | ~13.4 KB (naive meshing ≈ 1.0 MB) |

## 6. Tests

- **C gate:** `make test` — 151 checks covering the Milestone-0
  determinism contract (54) through v3.0 systems (signals, doors,
  replay audit, hazard, blast, restitution, ropes, water, wind,
  day/night, terrain, inventory, fire spread/extinguish, rain/snow/
  lightning, creatures, structures), plus SHM round-trip, NaN
  rejection, batch≡single hashes and stress fracture. Growth:
  54 → 64 → 71 → 75 → 86 → 108 → 119 → 135 → **151** (v3.3.1 adds
  replay-integrity, hot-slab alignment, raycast goldens, NRP4 layout
  audit, RECORD-with-WAL-off pin and public voxel_get; the separate
  `test_ray_fuzz` binary — 17 checks — differential-tests the raycast
  against a reference DDA and audits `solid_count` after every
  mutation class).
- **Python smoke:** `python3 tests/test_python_smoke.py` — ctypes/NumPy
  zero-copy views, hot-state replay, fork CoW + sync, GoalVM, blueprint
  gate, Netron bridge + CEGIS, GLB header/greedy vertex count, WAL and
  replay audit, SHM, every v2.1–v3.0 subsystem through Python,
  Gymnasium wrapper + `check_env`, CLI audit/hash, batch≡single,
  world-model ridge + surprise, MCP dispatch (incl. weather/worldgen).
- **Examples:** `examples/quickstart.py` (gate → dream → world model →
  GLB) and `examples/gym_random.py` (200 random Gym steps + render).

## 7. Honest limitations

- Dynamics are axis-aligned boxes: no free-rotation integration
  (compound bodies use union AABBs; ROTATE is a discrete quarter-turn).
  Creatures are heading-steered AABBs, not articulated bodies.
- Stress is a game-scale load model, not FEM.
- Raycasts pass through water, fire and powered doors; the occ cube is
  where fluids/flames are visible to agents.
- Water/snow/fire flow only within allocated chunks (precipitation
  allocates around the agent; the world cannot grow unboundedly).
- Weather is area-local precipitation + global gusts — no cloud
  simulation, no wind field transport of loose voxels beyond bodies.
- Determinism is guaranteed per-platform (same compiler/flags word
  sizes); hot-state/WAL byte formats change between minor versions —
  always audit files exported by the current build.
- The Win32/OpenGL viewer is Windows-only and was not exercised on CI;
  CMakeLists is maintained but the sandbox verifies via `make`.
- `sync_dirty_chunks` does not merge entity state, by design (§4).

## 8. Suggested next steps

1. Creature behaviours as GoalVM-driven policies (approach/hold/flee
   headings from goal terms instead of hashed wandering).
2. Thermal light/fire light channel in raycast shading; smoke voxels.
3. Multi-agent support (second controlled entity sharing the slab).
4. View-dependent occ cube rotation for non-agent viewpoints.
5. Windows-side verification pass for the GL viewer + CMake build.

---

*Build:* `make` (no CMake required) · *Test:* `make test` ·
*Bench:* `./build/bench_throughput` · *Python:* `python3 tests/test_python_smoke.py`
