"""
nexus_env.py -- zero-copy ctypes + NumPy batched wrapper for nexus_world v2.

One shared library, N worlds. `step_batch` makes a single C call for the
whole batch (OpenMP-parallel inside C), and observations are exposed as
NumPy views directly onto the ctypes buffers -- no per-step Python copies.

Action vector layout (float32, length 11) accepted by `step`/`step_batch`
as a convenience, plus full NexusAction dicts for exact control:

    [move_fwd, move_strafe, jump, look_yaw, look_pitch,
     tool_x, tool_y, tool_z, tool_material_or_0]

`tool_op` and `signal_out` are passed separately (scalars or per-env
arrays for batches).

Requires: numpy. Gymnasium is used only if installed (the wrapper also
works standalone with reset/step returning (obs_dict, reward, done, info)).
"""
from __future__ import annotations

import ctypes
import os
import sys
from dataclasses import dataclass, field
from typing import Dict, Iterable, List, Optional, Sequence

import numpy as np

# --------------------------------------------------------------------------
# ABI mirrors (must match include/nexus_world.h exactly)
# --------------------------------------------------------------------------
NW_OBS_W = 64
NW_OBS_H = 64
NW_OBS_PIXELS = NW_OBS_W * NW_OBS_H
NW_LOCAL_OCC_WORDS = 64
NW_PROPRIO_DIM = 48
NW_TELEMETRY_DIM = 16
NW_MAX_GOAL_TERMS = 16
NW_ABI_VERSION = 2
NW_FAR_DEPTH = 32.0

NW_OK = 0
NW_ERR_INVALID_ARG = -1
NW_ERR_OUT_OF_MEMORY = -2
NW_ERR_VERSION_MISMATCH = -3
NW_ERR_VERIFY_FAILED = -4
NW_ERR_IO = -5
NW_ERR_NAN_DETECTED = -6

NW_OBS_FLAG_OCC_ONLY = 1 << 0
NW_OBS_FLAG_FULL_RAY = 1 << 1
NW_OBS_FLAG_RECORD = 1 << 2

TOOL_NONE = 0
TOOL_GRAB_DROP = 1
TOOL_SPAWN_BLOCK = 2
TOOL_SCULPT_VOXEL = 3
TOOL_WELD_MERGE = 4
TOOL_WIRE_SIGNAL = 5
TOOL_REPAIR_STRESS = 6
TOOL_ROTATE = 7
TOOL_BLAST = 8
TOOL_ROPE = 9
TOOL_COLLECT = 10
TOOL_PLACE_INVENTORY = 11
TOOL_SPAWN_CREATURE = 12
TOOL_IGNITE = 13

MAT_EMPTY, MAT_STONE, MAT_WOOD, MAT_METAL, MAT_WIRE, MAT_SENSOR, MAT_ACTUATOR, MAT_DOOR, MAT_HAZARD, MAT_WATER, MAT_FIRE, MAT_LEAF, MAT_SNOW = range(13)

WEATHER_CLEAR = 0
WEATHER_RAIN = 1
WEATHER_STORM = 2
WEATHER_SNOW = 3

GOAL_REACH_POS = 1
GOAL_STACK_HEIGHT = 2
GOAL_BUILD_ENCLOSURE = 3
GOAL_SPAN_GAP = 4
GOAL_CARRY_TO_ZONE = 5
GOAL_KEEP_STRESS_BELOW = 6
GOAL_ACTIVATE_SIGNAL = 7
GOAL_SURVIVE_TICKS = 8
GOAL_INVENTORY_COUNT = 9
GOAL_CREATURE_NEAR = 10

VIOL_COM_UNSTABLE = 1 << 0
VIOL_OVER_STRESS = 1 << 1
VIOL_EGRESS_BLOCKED = 1 << 2
VIOL_ENERGY_OVER = 1 << 3


class NexusObs(ctypes.Structure):
    _fields_ = [
        ("depth", ctypes.c_float * NW_OBS_PIXELS),
        ("normal_oct", ctypes.c_uint16 * NW_OBS_PIXELS),
        ("semantic", ctypes.c_uint8 * NW_OBS_PIXELS),
        ("stress_afford", ctypes.c_uint8 * NW_OBS_PIXELS),
        ("occ_16x16x16", ctypes.c_uint64 * NW_LOCAL_OCC_WORDS),
        ("proprio", ctypes.c_float * NW_PROPRIO_DIM),
        ("telemetry", ctypes.c_float * NW_TELEMETRY_DIM),
        ("reward", ctypes.c_float),
        ("done_reason", ctypes.c_uint32),
        ("tick", ctypes.c_uint64),
        ("state_hash", ctypes.c_uint64),
    ]


class NexusAction(ctypes.Structure):
    _fields_ = [
        ("move", ctypes.c_float * 3),
        ("look", ctypes.c_float * 2),
        ("tool_param", ctypes.c_float * 4),
        ("tool_op", ctypes.c_int32),
        ("agent_id", ctypes.c_uint32),
        ("flags", ctypes.c_uint32),
        ("signal_out", ctypes.c_uint16),
        ("reserved", ctypes.c_uint16),
    ]


class NexusGoalTerm(ctypes.Structure):
    _fields_ = [
        ("op", ctypes.c_uint32),
        ("target_entity", ctypes.c_uint32),
        ("weight", ctypes.c_float),
        ("threshold", ctypes.c_float),
        ("target_xyz", ctypes.c_float * 3),
        ("reserved", ctypes.c_float),
    ]


class NexusGoalDesc(ctypes.Structure):
    _fields_ = [
        ("term_count", ctypes.c_uint32),
        ("max_ticks", ctypes.c_uint32),
        ("terms", NexusGoalTerm * NW_MAX_GOAL_TERMS),
    ]


class NexusWorldConfig(ctypes.Structure):
    _fields_ = [
        ("abi_version", ctypes.c_uint32),
        ("seed", ctypes.c_uint32),
        ("max_entities", ctypes.c_uint32),
        ("max_chunks", ctypes.c_uint32),
        ("substeps", ctypes.c_uint32),
        ("obs_width", ctypes.c_uint32),
        ("obs_height", ctypes.c_uint32),
        ("enable_wal", ctypes.c_uint32),
    ]


class NexusVerifyReport(ctypes.Structure):
    _fields_ = [
        ("passed", ctypes.c_uint32),
        ("violation_code", ctypes.c_uint32),
        ("offending_entity_id", ctypes.c_uint32),
        ("reserved", ctypes.c_uint32),
        ("peak_stress_ratio", ctypes.c_float),
        ("min_com_margin", ctypes.c_float),
        ("witness_state_hash", ctypes.c_uint64),
    ]


class NexusPerfStats(ctypes.Structure):
    _fields_ = [
        ("ticks", ctypes.c_uint64),
        ("substeps", ctypes.c_uint64),
        ("chunk_lookups", ctypes.c_uint64),
        ("chunk_cache_hits", ctypes.c_uint64),
        ("raycasts", ctypes.c_uint64),
        ("signal_cells", ctypes.c_uint64),
        ("stress_supports", ctypes.c_uint64),
        ("ray_vox_cycles", ctypes.c_uint64),
        ("ray_lookup_cycles", ctypes.c_uint64),
        ("ray_ent_cycles", ctypes.c_uint64),
        ("ray_pack_cycles", ctypes.c_uint64),
    ]


assert ctypes.sizeof(NexusPerfStats) == 88, ctypes.sizeof(NexusPerfStats)
assert ctypes.sizeof(NexusObs) == 33560, ctypes.sizeof(NexusObs)
assert ctypes.sizeof(NexusAction) == 52
assert ctypes.sizeof(NexusGoalTerm) == 32
assert ctypes.sizeof(NexusGoalDesc) == 520
assert ctypes.sizeof(NexusWorldConfig) == 32
assert ctypes.sizeof(NexusVerifyReport) == 32


class NexusShmSnapshot(ctypes.Structure):
    """Mirror of nexus_shm.h NexusShmSnapshot (808 bytes)."""
    _fields_ = [
        ("magic", ctypes.c_uint32),
        ("version", ctypes.c_uint32),
        ("seq", ctypes.c_uint64),
        ("tick", ctypes.c_uint64),
        ("state_hash", ctypes.c_uint64),
        ("occ", ctypes.c_uint64 * NW_LOCAL_OCC_WORDS),
        ("proprio", ctypes.c_float * NW_PROPRIO_DIM),
        ("telemetry", ctypes.c_float * NW_TELEMETRY_DIM),
        ("done_reason", ctypes.c_uint32),
        ("reserved", ctypes.c_uint32),
    ]


assert ctypes.sizeof(NexusShmSnapshot) == 808, ctypes.sizeof(NexusShmSnapshot)


class NexusError(RuntimeError):
    def __init__(self, code: int, msg: str = ""):
        self.code = code
        super().__init__(f"nexus_world error {code}: {msg}")


def _find_library(explicit: Optional[str] = None) -> str:
    candidates: List[str] = []
    if explicit:
        candidates.append(explicit)
    env = os.environ.get("NEXUS_WORLD_LIB")
    if env:
        candidates.append(env)
    here = os.path.dirname(os.path.abspath(__file__))
    root = os.path.dirname(here)
    names = (
        ["libnexus_world.so", "nexus_world.dll", "libnexus_world.dylib"]
        if sys.platform != "win32"
        else ["nexus_world.dll", "libnexus_world.dll"]
    )
    for base in (os.path.join(root, "build"), os.path.join(root, "build", "Release"),
                 here, root):
        for n in names:
            candidates.append(os.path.join(base, n))
    for c in candidates:
        if os.path.exists(c):
            return c
    raise FileNotFoundError(
        "nexus_world shared library not found; build it first "
        "(cmake -S . -B build && cmake --build build) or set NEXUS_WORLD_LIB. "
        f"Tried: {candidates}"
    )


class _Lib:
    """Loads the C library once and binds every entry point."""

    def __init__(self, path: Optional[str] = None):
        self.path = _find_library(path)
        lib = ctypes.CDLL(self.path)
        self.lib = lib
        P = ctypes.c_void_p
        lib.nexus_world_abi_version.restype = ctypes.c_uint32
        lib.nexus_world_last_error.restype = ctypes.c_char_p
        lib.nexus_world_last_error.argtypes = [P]
        lib.nexus_world_create.restype = ctypes.c_int
        lib.nexus_world_create.argtypes = [ctypes.POINTER(NexusWorldConfig),
                                           ctypes.POINTER(P)]
        lib.nexus_world_destroy.argtypes = [P]
        lib.nexus_world_destroy.restype = None
        lib.nexus_world_set_goal.restype = ctypes.c_int
        lib.nexus_world_set_goal.argtypes = [P, ctypes.POINTER(NexusGoalDesc)]
        lib.nexus_world_set_wind.restype = ctypes.c_int
        lib.nexus_world_set_wind.argtypes = [P, ctypes.c_float, ctypes.c_float,
                                             ctypes.c_float]
        lib.nexus_world_set_time.restype = ctypes.c_int
        lib.nexus_world_set_time.argtypes = [P, ctypes.c_float]
        lib.nexus_world_gen_terrain.restype = ctypes.c_int
        lib.nexus_world_gen_terrain.argtypes = [P, ctypes.c_uint32, ctypes.c_uint32]
        lib.nexus_world_set_weather.restype = ctypes.c_int
        lib.nexus_world_set_weather.argtypes = [P, ctypes.c_uint32, ctypes.c_float]
        lib.nexus_world_gen_structures.restype = ctypes.c_int
        lib.nexus_world_gen_structures.argtypes = [P, ctypes.c_uint32]
        lib.nexus_world_set_gravity.restype = ctypes.c_int
        lib.nexus_world_set_gravity.argtypes = [P, ctypes.c_float]
        lib.nexus_world_set_substeps.restype = ctypes.c_int
        lib.nexus_world_set_substeps.argtypes = [P, ctypes.c_uint32]
        lib.nexus_world_perf_stats.restype = ctypes.c_int
        lib.nexus_world_perf_stats.argtypes = [P, ctypes.POINTER(NexusPerfStats)]
        lib.nexus_world_reset.restype = ctypes.c_int
        lib.nexus_world_reset.argtypes = [P, ctypes.c_uint32, ctypes.c_uint32,
                                          ctypes.POINTER(NexusObs)]
        lib.nexus_world_step.restype = ctypes.c_int
        lib.nexus_world_step.argtypes = [P, ctypes.POINTER(NexusAction),
                                         ctypes.c_uint32, ctypes.c_uint32,
                                         ctypes.POINTER(NexusObs)]
        lib.nexus_world_step_batch.restype = ctypes.c_int
        lib.nexus_world_step_batch.argtypes = [ctypes.POINTER(P), ctypes.c_uint32,
                                               ctypes.POINTER(NexusAction),
                                               ctypes.c_uint32, ctypes.c_uint32,
                                               ctypes.POINTER(NexusObs)]
        lib.nexus_world_fork.restype = ctypes.c_int
        lib.nexus_world_fork.argtypes = [P, ctypes.POINTER(P)]
        lib.nexus_world_sync_dirty_chunks.restype = ctypes.c_int
        lib.nexus_world_sync_dirty_chunks.argtypes = [P, P]
        lib.nexus_world_hot_state_size.restype = ctypes.c_size_t
        lib.nexus_world_hot_state_size.argtypes = [P]
        lib.nexus_world_save_hot_state.restype = ctypes.c_int
        lib.nexus_world_save_hot_state.argtypes = [P, P, ctypes.c_size_t]
        lib.nexus_world_load_hot_state.restype = ctypes.c_int
        lib.nexus_world_load_hot_state.argtypes = [P, P, ctypes.c_size_t]
        lib.nexus_world_state_hash.restype = ctypes.c_uint64
        lib.nexus_world_state_hash.argtypes = [P]
        lib.nexus_world_verify_blueprint.restype = ctypes.c_int
        lib.nexus_world_verify_blueprint.argtypes = [
            P, ctypes.POINTER(NexusAction), ctypes.c_uint32,
            ctypes.POINTER(NexusVerifyReport)]
        lib.nexus_world_save_wal.restype = ctypes.c_int
        lib.nexus_world_save_wal.argtypes = [P, ctypes.c_char_p]
        lib.nexus_world_load_wal.restype = ctypes.c_int
        lib.nexus_world_load_wal.argtypes = [P, ctypes.c_char_p]
        lib.nexus_world_export_replay.restype = ctypes.c_int
        lib.nexus_world_export_replay.argtypes = [P, ctypes.c_char_p]
        lib.nexus_world_export_glb.restype = ctypes.c_int
        lib.nexus_world_export_glb.argtypes = [P, ctypes.c_char_p]
        lib.nexus_world_replay_verify.restype = ctypes.c_int
        lib.nexus_world_replay_verify.argtypes = [ctypes.c_char_p,
                                                  ctypes.POINTER(ctypes.c_uint64),
                                                  ctypes.POINTER(ctypes.c_uint64)]
        # SHM snapshot bus (same shared library)
        lib.nexus_shm_open.restype = P
        lib.nexus_shm_open.argtypes = [ctypes.c_char_p, ctypes.c_int]
        lib.nexus_shm_close.restype = None
        lib.nexus_shm_close.argtypes = [P]
        lib.nexus_shm_publish.restype = ctypes.c_int
        lib.nexus_shm_publish.argtypes = [P, ctypes.POINTER(NexusShmSnapshot)]
        lib.nexus_shm_read.restype = ctypes.c_int
        lib.nexus_shm_read.argtypes = [P, ctypes.POINTER(NexusShmSnapshot)]
        if lib.nexus_world_abi_version() != NW_ABI_VERSION:
            raise RuntimeError(f"ABI mismatch: library reports "
                               f"{lib.nexus_world_abi_version()}, expected {NW_ABI_VERSION}")

    def last_error(self, handle) -> str:
        raw = self.lib.nexus_world_last_error(handle)
        return raw.decode("utf-8", "replace") if raw else ""


_LIB: Optional[_Lib] = None


def lib(path: Optional[str] = None) -> _Lib:
    global _LIB
    if _LIB is None:
        _LIB = _Lib(path)
    return _LIB


# --------------------------------------------------------------------------
# Observation views
# --------------------------------------------------------------------------
def obs_to_dict(obs: NexusObs) -> Dict[str, np.ndarray]:
    """Zero-copy NumPy views onto a NexusObs ctypes buffer."""
    n = np.ctypeslib.as_array
    return {
        "depth": n(obs.depth).reshape(NW_OBS_H, NW_OBS_W),
        "normal_oct": n(obs.normal_oct).reshape(NW_OBS_H, NW_OBS_W),
        "semantic": n(obs.semantic).reshape(NW_OBS_H, NW_OBS_W),
        "stress_afford": n(obs.stress_afford).reshape(NW_OBS_H, NW_OBS_W),
        "occ": n(obs.occ_16x16x16),                # (64,) uint64 bitmask words
        "proprio": n(obs.proprio),                 # (48,)
        "telemetry": n(obs.telemetry),             # (16,)
        "reward": float(obs.reward),
        "done_reason": int(obs.done_reason),
        "tick": int(obs.tick),
        "state_hash": int(obs.state_hash),
    }


def occ_to_cube(occ_words: np.ndarray) -> np.ndarray:
    """(64,) uint64 words -> (16,16,16) bool cube [x,y,z] local coords."""
    bits = np.unpackbits(
        np.asarray(occ_words, dtype="<u8").view(np.uint8)
    )
    # unpackbits is MSB-first per byte; rebuild LSB-first bit order.
    bits = bits.reshape(-1, 8)[:, ::-1].reshape(-1).astype(bool)
    cube = bits[:4096].reshape(16, 16, 16, order="F")  # x fastest
    return cube


# --------------------------------------------------------------------------
# Helpers to build actions / goals
# --------------------------------------------------------------------------
def make_action(vec: Optional[Sequence[float]] = None, *, move=(0, 0, 0),
                look=(0, 0), tool_param=(0, 0, 0, 0), tool_op=TOOL_NONE,
                signal_out=0, agent_id=0) -> NexusAction:
    a = NexusAction()
    if vec is not None:
        v = list(vec) + [0.0] * (11 - len(vec))
        move = (v[0], v[1], v[2])
        look = (v[3], v[4])
        tool_param = (v[5], v[6], v[7], v[8])
    a.move[0], a.move[1], a.move[2] = (float(x) for x in move)
    a.look[0], a.look[1] = (float(x) for x in look)
    for i in range(4):
        a.tool_param[i] = float(tool_param[i])
    a.tool_op = int(tool_op)
    a.agent_id = int(agent_id)
    a.signal_out = int(signal_out)
    return a


def make_goal(terms: Sequence[dict], max_ticks: int = 0) -> NexusGoalDesc:
    """terms: list of dicts {op, weight, threshold, target_xyz, target_entity}"""
    g = NexusGoalDesc()
    g.term_count = len(terms)
    g.max_ticks = int(max_ticks)
    for i, t in enumerate(terms):
        term = g.terms[i]
        term.op = int(t["op"])
        term.target_entity = int(t.get("target_entity", 0))
        term.weight = float(t.get("weight", 1.0))
        term.threshold = float(t.get("threshold", 0.0))
        xyz = t.get("target_xyz", (0.0, 0.0, 0.0))
        term.target_xyz[0], term.target_xyz[1], term.target_xyz[2] = xyz
    return g


@dataclass
class VerifyReport:
    passed: bool
    violation_code: int
    offending_entity_id: int
    peak_stress_ratio: float
    min_com_margin: float
    witness_state_hash: int

    @property
    def violations(self) -> List[str]:
        names = {
            VIOL_COM_UNSTABLE: "COM_UNSTABLE",
            VIOL_OVER_STRESS: "OVER_STRESS",
            VIOL_EGRESS_BLOCKED: "EGRESS_BLOCKED",
            VIOL_ENERGY_OVER: "ENERGY_OVER",
        }
        return [n for bit, n in names.items() if self.violation_code & bit]

    def to_dict(self) -> dict:
        return {
            "passed": self.passed,
            "violation_code": self.violation_code,
            "violations": self.violations,
            "offending_entity_id": self.offending_entity_id,
            "peak_stress_ratio": self.peak_stress_ratio,
            "min_com_margin": self.min_com_margin,
            "witness_state_hash": self.witness_state_hash,
        }


# --------------------------------------------------------------------------
# Single-world handle
# --------------------------------------------------------------------------
class NexusWorld:
    """One nexus_world instance (Trunk or Dreaming Fork)."""

    def __init__(self, seed: int = 1, *, max_entities: int = 256,
                 max_chunks: int = 512, substeps: int = 4,
                 enable_wal: bool = False, lib_path: Optional[str] = None,
                 _handle=None):
        self._lib = lib(lib_path)
        self._obs = NexusObs()
        self._shm_handle = None
        self._shm_name = None
        if _handle is not None:
            self._handle = _handle
            return
        cfg = NexusWorldConfig()
        cfg.abi_version = NW_ABI_VERSION
        cfg.seed = int(seed) & 0xFFFFFFFF
        cfg.max_entities = int(max_entities)
        cfg.max_chunks = int(max_chunks)
        cfg.substeps = int(substeps)
        cfg.obs_width = NW_OBS_W
        cfg.obs_height = NW_OBS_H
        cfg.enable_wal = 1 if enable_wal else 0
        handle = ctypes.c_void_p()
        code = self._lib.lib.nexus_world_create(ctypes.byref(cfg),
                                                ctypes.byref(handle))
        if code != NW_OK or not handle.value:
            raise NexusError(code, "nexus_world_create failed")
        self._handle = handle

    # -- lifecycle --------------------------------------------------------
    def close(self):
        if getattr(self, "_shm_handle", None) is not None:
            self._lib.lib.nexus_shm_close(self._shm_handle)
            self._shm_handle = None
            self._shm_name = None
        if getattr(self, "_handle", None) is not None:
            self._lib.lib.nexus_world_destroy(self._handle)
            self._handle = None

    def __del__(self):  # best effort
        try:
            self.close()
        except Exception:
            pass

    def __enter__(self):
        return self

    def __exit__(self, *exc):
        self.close()

    @property
    def handle(self):
        if self._handle is None:
            raise RuntimeError("world is closed")
        return self._handle

    def last_error(self) -> str:
        return self._lib.last_error(self.handle)

    def _check(self, code: int):
        if code != NW_OK:
            raise NexusError(code, self.last_error())

    # -- setup ------------------------------------------------------------
    def reset(self, seed: Optional[int] = None, *,
              obs_flags: int = NW_OBS_FLAG_OCC_ONLY) -> Dict:
        seed = int(self._pending_seed if seed is None else seed)
        code = self._lib.lib.nexus_world_reset(self.handle, seed & 0xFFFFFFFF,
                                               obs_flags, ctypes.byref(self._obs))
        self._check(code)
        return obs_to_dict(self._obs)

    _pending_seed = 1

    def set_goal(self, goal: NexusGoalDesc):
        self._check(self._lib.lib.nexus_world_set_goal(
            self.handle, ctypes.byref(goal)))

    # -- environment (v2.4) -------------------------------------------------
    def set_wind(self, x: float, y: float, z: float):
        """Wind acceleration vector in m/s^2."""
        self._check(self._lib.lib.nexus_world_set_wind(
            self.handle, ctypes.c_float(x), ctypes.c_float(y), ctypes.c_float(z)))

    def set_time(self, day_frac: float):
        """Day/night clock: 0=sunrise, .25=noon, .5=sunset, .75=midnight."""
        self._check(self._lib.lib.nexus_world_set_time(
            self.handle, ctypes.c_float(day_frac)))

    def gen_terrain(self, seed: int, max_height: int = 4):
        """Procedural heightmap terrain over the platform region."""
        self._check(self._lib.lib.nexus_world_gen_terrain(
            self.handle, int(seed) & 0xFFFFFFFF, int(max_height) & 0xFFFFFFFF))

    def set_weather(self, weather: int, intensity: float = 1.0):
        """Weather system (WEATHER_CLEAR/RAIN/STORM/SNOW) + intensity 0..1."""
        self._check(self._lib.lib.nexus_world_set_weather(
            self.handle, int(weather) & 0xFFFFFFFF, ctypes.c_float(intensity)))

    def gen_structures(self, seed: int):
        """Scatter trees/boulders/ruins over the current voxel surface."""
        self._check(self._lib.lib.nexus_world_gen_structures(
            self.handle, int(seed) & 0xFFFFFFFF))

    def set_gravity(self, gravity: float):
        """World gravity in m/s^2 (0 = space, 9.81 = Earth)."""
        self._check(self._lib.lib.nexus_world_set_gravity(
            self.handle, ctypes.c_float(gravity)))

    def set_substeps(self, substeps: int):
        """XPBD substeps per tick (1..16); trades accuracy for speed."""
        self._check(self._lib.lib.nexus_world_set_substeps(
            self.handle, int(substeps) & 0xFFFFFFFF))

    def perf_stats(self) -> Dict[str, int]:
        """Cumulative per-handle diagnostics counters (never hashed)."""
        st = NexusPerfStats()
        self._check(self._lib.lib.nexus_world_perf_stats(
            self.handle, ctypes.byref(st)))
        return {name: int(getattr(st, name)) for name, _ in NexusPerfStats._fields_}

    # -- stepping ---------------------------------------------------------
    def step(self, action=None, *, vec=None, tool_op=TOOL_NONE, signal_out=0,
             frame_skip: int = 1, obs_flags: int = NW_OBS_FLAG_OCC_ONLY) -> Dict:
        if isinstance(action, NexusAction):
            act = action
        elif action is not None:
            act = make_action(action, tool_op=tool_op, signal_out=signal_out)
        else:
            act = make_action(vec, tool_op=tool_op, signal_out=signal_out)
        code = self._lib.lib.nexus_world_step(
            self.handle, ctypes.byref(act), int(frame_skip), int(obs_flags),
            ctypes.byref(self._obs))
        self._check(code)
        return obs_to_dict(self._obs)

    # -- forks / snapshots -------------------------------------------------
    def fork(self) -> "NexusWorld":
        out = ctypes.c_void_p()
        self._check(self._lib.lib.nexus_world_fork(self.handle, ctypes.byref(out)))
        return NexusWorld(_handle=out, lib_path=None)

    def sync_dirty_chunks_from(self, src: "NexusWorld"):
        self._check(self._lib.lib.nexus_world_sync_dirty_chunks(
            self.handle, src.handle))

    def state_hash(self) -> int:
        return int(self._lib.lib.nexus_world_state_hash(self.handle))

    def hot_state(self) -> bytes:
        size = self._lib.lib.nexus_world_hot_state_size(self.handle)
        buf = ctypes.create_string_buffer(size)
        self._check(self._lib.lib.nexus_world_save_hot_state(
            self.handle, buf, size))
        return buf.raw[:size]

    def load_hot_state(self, data: bytes):
        buf = ctypes.create_string_buffer(bytes(data), len(data))
        self._check(self._lib.lib.nexus_world_load_hot_state(
            self.handle, buf, len(data)))

    # -- verification -------------------------------------------------------
    def verify_blueprint(self, plan: Sequence) -> VerifyReport:
        """plan: sequence of NexusAction or action-vec sequences/dicts."""
        acts = (NexusAction * len(plan))()
        for i, p in enumerate(plan):
            if isinstance(p, NexusAction):
                acts[i] = p
            elif isinstance(p, dict):
                acts[i] = make_action(
                    p.get("vec"), tool_op=p.get("tool_op", TOOL_NONE),
                    signal_out=p.get("signal_out", 0),
                    tool_param=p.get("tool_param", (0, 0, 0, 0)),
                    move=p.get("move", (0, 0, 0)), look=p.get("look", (0, 0)))
            else:
                acts[i] = make_action(p)
        rep = NexusVerifyReport()
        code = self._lib.lib.nexus_world_verify_blueprint(
            self.handle, acts if plan else None, len(plan), ctypes.byref(rep))
        if code not in (NW_OK, NW_ERR_NAN_DETECTED):
            self._check(code)
        return VerifyReport(
            passed=bool(rep.passed),
            violation_code=int(rep.violation_code),
            offending_entity_id=int(rep.offending_entity_id),
            peak_stress_ratio=float(rep.peak_stress_ratio),
            min_com_margin=float(rep.min_com_margin),
            witness_state_hash=int(rep.witness_state_hash),
        )

    # -- persistence --------------------------------------------------------
    def save_wal(self, path: str):
        self._check(self._lib.lib.nexus_world_save_wal(
            self.handle, os.fsencode(path)))

    def load_wal(self, path: str):
        self._check(self._lib.lib.nexus_world_load_wal(
            self.handle, os.fsencode(path)))

    def export_replay(self, path: str):
        self._check(self._lib.lib.nexus_world_export_replay(
            self.handle, os.fsencode(path)))

    def export_glb(self, path: str):
        self._check(self._lib.lib.nexus_world_export_glb(
            self.handle, os.fsencode(path)))

    # -- SHM snapshot bus ---------------------------------------------------
    def publish_shm(self, name: str = "nexus_world_snap") -> bool:
        """Publish the latest observation (occ+proprio+telemetry+hash) to the
        named SHM segment for viewers/trainers. Opens the segment on first
        use and reuses it. Returns True on success."""
        if self._shm_handle is None or self._shm_name != name:
            if self._shm_handle is not None:
                self._lib.lib.nexus_shm_close(self._shm_handle)
            h = self._lib.lib.nexus_shm_open(os.fsencode(name), 1)
            if not h:
                raise NexusError(NW_ERR_IO, f"cannot open shm segment {name!r}")
            self._shm_handle = h
            self._shm_name = name
        snap = NexusShmSnapshot()
        snap.magic = 0x4D58534E
        snap.version = 1
        snap.tick = int(self._obs.tick)
        snap.state_hash = int(self._obs.state_hash)
        for i in range(NW_LOCAL_OCC_WORDS):
            snap.occ[i] = int(self._obs.occ_16x16x16[i])
        for i in range(NW_PROPRIO_DIM):
            snap.proprio[i] = float(self._obs.proprio[i])
        for i in range(NW_TELEMETRY_DIM):
            snap.telemetry[i] = float(self._obs.telemetry[i])
        snap.done_reason = int(self._obs.done_reason)
        return self._lib.lib.nexus_shm_publish(
            self._shm_handle, ctypes.byref(snap)) == 0


def read_shm_snapshot(name: str = "nexus_world_snap") -> Optional[Dict]:
    """Attach (read-only) to a segment and read one snapshot dict, or None
    if no publisher has written yet. This is the viewer-side API."""
    L = lib()
    h = L.lib.nexus_shm_open(os.fsencode(name), 0)
    if not h:
        h = L.lib.nexus_shm_open(os.fsencode(name), 1)
    if not h:
        return None
    try:
        snap = NexusShmSnapshot()
        if L.lib.nexus_shm_read(h, ctypes.byref(snap)) != 0:
            return None
        return {
            "tick": int(snap.tick),
            "state_hash": int(snap.state_hash),
            "done_reason": int(snap.done_reason),
            "occ": np.array(snap.occ, dtype=np.uint64),
            "proprio": np.array(snap.proprio, dtype=np.float32),
            "telemetry": np.array(snap.telemetry, dtype=np.float32),
        }
    finally:
        L.lib.nexus_shm_close(h)


def replay_verify(path: str) -> Dict:
    """Audit a flight-recorder replay: re-simulate from its seed under its
    recorded config fingerprint and compare hashes."""
    L = lib()
    actual = ctypes.c_uint64(0)
    expected = ctypes.c_uint64(0)
    code = L.lib.nexus_world_replay_verify(os.fsencode(path),
                                           ctypes.byref(actual),
                                           ctypes.byref(expected))
    if code != NW_OK:
        raise NexusError(code, f"replay audit failed for {path}")
    return {
        "matches": int(actual.value) == int(expected.value),
        "actual_hash": int(actual.value),
        "expected_hash": int(expected.value),
    }


# --------------------------------------------------------------------------
# Batched environments (the training fast path)
# --------------------------------------------------------------------------
class NexusBatchEnv:
    """N independent worlds stepped in ONE C call (OpenMP inside).

    Observations are returned as stacked NumPy arrays whose rows are
    zero-copy views onto per-world NexusObs buffers retained by this
    object -- valid until the next step_batch call on that world.
    """

    def __init__(self, n_envs: int, seed: int = 1, *,
                 max_entities: int = 256, max_chunks: int = 512,
                 substeps: int = 4, lib_path: Optional[str] = None):
        self.n = int(n_envs)
        self._lib = lib(lib_path)
        self.worlds: List[NexusWorld] = []
        self._ct_handles = (ctypes.c_void_p * self.n)()
        self._obs_buffers = (NexusObs * self.n)()
        for i in range(self.n):
            w = NexusWorld(seed + i, max_entities=max_entities,
                           max_chunks=max_chunks, substeps=substeps,
                           lib_path=lib_path)
            w._pending_seed = (seed + i) & 0xFFFFFFFF
            self.worlds.append(w)
            self._ct_handles[i] = w.handle
        self._seed0 = seed

    def close(self):
        for w in self.worlds:
            w.close()

    def __enter__(self):
        return self

    def __exit__(self, *exc):
        self.close()

    def reset(self, seeds: Optional[Sequence[int]] = None, *,
              obs_flags: int = NW_OBS_FLAG_OCC_ONLY) -> Dict[str, np.ndarray]:
        for i, w in enumerate(self.worlds):
            seed = seeds[i] if seeds is not None else (self._seed0 + i)
            w.reset(int(seed), obs_flags=obs_flags)
            # copy the reset obs into the batch buffer
            ctypes.memmove(ctypes.byref(self._obs_buffers[i]),
                           ctypes.byref(w._obs), ctypes.sizeof(NexusObs))
        return self._batch_dict()

    def step_batch(self, actions, *, tool_ops=None, signal_outs=None,
                   frame_skip: int = 1,
                   obs_flags: int = NW_OBS_FLAG_OCC_ONLY) -> Dict[str, np.ndarray]:
        """actions: (N,9+) float array/list of vecs, or list[NexusAction]."""
        n = self.n
        acts = (NexusAction * n)()
        seq = list(actions)
        if len(seq) != n:
            raise ValueError(f"expected {n} actions, got {len(seq)}")
        arr = None
        if seq and not isinstance(seq[0], NexusAction):
            arr = np.asarray(seq, dtype=np.float64)
            if arr.ndim != 2 or arr.shape[1] < 5:
                raise ValueError("action array must be (N, >=5)")
        for i in range(n):
            if arr is not None:
                v = arr[i]
                a = make_action(v[:9] if len(v) >= 9 else v)
                if len(v) > 9:
                    a.tool_op = int(v[9])
                if len(v) > 10:
                    a.signal_out = int(v[10])
            else:
                a = seq[i]
            if tool_ops is not None:
                a.tool_op = int(tool_ops[i])
            if signal_outs is not None:
                a.signal_out = int(signal_outs[i])
            acts[i] = a
        code = self._lib.lib.nexus_world_step_batch(
            self._ct_handles, n, acts, int(frame_skip), int(obs_flags),
            self._obs_buffers)
        if code != NW_OK:
            h0 = self.worlds[0]
            raise NexusError(code, h0.last_error() if h0._handle else "batch step failed")
        return self._batch_dict()

    def _batch_dict(self) -> Dict[str, np.ndarray]:
        """Structured-array views straight onto the C obs buffers.

        All arrays below are strided NumPy views (no copy) onto
        ``self._obs_buffers`` and stay valid until the next batch step
        overwrites them -- the standard zero-copy RL convention.
        """
        base = np.ctypeslib.as_array(self._obs_buffers)  # structured view
        out: Dict[str, np.ndarray] = {
            "occ": base["occ_16x16x16"],                    # (N,64) uint64
            "proprio": base["proprio"],                     # (N,48) f32
            "telemetry": base["telemetry"],                 # (N,16) f32
            "reward": base["reward"],                       # (N,) f32
            "done_reason": base["done_reason"],             # (N,) u32
            "tick": base["tick"],                           # (N,) u64
            "state_hash": base["state_hash"],               # (N,) u64
            "depth": base["depth"].reshape(self.n, NW_OBS_H, NW_OBS_W),
            "semantic": base["semantic"].reshape(self.n, NW_OBS_H, NW_OBS_W),
            "normal_oct": base["normal_oct"].reshape(self.n, NW_OBS_H, NW_OBS_W),
            "stress_afford": base["stress_afford"].reshape(self.n, NW_OBS_H, NW_OBS_W),
        }
        out["done"] = out["done_reason"] != 0
        out["_obs_buffers"] = self._obs_buffers  # escape hatch (documented)
        return out

    def depth_batch(self) -> np.ndarray:
        """(N,64,64) depth view -- valid after a FULL_RAY batch step."""
        return self._batch_dict()["depth"]


class NexusEnv(NexusWorld):
    """Gymnasium-flavoured single env (works without gymnasium installed)."""

    def __init__(self, seed: int = 1, *, obs_flags: int = NW_OBS_FLAG_OCC_ONLY,
                 frame_skip: int = 1, **kw):
        super().__init__(seed, **kw)
        self._pending_seed = seed
        self.obs_flags = obs_flags
        self.frame_skip = frame_skip
        self._seed = seed

    def step(self, action=None, **kw):  # type: ignore[override]
        kw.setdefault("obs_flags", self.obs_flags)
        kw.setdefault("frame_skip", self.frame_skip)
        obs = super().step(action, **kw)
        done = obs["done_reason"] != 0
        info = {"state_hash": obs["state_hash"], "tick": obs["tick"],
                "done_reason": obs["done_reason"]}
        return obs, float(obs["reward"]), bool(done), info

    def render(self):  # pragma: no cover - headless engine
        raise NotImplementedError(
            "headless nexus_world: use export_glb() or the C viewer "
            "(viewer/win32_gl_viewer.c) for rendering")


# --------------------------------------------------------------------------
# Gymnasium wrapper (optional dependency; NexusEnv above remains the
# dependency-free fallback with the same semantics)
# --------------------------------------------------------------------------
try:
    import gymnasium as _gym
except Exception:  # pragma: no cover - exercised only without gymnasium
    _gym = None

if _gym is not None:
    class GymNexusEnv(_gym.Env):
        """Standard Gymnasium env: Dict(occ, proprio, telemetry) obs,
        Box(11) action ([move3, look2, tool_xyz, tool_material, tool_op,
        signal] -- indices 9/10 optional, else use env.tool_op)."""

        metadata = {"render_modes": ["rgb_array"]}

        def __init__(self, seed: int = 1, *,
                     obs_flags: int = NW_OBS_FLAG_OCC_ONLY, frame_skip: int = 1,
                     tool_op: int = TOOL_NONE, signal_out: int = 0,
                     render_mode: Optional[str] = None, **world_kw):
            super().__init__()
            self.render_mode = render_mode
            self._seed = int(seed)
            self.obs_flags = int(obs_flags)
            self.frame_skip = int(frame_skip)
            self.tool_op = int(tool_op)
            self.signal_out = int(signal_out)
            self.world = NexusWorld(self._seed, **world_kw)
            self._last: Optional[Dict] = None
            self.action_space = _gym.spaces.Box(
                low=-1.0, high=1.0, shape=(11,), dtype=np.float32)
            self.observation_space = _gym.spaces.Dict({
                "occ": _gym.spaces.Box(
                    low=np.zeros(NW_LOCAL_OCC_WORDS, dtype=np.uint64),
                    high=np.full(NW_LOCAL_OCC_WORDS, np.iinfo(np.uint64).max,
                                 dtype=np.uint64),
                    dtype=np.uint64),
                "proprio": _gym.spaces.Box(-np.inf, np.inf,
                                           shape=(NW_PROPRIO_DIM,), dtype=np.float32),
                "telemetry": _gym.spaces.Box(-np.inf, np.inf,
                                             shape=(NW_TELEMETRY_DIM,), dtype=np.float32),
            })

        def _pack(self, obs: Dict) -> Dict[str, np.ndarray]:
            # copies: the C buffer is reused by the next step
            return {
                "occ": np.array(obs["occ"], dtype=np.uint64),
                "proprio": np.array(obs["proprio"], dtype=np.float32),
                "telemetry": np.array(obs["telemetry"], dtype=np.float32),
            }

        def reset(self, *, seed=None, options=None):
            super().reset(seed=seed)
            s = int(seed) if seed is not None else int(
                self.np_random.integers(0, 2 ** 31 - 1))
            obs = self.world.reset(s, obs_flags=self.obs_flags)
            self._last = obs
            return self._pack(obs), {"state_hash": int(obs["state_hash"]),
                                     "tick": int(obs["tick"])}

        def step(self, action):
            a = np.asarray(action, dtype=np.float32)
            tool_op = int(a[9]) if a.shape[0] > 9 else self.tool_op
            signal = int(a[10]) if a.shape[0] > 10 else self.signal_out
            obs = self.world.step(a[:9], tool_op=tool_op, signal_out=signal,
                                  frame_skip=self.frame_skip,
                                  obs_flags=self.obs_flags)
            self._last = obs
            dr = int(obs["done_reason"])
            return (self._pack(obs), float(obs["reward"]),
                    dr == 1, dr == 3,
                    {"done_reason": dr, "state_hash": int(obs["state_hash"]),
                     "tick": int(obs["tick"])})

        def render(self):
            if self.render_mode != "rgb_array":
                raise NotImplementedError(
                    "GymNexusEnv only supports render_mode='rgb_array' "
                    "(top-down occupancy projection); use export_glb for 3D")
            if self._last is None:
                return np.zeros((64, 64, 3), dtype=np.uint8)
            cube = occ_to_cube(np.asarray(self._last["occ"]))     # [x,y,z]
            top = cube.any(axis=1)                                # [x,z]
            img = np.zeros((16, 16, 3), dtype=np.uint8)
            img[top] = (40, 180, 210)
            img[8, 8] = (235, 80, 60)                             # agent cell
            return np.kron(img.transpose(1, 0, 2), np.ones((4, 4, 1), np.uint8))

        def close(self):
            self.world.close()
            super().close()
else:  # pragma: no cover
    GymNexusEnv = None  # type: ignore


__all__ = [
    "NexusWorld", "NexusEnv", "NexusBatchEnv", "NexusObs", "NexusAction",
    "NexusGoalDesc", "NexusGoalTerm", "NexusVerifyReport", "VerifyReport",
    "NexusError", "make_action", "make_goal", "obs_to_dict", "occ_to_cube",
    "NW_OBS_FLAG_OCC_ONLY", "NW_OBS_FLAG_FULL_RAY", "NW_OBS_FLAG_RECORD",
    "TOOL_NONE", "TOOL_GRAB_DROP", "TOOL_SPAWN_BLOCK", "TOOL_SCULPT_VOXEL",
    "TOOL_WELD_MERGE", "TOOL_WIRE_SIGNAL", "TOOL_REPAIR_STRESS", "TOOL_ROTATE",
    "NexusShmSnapshot", "read_shm_snapshot", "replay_verify", "GymNexusEnv",
]
