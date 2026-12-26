"""
godot_bridge.py -- engine side of the Godot UI (godot/ project).

Runs one persistent NexusWorld Trunk and serves newline-delimited JSON
commands over a localhost TCP socket (default 127.0.0.1:31337). The
Godot client (scripts/main.gd) sends commands like:

    {"id": 1, "cmd": "status"}
    {"id": 2, "cmd": "act", "tool_op": 2, "tool_param": [0, 0, 0, 3]}
    {"id": 3, "cmd": "apply_prototype", "name": "shelter"}
    {"id": 4, "cmd": "set_weather", "weather": 1, "intensity": 0.8}

Every response carries the full status snapshot (tick, hash, agent
pose, proprio/telemetry, weather/gravity/substeps, perf, the 16^3 occ
cube as a 4096-char '0'/'1' string, and a world `revision` counter).
Structural commands increment `revision` and re-export world.glb,
which the Godot client hot-reloads into the 3D viewport.

Run:  python3 python/godot_bridge.py [--seed N] [--port 31337]
Then open godot/project.godot in Godot 4.x and press Play.
"""
from __future__ import annotations

import argparse
import ctypes
import json
import math
import os
import re
import socketserver
import sys
import threading

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))

import nexus_env as ne  # noqa: E402
from nexus_env import NexusWorld, make_action  # noqa: E402

REPO_ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))

# Tool ops that change the voxel/entity layout enough to re-export the GLB.
STRUCTURAL_OPS = {2, 3, 7, 8, 10, 11, 12, 13}

# ---------------------------------------------------------------- prototypes
def _ring(cx, cz, dy, mat, cells):
    for dx in (-1, 0, 1):
        for dz in (-1, 0, 1):
            if dx == 0 and dz == 0:
                continue
            cells.append([cx + dx, dy, cz + dz, mat])


def builtin_prototypes():
    """name -> {"cells": [[dx,dy,dz,mat]...], "extra": [action dicts]}.
    Offsets are sculpt-style: from the agent's feet cell."""
    P = {}
    cells = []
    for dy in (0, 1):
        _ring(0, 0, dy, ne.MAT_STONE, cells)
    P["shelter"] = {"cells": cells, "extra": []}

    cells = [[2, dy, 2, ne.MAT_WOOD] for dy in range(5)]
    cells.append([2, 5, 2, ne.MAT_STONE])
    P["tower"] = {"cells": cells, "extra": []}

    cells = []
    for dx in (2, 3, 4):
        for dz in (2, 3, 4):
            cells.append([dx, 0, dz, ne.MAT_WOOD])          # floor
            cells.append([dx, 3, dz, ne.MAT_STONE])         # roof
    for dy in (1, 2):
        for dx in (2, 3, 4):
            cells.append([dx, dy, 2, ne.MAT_WOOD])
            cells.append([dx, dy, 4, ne.MAT_WOOD])
        for dz in (3,):
            cells.append([2, dy, dz, ne.MAT_WOOD])
            cells.append([4, dy, dz, ne.MAT_WOOD])
    P["house"] = {"cells": cells, "extra": []}

    cells = []
    for dx in range(2, 7):
        cells.append([dx, 1, 0, ne.MAT_STONE])              # deck
        if dx in (2, 6):
            cells.append([dx, 0, 0, ne.MAT_STONE])          # supports
    cells.append([2, 0, 0, ne.MAT_STONE])
    P["bridge"] = {"cells": cells, "extra": []}

    cells = [[2, dy, 2, ne.MAT_WOOD] for dy in range(3)]
    for dx, dz in ((2, 2), (1, 2), (3, 2), (2, 1), (2, 3)):
        cells.append([dx, 3, dz, ne.MAT_LEAF])
    for dx, dz in ((1, 2), (3, 2), (2, 1), (2, 3)):
        cells.append([dx, 2, dz, ne.MAT_LEAF])
    cells.append([2, 4, 2, ne.MAT_LEAF])
    P["tree"] = {"cells": cells, "extra": []}

    cells = []
    _ring(2, 2, 0, ne.MAT_WOOD, cells)
    cells.append([2, 0, 2, ne.MAT_WOOD])
    P["campfire"] = {
        "cells": cells,
        "extra": [{"tool_op": ne.TOOL_IGNITE, "tool_param": [2, 0, 2, 0]}],
    }
    return P


# ------------------------------------------------------------------- bridge
class Bridge:
    """One Trunk world + command dispatch. `handle(dict) -> dict` is
    transport-agnostic (unit-testable without sockets)."""

    def __init__(self, seed: int = 42, godot_dir=None, glb_path=None):
        self.godot_dir = godot_dir or os.path.join(REPO_ROOT, "godot")
        self.proto_dir = os.path.join(self.godot_dir, "prototypes")
        os.makedirs(self.proto_dir, exist_ok=True)
        self.glb_path = glb_path or os.path.join(self.godot_dir, "world.glb")
        self.world = NexusWorld(seed=seed)
        self.revision = 0
        self.gravity = 9.81
        self.substeps = 4
        self.weather = 0
        self.weather_intensity = 0.0
        self.wind = [0.0, 0.0, 0.0]
        self.day_frac = 0.3
        self._obs = None
        self._voxel_bound = False
        # AI blueprint channel (v3.3): Nexus pushes assembly blueprints,
        # the Godot UI polls and builds them, then reports results back.
        self.ai_queue = []
        self.last_ai_result = None
        self._reset(int(seed))

    # -- snapshot bookkeeping --------------------------------------------
    def _capture(self, obs):
        words = [int(x) for x in obs["occ"]]
        bits = "".join(
            "1" if (words[i >> 6] >> (i & 63)) & 1 else "0" for i in range(4096)
        )
        self._obs = {
            "tick": int(obs["tick"]),
            "proprio": [float(x) for x in obs["proprio"]],
            "telemetry": [float(x) for x in obs["telemetry"]],
            "occ_bits": bits,
        }

    def _export_glb(self):
        d = os.path.dirname(self.glb_path)
        if d:
            os.makedirs(d, exist_ok=True)
        self.world.export_glb(self.glb_path)

    def _reset(self, seed):
        obs = self.world.reset(seed)
        self._capture(obs)
        self.gravity = 9.81  # reset restores posture defaults (substeps cfg persists)
        self.weather = 0
        self.weather_intensity = 0.0
        self.wind = [0.0, 0.0, 0.0]
        self.day_frac = 0.3
        self.revision += 1
        self._export_glb()

    def _idle_step(self):
        self._capture(self.world.step([0, 0, 0, 0, 0, 0, 0, 0, 0]))

    def _status(self, req_id, cmd, extra=None):
        o = self._obs or {"tick": 0, "proprio": [0.0] * 48,
                          "telemetry": [0.0] * 16, "occ_bits": "0" * 4096}
        pr = o["proprio"]
        out = {
            "id": req_id,
            "cmd": cmd,
            "ok": True,
            "revision": self.revision,
            "glb": self.glb_path,
            "tick": o["tick"],
            "hash": "%016x" % (self.world.state_hash() & 0xFFFFFFFFFFFFFFFF),
            "agent_pos": pr[2:5],
            "yaw": pr[0],
            "pitch": pr[1],
            "proprio": pr,
            "telemetry": o["telemetry"],
            "occ_bits": o["occ_bits"],
            "weather": self.weather,
            "weather_intensity": self.weather_intensity,
            "gravity": self.gravity,
            "wind": self.wind,
            "day_frac": self.day_frac,
            "substeps": self.substeps,
            "perf": self.world.perf_stats(),
            "ai_result": self.last_ai_result,
            "ai_queued": len(self.ai_queue),
        }
        if extra:
            out.update(extra)
        return out

    # -- helpers -----------------------------------------------------------
    def _action_from(self, req):
        if "vec" in req and req["vec"] is not None:
            return make_action(req["vec"], tool_op=int(req.get("tool_op", 0)),
                               signal_out=int(req.get("signal_out", 0)))
        move = list(req.get("move", [0, 0, 0]))[:3] + [0, 0, 0]
        look = list(req.get("look", [0, 0]))[:2] + [0, 0]
        tp = list(req.get("tool_param", [0, 0, 0, 0]))[:4] + [0, 0, 0, 0]
        return make_action(move=move[:3], look=look[:2], tool_param=tp[:4],
                           tool_op=int(req.get("tool_op", 0)),
                           signal_out=int(req.get("signal_out", 0)))

    def _stepped(self, action, structural=False):
        obs = self.world.step(action)
        self._capture(obs)
        if structural:
            self.revision += 1
            self._export_glb()

    def _voxel_get(self, x, y, z):
        # Public accessor (v3.3.1): the internal nw_voxel_get is not
        # exported from the Windows DLL (dllexport discipline), which
        # silently broke save_prototype there.
        lib = ne.lib().lib
        if not self._voxel_bound:
            lib.nexus_world_voxel_get.restype = ctypes.c_int32
            lib.nexus_world_voxel_get.argtypes = [ctypes.c_void_p] + [ctypes.c_int32] * 3
            self._voxel_bound = True
        return int(lib.nexus_world_voxel_get(self.world.handle, int(x), int(y), int(z)))

    def _proto_cells(self, name):
        builtins = builtin_prototypes()
        if name in builtins:
            return builtins[name]["cells"], builtins[name].get("extra", [])
        path = os.path.join(self.proto_dir, name + ".json")
        with open(path, "r", encoding="utf-8") as f:
            data = json.load(f)
        return data["cells"], data.get("extra", [])

    def _user_prototypes(self):
        out = []
        for fn in sorted(os.listdir(self.proto_dir)):
            if fn.endswith(".json"):
                out.append(fn[:-5])
        return out

    @staticmethod
    def _sanitize(name):
        clean = re.sub(r"[^A-Za-z0-9_-]+", "_", str(name)).strip("_")
        if not clean:
            raise ValueError("empty prototype name")
        return clean

    # -- dispatch ----------------------------------------------------------
    def handle(self, req):
        req_id = req.get("id", 0)
        cmd = str(req.get("cmd", "status"))
        try:
            return self._dispatch(req_id, cmd, req)
        except Exception as exc:  # keep the bridge alive for the UI loop
            return {"id": req_id, "cmd": cmd, "ok": False,
                    "error": "%s: %s" % (type(exc).__name__, exc)}

    def _dispatch(self, req_id, cmd, req):
        w = self.world
        if cmd == "ping":
            return self._status(req_id, cmd)
        if cmd == "status":
            return self._status(req_id, cmd)
        if cmd == "reset":
            self._reset(int(req.get("seed", 42)))
            return self._status(req_id, cmd)
        if cmd == "act":
            act = self._action_from(req)
            self._stepped(act, structural=int(req.get("tool_op", 0)) in STRUCTURAL_OPS)
            return self._status(req_id, cmd)
        if cmd == "step":
            n = max(1, min(600, int(req.get("n", 1))))
            act = self._action_from(req)
            structural = int(req.get("tool_op", 0)) in STRUCTURAL_OPS
            for _ in range(n):
                self._stepped(act, structural=False)
            if structural:
                self.revision += 1
                self._export_glb()
            return self._status(req_id, cmd)
        if cmd == "set_weather":
            self.weather = int(req.get("weather", 0))
            self.weather_intensity = float(req.get("intensity", 1.0))
            w.set_weather(self.weather, self.weather_intensity)
            self.weather_intensity = min(1.0, max(0.0, self.weather_intensity))
            return self._status(req_id, cmd)
        if cmd == "set_gravity":
            self.gravity = float(req.get("gravity", 9.81))
            w.set_gravity(self.gravity)
            self.gravity = min(100.0, max(0.0, self.gravity))
            return self._status(req_id, cmd)
        if cmd == "set_wind":
            self.wind = [float(req.get(k, 0.0)) for k in ("x", "y", "z")]
            w.set_wind(*self.wind)
            return self._status(req_id, cmd)
        if cmd == "set_time":
            self.day_frac = float(req.get("frac", 0.3))
            w.set_time(self.day_frac)
            return self._status(req_id, cmd)
        if cmd == "set_substeps":
            self.substeps = int(req.get("substeps", 4))
            w.set_substeps(self.substeps)
            return self._status(req_id, cmd)
        if cmd == "gen_terrain":
            w.gen_terrain(int(req.get("seed", 1)), int(req.get("max_height", 4)))
            self._idle_step()
            self.revision += 1
            self._export_glb()
            return self._status(req_id, cmd)
        if cmd == "gen_structures":
            w.gen_structures(int(req.get("seed", 1)))
            self._idle_step()
            self.revision += 1
            self._export_glb()
            return self._status(req_id, cmd)
        if cmd == "export":
            self.revision += 1
            self._export_glb()
            return self._status(req_id, cmd)
        if cmd == "apply_prototype":
            name = self._sanitize(req.get("name", "shelter"))
            cells, extra = self._proto_cells(name)
            _pr = self._obs["proprio"] if self._obs else [0.0] * 48
            origin = [math.floor(_pr[2]), math.floor(_pr[3] - 0.9),
                      math.floor(_pr[4])]
            for dx, dy, dz, mat in cells:
                self._stepped(make_action(tool_param=[dx, dy, dz, mat],
                                          tool_op=ne.TOOL_SCULPT_VOXEL))
            for ex in extra:
                self._stepped(self._action_from(ex))
            self.revision += 1
            self._export_glb()
            return self._status(req_id, cmd, {"prototype": name,
                                              "cells": len(cells),
                                              "proto_cells": cells,
                                              "proto_origin": origin})
        if cmd == "save_prototype":
            name = self._sanitize(req.get("name", "prototype"))
            pr = self._obs["proprio"]
            fx, fz = math.floor(pr[2]), math.floor(pr[4])
            fy = math.floor(pr[3] - 0.9)
            cells = []
            for dy in range(0, 4):
                for dz in range(-2, 3):
                    for dx in range(-2, 3):
                        mat = self._voxel_get(fx + dx, fy + dy, fz + dz)
                        if mat != 0:
                            cells.append([dx, dy, dz, mat])
            path = os.path.join(self.proto_dir, name + ".json")
            with open(path, "w", encoding="utf-8") as f:
                json.dump({"name": name, "cells": cells}, f)
            return self._status(req_id, cmd, {"prototype": name,
                                              "cells": len(cells),
                                              "proto_cells": cells,
                                              "proto_origin": [fx, fy, fz]})
        if cmd == "delete_prototype":
            name = self._sanitize(req.get("name", ""))
            path = os.path.join(self.proto_dir, name + ".json")
            if os.path.exists(path):
                os.remove(path)
            return self._status(req_id, cmd, {"prototype": name})
        if cmd == "list_prototypes":
            return self._status(req_id, cmd, {
                "builtins": sorted(builtin_prototypes().keys()),
                "user": self._user_prototypes(),
            })
        if cmd == "ai_push":
            # Nexus (or any client) queues an assembly blueprint for the
            # Godot UI to build. Blueprint is either structured JSON
            # ({"op": "assemble", ...}) or {"text": "natural language"}.
            bp = req.get("blueprint")
            if not isinstance(bp, (dict, list)):
                return self._status(req_id, cmd,
                                    {"ok": False,
                                     "error": "blueprint must be an object"})
            self.ai_queue.append(bp)
            return self._status(req_id, cmd, {"queued": len(self.ai_queue)})
        if cmd == "poll_ai":
            queue, self.ai_queue = self.ai_queue, []
            return self._status(req_id, cmd, {"queue": queue})
        if cmd == "ai_result":
            # Godot reports the outcome of a blueprint build; Nexus can
            # read it back from any subsequent status snapshot.
            self.last_ai_result = {
                "ok": bool(req.get("ok", False)),
                "message": str(req.get("message", "")),
                "objects": req.get("objects", []),
            }
            return self._status(req_id, cmd)
        raise ValueError("unknown cmd %r" % (cmd,))

    def close(self):
        self.world.close()


# --------------------------------------------------------------------- server
class _Handler(socketserver.StreamRequestHandler):
    wbufsize = 0

    def handle(self):
        bridge = self.server.bridge  # type: ignore[attr-defined]
        for raw in self.rfile:
            line = raw.strip()
            if not line:
                continue
            try:
                req = json.loads(line.decode("utf-8"))
            except Exception as exc:
                resp = {"id": 0, "cmd": "?", "ok": False,
                        "error": "bad json: %s" % (exc,)}
            else:
                resp = bridge.handle(req)
            self.wfile.write((json.dumps(resp) + "\n").encode("utf-8"))


class BridgeServer(socketserver.ThreadingTCPServer):
    daemon_threads = True
    allow_reuse_address = True


def serve(host="127.0.0.1", port=31337, seed=42, godot_dir=None):
    bridge = Bridge(seed=seed, godot_dir=godot_dir)
    srv = BridgeServer((host, port), _Handler)
    srv.bridge = bridge  # type: ignore[attr-defined]
    print("nexus godot bridge listening on %s:%d (glb: %s)"
          % (host, srv.server_address[1], bridge.glb_path), flush=True)
    try:
        srv.serve_forever()
    except KeyboardInterrupt:
        pass
    finally:
        srv.server_close()
        bridge.close()


def main(argv=None):
    ap = argparse.ArgumentParser(description="Nexus-World Godot bridge")
    ap.add_argument("--host", default="127.0.0.1")
    ap.add_argument("--port", type=int, default=31337)
    ap.add_argument("--seed", type=int, default=42)
    ap.add_argument("--godot-dir", default=None)
    args = ap.parse_args(argv)
    serve(args.host, args.port, args.seed, args.godot_dir)
    return 0


if __name__ == "__main__":
    sys.exit(main())
