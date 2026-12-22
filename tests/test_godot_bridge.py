"""Tests for python/godot_bridge.py (the Godot UI's engine side).

    python3 tests/test_godot_bridge.py

Covers command dispatch (status/act/prototypes/weather/gravity) and a
real localhost socket round-trip. Exits non-zero on any failure.
"""
import json
import os
import socket
import sys
import tempfile
import threading

sys.path.insert(0, os.path.join(os.path.dirname(__file__), "..", "python"))

import nexus_env as ne  # noqa: E402
from godot_bridge import Bridge, BridgeServer, _Handler  # noqa: E402

FAILS = []


def check(cond, msg):
    print(("ok   " if cond else "FAIL ") + msg)
    if not cond:
        FAILS.append(msg)


def main():
    with tempfile.TemporaryDirectory() as td:
        b = Bridge(seed=7, godot_dir=td)
        try:
            st = b.handle({"id": 1, "cmd": "status"})
            check(st["ok"] and st["tick"] == 0 and len(st["occ_bits"]) == 4096,
                  "bridge status at tick 0 with occ bits")
            check(os.path.exists(b.glb_path), "bridge exports world.glb on reset")

            rev0 = st["revision"]
            r = b.handle({"id": 2, "cmd": "act", "tool_op": ne.TOOL_SPAWN_BLOCK,
                          "tool_param": [0, 0, 0, ne.MAT_METAL]})
            check(r["ok"] and r["tick"] == 1 and r["revision"] == rev0 + 1,
                  "act spawn block steps once and bumps revision")

            r = b.handle({"cmd": "set_weather", "weather": ne.WEATHER_RAIN,
                          "intensity": 0.5})
            check(r["weather"] == ne.WEATHER_RAIN and r["weather_intensity"] == 0.5,
                  "set_weather tracked in status")

            r = b.handle({"cmd": "set_gravity", "gravity": 2.0})
            check(r["gravity"] == 2.0, "set_gravity tracked in status")

            t0 = r["tick"]
            r = b.handle({"cmd": "apply_prototype", "name": "shelter"})
            check(r["ok"] and r["cells"] == 16 and r["tick"] > t0,
                  "apply_prototype shelter stamps 16 cells")

            r = b.handle({"cmd": "act", "tool_op": ne.TOOL_SCULPT_VOXEL,
                          "tool_param": [1, 0, 0, ne.MAT_STONE]})
            r = b.handle({"cmd": "save_prototype", "name": "myhome"})
            check(r["cells"] >= 1, "save_prototype captures nearby voxels")
            r = b.handle({"cmd": "list_prototypes"})
            check("myhome" in r["user"] and "shelter" in r["builtins"],
                  "list_prototypes shows builtin + user prototypes")
            with open(os.path.join(td, "prototypes", "myhome.json")) as f:
                saved = json.load(f)
            check([1, 0, 0, ne.MAT_STONE] in saved["cells"],
                  "saved prototype contains the sculpted stone cell")

            r = b.handle({"cmd": "bogus"})
            check(not r["ok"] and "error" in r, "unknown command returns error dict")

            # AI blueprint channel: push -> poll (drains) -> result -> status
            r = b.handle({"cmd": "ai_push",
                          "blueprint": {"op": "assemble", "name": "Drone"}})
            check(r["ok"] and r["queued"] == 1 and r["ai_queued"] == 1,
                  "ai_push queues a blueprint")
            r = b.handle({"cmd": "poll_ai"})
            check(len(r["queue"]) == 1 and r["queue"][0]["name"] == "Drone"
                  and r["ai_queued"] == 0, "poll_ai drains the queue")
            r = b.handle({"cmd": "poll_ai"})
            check(r["queue"] == [], "poll_ai empty after drain")
            r = b.handle({"cmd": "ai_push", "blueprint": 42})
            check(not r["ok"], "ai_push rejects a non-object blueprint")
            r = b.handle({"cmd": "ai_result", "ok": True,
                          "message": "built Drone", "objects": ["obj_1"]})
            check(r["ai_result"]["message"] == "built Drone",
                  "ai_result stored and echoed in status")
        finally:
            b.close()

        # socket round-trip on an ephemeral port
        srv = BridgeServer(("127.0.0.1", 0), _Handler)
        srv.bridge = Bridge(seed=3, godot_dir=td)  # type: ignore[attr-defined]
        port = srv.server_address[1]
        th = threading.Thread(target=srv.serve_forever, daemon=True)
        th.start()
        try:
            with socket.create_connection(("127.0.0.1", port), timeout=10) as s:
                f = s.makefile("rwb")
                f.write(b'{"id": 9, "cmd": "ping"}\n')
                f.flush()
                resp = json.loads(f.readline())
                check(resp["ok"] and resp["id"] == 9 and resp["cmd"] == "ping",
                      "socket ping round-trip")
                f.write(b'{"id": 10, "cmd": "act", "tool_op": 12, "tool_param": [0, 0, -6, 0]}\n')
                f.flush()
                resp = json.loads(f.readline())
                check(resp["ok"] and resp["proprio"][39] >= 1.0,
                      "socket spawn creature reflected in proprio[39]")
                f.close()
        finally:
            srv.shutdown()
            srv.server_close()
            srv.bridge.close()  # type: ignore[attr-defined]

    print()
    if FAILS:
        print("%d FAILURES" % len(FAILS))
        return 1
    print("all godot bridge checks passed")
    return 0


if __name__ == "__main__":
    sys.exit(main())
