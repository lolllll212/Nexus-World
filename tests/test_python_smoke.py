"""Python smoke test for nexus_world bindings.

Run after building the C library:
    make            (or cmake --build build)
    python3 tests/test_python_smoke.py

Exits non-zero on any failure. Requires numpy.
"""
import os
import struct
import sys
import tempfile

sys.path.insert(0, os.path.join(os.path.dirname(__file__), "..", "python"))

import numpy as np
import nexus_env as ne
from nexus_env import NexusWorld, NexusBatchEnv, make_goal, occ_to_cube

FAILS = []


def check(cond, msg):
    print(("ok   " if cond else "FAIL ") + msg)
    if not cond:
        FAILS.append(msg)


def main():
    # occ bit ordering: bit 0 -> cube[0,0,0], bit 1 -> cube[1,0,0]
    words = np.zeros(64, dtype=np.uint64)
    words[0] = 0b11
    cube = occ_to_cube(words)
    check(cube.shape == (16, 16, 16) and cube[0, 0, 0] and cube[1, 0, 0]
          and not cube[2, 0, 0], "occ bit order maps to cube[x,y,z]")

    with NexusWorld(seed=42) as w:
        obs = w.reset(42)
        check(obs["occ"].shape == (64,), "occ words shape")
        check(np.any(obs["occ"] != 0), "occ has ground bits after reset")
        check(obs["depth"][0, 0] == ne.NW_FAR_DEPTH, "occ-only depth sentinel")

        # determinism via hot state: save at t=200, run to 400, reload, replay
        for t in range(200):
            obs = w.step([0.5, 0.0, 0.0, 0.0, 0.0, 0, 0, 0, 0])
        blob = w.hot_state()
        for t in range(200):
            obs = w.step([0.5, 0.0, 0.0, 0.0, 0.0, 0, 0, 0, 0])
        h1 = w.state_hash()
        w.load_hot_state(blob)
        for t in range(200):
            obs = w.step([0.5, 0.0, 0.0, 0.0, 0.0, 0, 0, 0, 0])
        check(w.state_hash() == h1, "python hot-state replay hash equality")

        # fork isolation + sync
        fork = w.fork()
        h_trunk = w.state_hash()
        fork.step(tool_op=ne.TOOL_SCULPT_VOXEL,
                  vec=[0, 0, 0, 0, 0, 1, 0, 0, ne.MAT_METAL])
        check(w.state_hash() == h_trunk, "fork sculpt does not touch trunk (CoW)")
        fork.close()

        # goal
        w.reset(7)
        w.set_goal(make_goal([{
            "op": ne.GOAL_REACH_POS, "weight": 1.0, "threshold": 1.2,
            "target_xyz": (0.0, 1.0, 6.0)}], max_ticks=600))
        done = False
        for _ in range(600):
            o = w.step([1.0, 0, 0, 0, 0, 0, 0, 0, 0])
            if o["done_reason"] == 1:
                done = True
                break
        check(done, "REACH_POS via python completes")

        # blueprint gate: clean passes, sealed agent fails with EGRESS
        w.reset(11)
        rep = w.verify_blueprint([])
        check(rep.passed, f"clean blueprint passes gate ({rep.violations})")
        plan = []
        for off in [(1,0,0),(-1,0,0),(0,0,1),(0,0,-1),
                    (1,1,0),(-1,1,0),(0,1,1),(0,1,-1),(0,2,0)]:
            plan.append(ne.make_action(
                tool_op=ne.TOOL_SCULPT_VOXEL,
                tool_param=(off[0], off[1], off[2], float(ne.MAT_STONE))))
        rep = w.verify_blueprint(plan)
        check(not rep.passed and "EGRESS_BLOCKED" in rep.violations,
              f"sealed plan fails EGRESS_BLOCKED ({rep.violations})")

        # netron bridge
        from netron_bridge import BlueprintGate
        gate = BlueprintGate(w)
        out = gate.verify([])
        check(out["passed"] and out["satisfied"],
              "netron bridge clean plan satisfies constraints")
        out2 = gate.verify(plan)
        hint = gate.repair_hint(out2)
        check(not out2["passed"] and hint is not None
              and "EGRESS_BLOCKED" in hint["broken_invariants"],
              "netron bridge emits CEGIS counterexample for sealed plan")

        # glb parse
        with tempfile.TemporaryDirectory() as td:
            glb = os.path.join(td, "w.glb")
            w.export_glb(glb)
            data = open(glb, "rb").read()
            magic, ver, total = struct.unpack_from("<4sII", data, 0)
            check(magic == b"glTF" and ver == 2 and total == len(data),
                  "glb header sane")
            jlen, jtype = struct.unpack_from("<I4s", data, 12)
            js = data[20:20 + jlen].decode("utf-8").strip()
            import json
            doc = json.loads(js)
            check(doc["asset"]["version"] == "2.0" and "meshes" in doc,
                  "glb JSON chunk parses with mesh")
            npos = doc["accessors"][0]["count"]
            check(npos < 2000,
                  f"greedy meshing keeps starter glb compact ({npos} verts, naive ~24k)")

            wal = os.path.join(td, "w.wal")
            w.save_wal(wal)
            with NexusWorld(seed=999) as w2:
                w2.load_wal(wal)
                check(w2.state_hash() == w.state_hash(), "WAL round-trip hash")

    # replay audit + SHM publish/read (v2.1)
    with NexusWorld(seed=77, enable_wal=True) as w:
        w.reset(77)
        for t in range(60):
            w.step([0.5, 0, 0, 0.01, 0, 0, 0, 0, 0])
        with tempfile.TemporaryDirectory() as td:
            rp = os.path.join(td, "flight.replay")
            w.export_replay(rp)
            audit = ne.replay_verify(rp)
            check(audit["matches"] and audit["actual_hash"] == w.state_hash(),
                  "replay audit re-simulates to the live hash")
        check(w.publish_shm("nexus_world_pytest"), "shm publish ok")
        snap = ne.read_shm_snapshot("nexus_world_pytest")
        check(snap is not None and snap["tick"] == 60
              and snap["state_hash"] == w.state_hash(),
              "shm snapshot round-trips tick+hash")
        # ROTATE tool constant wired through the bridge energy table
        from netron_bridge import plan_energy
        e = plan_energy([ne.make_action(tool_op=ne.TOOL_ROTATE)])
        check(e == 1.0, "ROTATE tool_op recognised by netron bridge")

    # Rope joint + water flow (v2.3)
    import math as _math
    with NexusWorld(seed=61) as w:
        w.reset(61)
        w.step(tool_op=ne.TOOL_SPAWN_BLOCK,
               vec=[0, 0, 0, 0, 0, 0, 0, 0, ne.MAT_METAL])
        w.step(tool_op=ne.TOOL_ROPE)
        o = None
        for _ in range(90):
            o = w.step([-1.0, 0, 0, 0, 0, 0, 0, 0, 0])
        cube = occ_to_cube(o["occ"])
        az = float(o["proprio"][4])
        lz = int(_math.floor(az + 1.0)) - (int(_math.floor(az)) - 8)
        near = any(cube[8, 8, min(15, max(0, lz + d))] for d in (-1, 0, 1))
        check(near, "python rope drags block along behind walking agent")
    with NexusWorld(seed=62) as w:
        w.reset(62)
        for off in [(1, 0, 3), (-1, 0, 3), (0, 0, 2), (0, 0, 4)]:
            w.step(tool_op=ne.TOOL_SCULPT_VOXEL,
                   vec=[0, 0, 0, 0, 0, off[0], off[1], off[2], ne.MAT_STONE])
        w.step(tool_op=ne.TOOL_SCULPT_VOXEL,
               vec=[0, 0, 0, 0, 0, 0, 3, 3, ne.MAT_WATER])
        o = None
        for _ in range(12):
            o = w.step([0, 0, 0, 0, 0, 0, 0, 0, 0])
        cube = occ_to_cube(o["occ"])
        check(not cube[8, 11, 11] and cube[8, 8, 11],
              "python water falls into basin and pools")

    # Environment systems (v2.4): terrain gen, wind, day/night drain
    th = {}
    for tag, tseed in (("a", 1234), ("b", 1234), ("c", 999)):
        with NexusWorld(seed=71) as w:
            w.reset(71)
            w.gen_terrain(tseed, 4)
            o = w.step([0, 0, 0, 0, 0, 0, 0, 0, 0])
            # snapshot values now: obs dict views are overwritten by step()
            th[tag] = (w.state_hash(), occ_to_cube(o["occ"]).copy())
    cube = th["a"][1]
    tall = any(cube[wx + 8, wy + 8, wz + 8]
               for wx in range(-8, 8) for wz in range(-8, 8)
               if wx * wx + wz * wz >= 36
               for wy in range(2, 6))
    check(tall, "python terrain far columns rise above y=1")
    check(th["a"][0] == th["b"][0], "python terrain same seed -> same hash")
    check(th["a"][0] != th["c"][0], "python terrain different seed -> different hash")

    with NexusWorld(seed=72) as w:
        w.reset(72)
        w.step(tool_op=ne.TOOL_SPAWN_BLOCK,
               vec=[0, 0, 0, 0, 0, -6, 0, -8, ne.MAT_WOOD])
        for _ in range(60):
            w.step([0, 0, 0, 0, 0, 0, 0, 0, 0])
        w.set_wind(30.0, 0.0, 0.0)
        o = None
        for _ in range(240):
            o = w.step([0, 0, 0, 0, 0, 0, 0, 0, 0])
        cube = occ_to_cube(o["occ"]).copy()
        row = [lx for lx in range(16) if cube[lx, 8, 2]]  # world y=0, z=-6
        check(bool(row) and max(row) - 8 >= -3,
              "python storm wind blows loose block +X")

    with NexusWorld(seed=73) as w:
        w.reset(73)
        w.set_time(0.75)
        o = w.step([0, 0, 0, 0, 0, 0, 0, 0, 0])
        sun = float(o["proprio"][24])
        d0 = float(o["proprio"][23])
        check(sun < -0.9, "python midnight sun channel ~ -1")
        for _ in range(100):
            o = w.step([0, 0, 0, 0, 0, 0, 0, 0, 0])
        check(float(o["proprio"][23]) - d0 >= 3.0,
              "python unsheltered midnight drains agent")

    # v3.0 systems: inventory, fire, weather, creatures, structures
    with NexusWorld(seed=81) as w:
        w.reset(81)
        w.step(tool_op=ne.TOOL_SCULPT_VOXEL,
               vec=[0, 0, 0, 0, 0, 1, 0, 0, ne.MAT_STONE])
        o = w.step(tool_op=ne.TOOL_COLLECT,
                   vec=[0, 0, 0, 0, 0, 1, 0, 0, 0])
        inv_stone = float(o["proprio"][25])
        cube = occ_to_cube(o["occ"]).copy()
        check(inv_stone == 1.0 and not cube[9, 8, 8],
              "python COLLECT harvests into inventory")
        o = w.step(tool_op=ne.TOOL_PLACE_INVENTORY,
                   vec=[0, 0, 0, 0, 0, 1, 0, 0, ne.MAT_STONE])
        cube = occ_to_cube(o["occ"]).copy()
        check(float(o["proprio"][25]) == 0.0 and cube[9, 8, 8],
              "python PLACE_INVENTORY consumes stock")

    with NexusWorld(seed=82) as w:
        w.reset(82)
        w.step(tool_op=ne.TOOL_SCULPT_VOXEL,
               vec=[0, 0, 0, 0, 0, -2, 0, -2, ne.MAT_WOOD])
        w.step(tool_op=ne.TOOL_SCULPT_VOXEL,
               vec=[0, 0, 0, 0, 0, -2, 1, -2, ne.MAT_LEAF])
        w.step(tool_op=ne.TOOL_IGNITE,
               vec=[0, 0, 0, 0, 0, -2, 0, -2, 0])
        o = None
        for _ in range(90):
            o = w.step([0, 0, 0, 0, 0, 0, 0, 0, 0])
        cube = occ_to_cube(o["occ"]).copy()
        check(not cube[6, 9, 6] and cube[6, 8, 6],
              "python fire spreads wood->leaf, leaf burns out")

    with NexusWorld(seed=83) as w:
        w.reset(83)
        w.set_weather(ne.WEATHER_RAIN, 1.0)
        o = None
        for _ in range(120):
            o = w.step([0, 0, 0, 0, 0, 0, 0, 0, 0])
        cube = occ_to_cube(o["occ"]).copy()
        pooled = int(cube[10:16, 8, 0:4].sum())
        check(pooled > 0 and float(o["proprio"][37]) == ne.WEATHER_RAIN,
              "python rain falls, pools, and reports in proprio")

    with NexusWorld(seed=85) as w:
        w.reset(85)
        starter = {(0, 2), (1, 2), (0, 3), (-3, 3), (4, 2), (4, 3), (-6, -2)}

        def creature_centroid(occ):
            c = occ_to_cube(occ).copy()
            pts = [(x - 8, z - 8) for x in range(16) for z in range(16)
                   if c[x, 8, z] and (x - 8, z - 8) not in starter]
            if not pts:
                return None
            return (sum(p[0] for p in pts) / len(pts),
                    sum(p[1] for p in pts) / len(pts))

        o = w.step(tool_op=ne.TOOL_SPAWN_CREATURE,
                   vec=[0, 0, 0, 0, 0, -2, 0, -8, 0])
        c0 = creature_centroid(o["occ"])
        ncr = float(o["proprio"][39])
        for _ in range(120):
            o = w.step([0, 0, 0, 0, 0, 0, 0, 0, 0])
        c1 = creature_centroid(o["occ"])
        check(ncr == 1.0 and c0 is not None and c1 is not None and c0 != c1,
              "python creature spawns and wanders")

    sh = {}
    for tag, sseed in (("terr", None), ("s_a", 777), ("s_b", 777), ("s_c", 778)):
        with NexusWorld(seed=86) as w:
            w.reset(86)
            w.gen_terrain(555, 3)
            if sseed is not None:
                w.gen_structures(sseed)
            w.step([0, 0, 0, 0, 0, 0, 0, 0, 0])
            sh[tag] = w.state_hash()
    check(sh["s_a"] != sh["terr"] and sh["s_a"] == sh["s_b"]
          and sh["s_a"] != sh["s_c"],
          "python structures deterministic per seed")

    # v3.1 tuning + diagnostics: gravity, substeps, perf counters
    tops = {}
    for tag, grav in (("moon", 1.0), ("earth", 9.81)):
        with NexusWorld(seed=87) as w:
            w.reset(87)
            w.set_gravity(grav)
            w.step(tool_op=ne.TOOL_SPAWN_BLOCK,
                   vec=[0, 0, 0, 0, 0, -6, 5, -6, ne.MAT_WOOD])
            o = None
            for _ in range(30):
                o = w.step([0, 0, 0, 0, 0, 0, 0, 0, 0])
            cube = occ_to_cube(o["occ"]).copy()
            col = [y for y in range(16) if cube[2, y, 4]]  # world (-6, y, -4)
            tops[tag] = max(col) if col else -1
    check(tops["moon"] > tops["earth"],
          "python low gravity keeps dropped block higher")
    with NexusWorld(seed=89) as w:
        w.reset(89)
        w.set_substeps(2)
        try:
            w.set_substeps(99)
            rejected = False
        except ne.NexusError:
            rejected = True
        check(rejected, "python set_substeps rejects out-of-range")
        before = w.perf_stats()
        for _ in range(10):
            w.step([0, 0, 0, 0, 0, 0, 0, 0, 0])
        after = w.perf_stats()
        check(after["substeps"] - before["substeps"] == 20
              and after["chunk_lookups"] > before["chunk_lookups"],
              "python perf_stats counters advance (20 substeps / 10 ticks)")

    # Godot bridge dispatch (transport-agnostic core of the Godot UI)
    import tempfile as _tf
    from godot_bridge import Bridge as _GodotBridge
    with _tf.TemporaryDirectory() as _td:
        _b = _GodotBridge(seed=11, godot_dir=_td)
        try:
            _st = _b.handle({"cmd": "status"})
            check(_st["ok"] and len(_st["occ_bits"]) == 4096,
                  "godot bridge status carries occ bitstring")
            _r = _b.handle({"cmd": "apply_prototype", "name": "tower"})
            check(_r["ok"] and _r["cells"] == 6,
                  "godot bridge apply_prototype stamps tower")
            _r = _b.handle({"cmd": "save_prototype", "name": "smoke_home"})
            _r = _b.handle({"cmd": "list_prototypes"})
            check("smoke_home" in _r["user"],
                  "godot bridge save/list user prototype")
        finally:
            _b.close()

    # Gymnasium wrapper (only when gymnasium is installed)
    try:
        import gymnasium as gym  # noqa: F401
        from nexus_env import GymNexusEnv
        genv = GymNexusEnv(seed=5, render_mode="rgb_array")
        o, info = genv.reset(seed=5)
        check(genv.observation_space.contains(o), "gymnasium obs in observation_space")
        o2, r, term, trunc, info2 = genv.step(np.zeros(11, dtype=np.float32))
        check(o2["occ"].shape == (64,) and isinstance(r, float),
              "gymnasium step returns 5-tuple")
        img = genv.render()
        check(img.shape == (64, 64, 3) and img.dtype == np.uint8,
              "gymnasium rgb_array render")
        genv.close()
        # env_checker smoke (spaces/reset/step contract)
        from gymnasium.utils.env_checker import check_env
        genv2 = GymNexusEnv(seed=6)
        try:
            check_env(genv2, warn=True, skip_render_check=True)
            check(True, "gymnasium check_env passes")
        except AssertionError as e:
            check(False, f"gymnasium check_env passes ({e})")
        genv2.close()
    except ImportError:
        print("     (gymnasium not installed, skipping GymNexusEnv checks)")

    # CLI audit (only when the C CLI was built)
    cli = os.path.join(os.path.dirname(__file__), "..", "build", "nexus_cli")
    if os.path.exists(cli):
        import subprocess
        with NexusWorld(seed=88, enable_wal=True) as w:
            w.reset(88)
            for _ in range(30):
                w.step([0.4, 0, 0, 0, 0, 0, 0, 0, 0])
            with tempfile.TemporaryDirectory() as td:
                rp = os.path.join(td, "cli.replay")
                w.export_replay(rp)
                out = subprocess.run([cli, "audit", rp], capture_output=True, text=True)
                check(out.returncode == 0 and "MATCH" in out.stdout,
                      "nexus_cli audit MATCH exit 0")
                out2 = subprocess.run([cli, "hash", "42", "50"],
                                      capture_output=True, text=True)
                check(out2.returncode == 0 and "hash=" in out2.stdout,
                      "nexus_cli hash runs")

    # batch env: one C call, hashes match singles
    with NexusBatchEnv(4, seed=100) as env:
        env.reset()
        acts = np.zeros((4, 11), dtype=np.float32)
        acts[:, 0] = 0.5
        out = env.step_batch(acts)
        check(out["occ"].shape == (4, 64) and out["proprio"].shape == (4, 48),
              "batch obs shapes")
        batch_hashes = [int(x) for x in out["state_hash"]]
    singles = []
    for i in range(4):
        with NexusWorld(seed=100 + i) as wx:
            wx.reset(100 + i)
            wx.step([0.5, 0, 0, 0, 0, 0, 0, 0, 0])
            singles.append(wx.state_hash())
    check(batch_hashes == singles, "batch hashes match single-stepped worlds")

    # world model (numpy path)
    import world_model as wm
    with NexusWorld(seed=5) as w:
        w.reset(5)
        data = wm.collect_rollouts(w, 300, seed=1)
        check(data["feats"].shape == (300, wm.FEATURE_DIM), "world-model features")
        model = wm.NumpyLatentPredictor()
        mse = model.fit(data["feats"], data["actions"], data["targets"])
        pred = model.predict(data["feats"][:5], data["actions"][:5])
        check(pred.shape == (5, 22) and np.isfinite(mse), "ridge world model fits/predicts")
        s = model.surprise(data["feats"][:3], data["actions"][:3], data["targets"][:3])
        check(np.all(np.isfinite(s)), "surprise hook finite")

        # SurpriseMonitor (v3.3.1): adaptive prediction-error ->
        # dreaming priority queue. Surprise is prediction error ONLY;
        # a state-hash mismatch is a determinism bug and must never
        # enter the dreaming queue (separate alert channel).
        mon = wm.SurpriseMonitor(warmup=40, k=6.0)
        base_t = np.zeros(16)
        calm = np.full(16, 0.001); calm[1] = 0.01
        flagged = None
        for t in range(60):
            flagged = mon.observe(t, predicted_telemetry=base_t,
                                  actual_telemetry=calm)
        check(flagged is None, "surprise monitor silent on calm stream")
        spike = calm.copy(); spike[1] = 3.0  # peak stress-ratio blowout
        ev = mon.observe(999, predicted_telemetry=base_t, actual_telemetry=spike)
        check(ev is not None and ev.tick == 999, "surprise monitor flags stress spike")
        check(len(mon) == 1 and mon.alerts == [],
              "flagged surprise queues, creates no hash alert")
        big = np.full(16, 50.0)
        check(mon.observe(1000, predicted_telemetry=big,
                          actual_telemetry=big.copy()) is None,
              "explained spike (pred==actual) is not surprising")
        polled = mon.drain()
        check(len(polled) == 1 and polled[0].tick == 999 and len(mon) == 0,
              "surprise drain returns the flagged tick")
        check(mon.check_hash(123, 123, 5) is True, "hash equal passes check")
        check(mon.check_hash(123, 124, 6) is False and len(mon.alerts) == 1,
              "hash mismatch -> determinism alert, not a surprise")
        raised = False
        try:
            wm.assert_hash_equal(1, 2, 7, "smoke")
        except AssertionError:
            raised = True
        check(raised, "assert_hash_equal raises on mismatch (strict)")
        mon2 = wm.SurpriseMonitor(warmup=10)
        f0 = data["feats"][0]; a0 = data["actions"][0]
        p0 = model.predict(f0, a0)
        for t in range(20):
            mon2.observe_from_predictor(model, f0, a0, p0, t)
        wild = p0.copy(); wild[7] += 5.0  # target[7] = telemetry[1] peak stress
        check(mon2.observe_from_predictor(model, f0, a0, wild, 555) is not None,
              "predictor-path surprise flags wild stress delta")
        mon3 = wm.SurpriseMonitor(warmup=5, queue_max=8)
        for t in range(30):
            mon3.observe(t, predicted_telemetry=base_t, actual_telemetry=calm)
        for mag in [3.0, 2.0, 4.0, 2.5, 3.5, 2.2, 2.8, 3.2, 2.1, 2.9, 3.1, 2.4]:
            sp = calm.copy(); sp[1] = mag
            mon3.observe(100 + int(mag * 10), predicted_telemetry=base_t,
                         actual_telemetry=sp)
        check(len(mon3) == 8, "surprise queue is bounded (evicts lowest)")
        drained = mon3.drain()
        check(len(drained) == 8 and
              all(drained[i].score >= drained[i + 1].score
                  for i in range(len(drained) - 1)),
              "surprise drain returns events in descending score order")
        check(any(abs(e.features["peak_stress"] - 4.0) < 1e-9 for e in drained),
              "largest spike retained in the bounded queue")
        # warm-up gating: a spike inside warmup never queues
        spk5 = calm.copy(); spk5[1] = 5.0
        monw = wm.SurpriseMonitor(warmup=30)
        gate_ok = True
        for t in range(31):  # samples must EXCEED warmup before flagging
            evw = monw.observe(t, predicted_telemetry=base_t,
                               actual_telemetry=(spk5 if t == 5 else calm))
            if t == 5 and evw is not None:
                gate_ok = False
        check(gate_ok and len(monw) == 0, "warm-up spike never queues")
        check(monw.observe(100, predicted_telemetry=base_t,
                           actual_telemetry=spk5) is not None,
              "same spike flags after warm-up")
        # one spike cannot poison the threshold (winsorized update)
        mont = wm.SurpriseMonitor(warmup=10)
        for t in range(30):
            mont.observe(t, predicted_telemetry=base_t, actual_telemetry=calm)
        thr0 = mont.stats()["score_threshold"]
        mont.observe(500, predicted_telemetry=base_t, actual_telemetry=spk5)
        thr1 = mont.stats()["score_threshold"]
        check(thr1 < thr0 * 2.0 + 1.0, "single spike cannot poison threshold (winsorized)")
        # burst dedup: consecutive same-channel flags fold into one event
        monb = wm.SurpriseMonitor(warmup=10)
        for t in range(25):
            monb.observe(t, predicted_telemetry=base_t, actual_telemetry=calm)
        for t in range(100, 105):
            monb.observe(t, predicted_telemetry=base_t, actual_telemetry=spk5)
        one = monb.drain()
        check(len(one) == 1 and one[0].count == 5 and one[0].end_tick == 104
              and one[0].tick == 100,
              "bursty consecutive flags dedup to one spanned event")
        # regime shift: flags initially, then re-baselines (no freeze)
        monr = wm.SurpriseMonitor(warmup=10)
        for t in range(40):
            monr.observe(t, predicted_telemetry=base_t, actual_telemetry=calm)
        regime = calm.copy(); regime[1] = 0.5  # permanent 50x peak-stress error
        flags = 0; last_flag = -1
        for t in range(100, 400):
            if monr.observe(t, predicted_telemetry=base_t,
                            actual_telemetry=regime) is not None:
                flags += 1; last_flag = t
        check(0 < flags < 200, "regime shift flags initially, then stops")
        check(last_flag < 200, "EMA threshold does not freeze in new regime")
        # streak-triggered hard re-baseline path (short patience):
        monr2 = wm.SurpriseMonitor(warmup=10, regime_patience=8)
        for t in range(40):
            monr2.observe(t, predicted_telemetry=base_t, actual_telemetry=calm)
        flags2 = 0; last2 = -1
        for t in range(100, 220):
            if monr2.observe(t, predicted_telemetry=base_t,
                             actual_telemetry=regime) is not None:
                flags2 += 1; last2 = t
        check(monr2.stats()["regime_resets"] >= 1, "regime re-baseline fired")
        check(0 < flags2 < 120 and last2 < 180,
              "hard re-baseline stops flagging in the new regime")

    # MCP adapter
    from mcp_adapter import NexusMcpAdapter
    with NexusWorld(seed=3) as w:
        ad = NexusMcpAdapter(trunk=w, seed=3)
        st = ad.call_tool("trunk_status")
        check(st["ok"] and "state_hash" in st["result"], "mcp trunk_status")
        dream = ad.call_tool("fork_dream", {"plan": [{"vec": [0.5, 0, 0, 0, 0, 0, 0, 0, 0]}] * 10})
        check(dream["ok"] and dream["result"]["steps"] == 10, "mcp fork_dream runs in fork")
        ver = ad.call_tool("verify_blueprint", {"plan": []})
        check(ver["ok"] and ver["result"]["passed"], "mcp verify_blueprint passes clean")
        wth = ad.call_tool("set_weather", {"weather": ne.WEATHER_RAIN, "intensity": 0.5})
        gen = ad.call_tool("gen_terrain", {"seed": 5, "max_height": 2})
        check(wth["ok"] and gen["ok"], "mcp set_weather + gen_terrain dispatch")
        # surprise hook via adapter (v3.3.1): feed calm ticks through
        # the in-process observe path, then a stress spike; poll the
        # dreaming queue over the MCP-style dispatch.
        sstats = ad.call_tool("surprise_stats")
        check(sstats["ok"] and "queued" in sstats["result"]["stats"],
              "mcp surprise_stats")
        for t in range(220):
            ad.observe_surprise(t, predicted_telemetry=np.zeros(16),
                                actual_telemetry=np.full(16, 0.001))
        sp2 = np.full(16, 0.001); sp2[1] = 2.5
        ad.observe_surprise(777, predicted_telemetry=np.zeros(16),
                            actual_telemetry=sp2)
        poll = ad.call_tool("surprise_poll", {"max_items": 4})
        check(poll["ok"] and len(poll["result"]["events"]) == 1
              and poll["result"]["events"][0]["tick"] == 777,
              "mcp surprise_poll drains dreaming queue")
        st2 = ad.call_tool("trunk_status")
        check(st2["result"]["surprise_pending"] == 0
              and st2["result"]["determinism_alerts"] == 0,
              "mcp status reports surprise queue + alert counts")

    print()
    if FAILS:
        print(f"{len(FAILS)} FAILURES")
        return 1
    print("all python smoke checks passed")
    return 0


if __name__ == "__main__":
    sys.exit(main())
