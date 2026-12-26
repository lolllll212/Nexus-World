"""
mcp_adapter.py -- exposes a live Trunk world to Nexus over MCP-style tools.

Dependency-free core: `NexusMcpAdapter.call_tool(name, arguments)` dispatches
to the C engine (status / fork-dream / verify / step / export). If the
`mcp` package (FastMCP) is installed, `serve()` also registers the same
tools with a real MCP server; the dispatch logic is identical either way.

Tools:
    trunk_status      -> hash, tick, telemetry summary of the Trunk
    fork_dream        -> fork the Trunk, run a plan inside the fork only,
                         optionally commit dirty chunks back (sync)
    verify_blueprint  -> run the Netron gate on a plan (non-mutating)
    step_trunk        -> advance the Trunk one tick
    export_glb        -> write a .glb checkpoint of the Trunk
    set_goal          -> push a composable GoalVM curriculum at runtime
    save_wal/load_wal -> persistence
    surprise_poll     -> drain the prediction-error dreaming queue
    surprise_stats    -> surprise monitor stats + determinism alerts
"""
from __future__ import annotations

import os
from typing import Dict, Optional

from netron_bridge import BlueprintGate
from nexus_env import (
    NW_OBS_FLAG_OCC_ONLY, TOOL_NONE, NexusError, NexusWorld, make_action,
    make_goal, replay_verify,
)
from world_model import SurpriseMonitor

TOOLS = [
    "trunk_status", "fork_dream", "verify_blueprint", "step_trunk",
    "export_glb", "set_goal", "save_wal", "load_wal", "audit_replay",
    "set_weather", "gen_terrain", "gen_structures",
    "surprise_poll", "surprise_stats",
]


def _actions_from_args(args: Dict):
    raw = args.get("plan") or args.get("actions") or []
    acts = []
    for p in raw:
        if isinstance(p, dict):
            acts.append(make_action(
                p.get("vec"), tool_op=p.get("tool_op", TOOL_NONE),
                signal_out=p.get("signal_out", 0),
                tool_param=tuple(p.get("tool_param", (0, 0, 0, 0))),
                move=tuple(p.get("move", (0, 0, 0))),
                look=tuple(p.get("look", (0, 0)))))
        else:
            acts.append(make_action(p))
    return acts


class NexusMcpAdapter:
    def __init__(self, trunk: Optional[NexusWorld] = None, seed: int = 1,
                 **world_kw):
        self.trunk = trunk or NexusWorld(seed, **world_kw)
        self.trunk.reset(seed)
        self._last_obs = None
        # Prediction-error surprise monitor (v3.3.1): Nexus's loop feeds
        # it via observe_surprise(); flagged ticks queue here by score
        # for dreaming. Hash mismatches go to its alert log instead --
        # never into the dreaming queue (determinism bugs != surprises).
        self.surprise = SurpriseMonitor()

    # -- dispatch ---------------------------------------------------------
    def call_tool(self, name: str, arguments: Optional[Dict] = None) -> Dict:
        args = arguments or {}
        handler = {
            "trunk_status": self._status,
            "fork_dream": self._fork_dream,
            "verify_blueprint": self._verify,
            "step_trunk": self._step,
            "export_glb": self._export_glb,
            "set_goal": self._set_goal,
            "save_wal": self._save_wal,
            "load_wal": self._load_wal,
            "audit_replay": self._audit_replay,
            "set_weather": self._set_weather,
            "gen_terrain": self._gen_terrain,
            "gen_structures": self._gen_structures,
            "surprise_poll": self._surprise_poll,
            "surprise_stats": self._surprise_stats,
        }.get(name)
        if handler is None:
            return {"error": f"unknown tool {name!r}", "tools": TOOLS}
        try:
            return {"ok": True, "tool": name, "result": handler(args)}
        except Exception as exc:  # keep the bridge alive for the agent loop
            return {"ok": False, "tool": name, "error": str(exc),
                    "trunk_error": self.trunk.last_error()}

    # -- tools --------------------------------------------------------------
    def _status(self, args: Dict) -> Dict:
        obs = self._last_obs
        out = {
            "state_hash": self.trunk.state_hash(),
            "abi_version": 2,
            "hot_state_bytes": len(self.trunk.hot_state()),
            "surprise_pending": len(self.surprise),
            "determinism_alerts": len(self.surprise.alerts),
        }
        if obs is not None:
            out["tick"] = int(obs["tick"])
            out["telemetry"] = [float(x) for x in obs["telemetry"]]
            out["proprio_head"] = [float(x) for x in obs["proprio"][:8]]
        return out

    def _fork_dream(self, args: Dict) -> Dict:
        plan = _actions_from_args(args)
        commit = bool(args.get("commit", False))
        fork = self.trunk.fork()
        try:
            last = None
            for a in plan:
                last = fork.step(a, obs_flags=NW_OBS_FLAG_OCC_ONLY)
            result = {
                "fork_state_hash": fork.state_hash(),
                "trunk_state_hash": self.trunk.state_hash(),
                "steps": len(plan),
                "committed": False,
            }
            if last is not None:
                result["final_reward"] = float(last["reward"])
                result["telemetry"] = [float(x) for x in last["telemetry"]]
            if commit:
                self.trunk.sync_dirty_chunks_from(fork)
                result["committed"] = True
                result["trunk_state_hash_after_commit"] = self.trunk.state_hash()
            return result
        finally:
            fork.close()

    def _verify(self, args: Dict) -> Dict:
        plan = _actions_from_args(args)
        gate = BlueprintGate(self.trunk)
        return gate.verify(plan)

    def _step(self, args: Dict) -> Dict:
        act = _actions_from_args({"plan": [args.get("action", {})]})[0] \
            if "action" in args or args else make_action()
        self._last_obs = self.trunk.step(
            act, obs_flags=NW_OBS_FLAG_OCC_ONLY)
        o = self._last_obs
        return {
            "tick": int(o["tick"]),
            "reward": float(o["reward"]),
            "done_reason": int(o["done_reason"]),
            "state_hash": int(o["state_hash"]),
            "proprio": [float(x) for x in o["proprio"][:8]],
            "telemetry": [float(x) for x in o["telemetry"]],
        }

    def _export_glb(self, args: Dict) -> Dict:
        path = args.get("path", "nexus_world.glb")
        self.trunk.export_glb(path)
        return {"path": os.path.abspath(path),
                "bytes": os.path.getsize(path)}

    def _set_goal(self, args: Dict) -> Dict:
        goal = make_goal(args.get("terms", []),
                         max_ticks=int(args.get("max_ticks", 0)))
        self.trunk.set_goal(goal)
        return {"term_count": len(args.get("terms", []))}

    def _save_wal(self, args: Dict) -> Dict:
        path = args.get("path", "nexus_trunk.wal")
        self.trunk.save_wal(path)
        return {"path": os.path.abspath(path),
                "state_hash": self.trunk.state_hash()}

    def _load_wal(self, args: Dict) -> Dict:
        self.trunk.load_wal(args["path"])
        return {"state_hash": self.trunk.state_hash()}

    def _audit_replay(self, args: Dict) -> Dict:
        try:
            res = replay_verify(args["path"])
        except NexusError as exc:
            # Integrity failure (bad magic / init-hash mismatch / IO):
            # a determinism-class event. Record an alert; never queue
            # it as a dreaming memory.
            self.surprise.record_alert(
                -1, None, None, f"audit_replay integrity: {exc}")
            return {"matches": False, "integrity_error": str(exc)}
        if not res["matches"]:
            # Mid-replay divergence: engine bug class, alert strictly.
            self.surprise.check_hash(res["expected_hash"],
                                      res["actual_hash"], -1,
                                      context="audit_replay")
        return res

    def _set_weather(self, args: Dict) -> Dict:
        self.trunk.set_weather(int(args.get("weather", 0)),
                               float(args.get("intensity", 1.0)))
        return {"state_hash": self.trunk.state_hash()}

    def _gen_terrain(self, args: Dict) -> Dict:
        self.trunk.gen_terrain(int(args.get("seed", 1)),
                               int(args.get("max_height", 4)))
        return {"state_hash": self.trunk.state_hash()}

    def _gen_structures(self, args: Dict) -> Dict:
        self.trunk.gen_structures(int(args.get("seed", 1)))
        return {"state_hash": self.trunk.state_hash()}

    # -- surprise hook (prediction error -> dreaming queue) ----------------
    def observe_surprise(self, tick, predicted=None, actual=None, **kw):
        """Feed one tick of (predicted, actual) physics deltas into the
        surprise monitor. Called by Nexus's dreaming loop in-process;
        flagged ticks land in the priority queue for surprise_poll."""
        return self.surprise.observe(tick, predicted, actual, **kw)

    def _surprise_poll(self, args: Dict) -> Dict:
        events = self.surprise.drain(args.get("max_items", 16))
        return {
            "events": [
                {"tick": e.tick, "score": e.score,
                 "threshold": e.threshold, "features": e.features,
                 "reason": e.reason} for e in events],
            "stats": self.surprise.stats(),
        }

    def _surprise_stats(self, args: Dict) -> Dict:
        return {"stats": self.surprise.stats(),
                "recent_alerts": self.surprise.alerts[-5:]}

    # -- optional real MCP server -------------------------------------------
    def serve(self, host: str = "127.0.0.1", port: int = 8000):  # pragma: no cover
        try:
            from mcp.server.fastmcp import FastMCP
        except Exception as exc:
            raise RuntimeError(
                "the `mcp` package is not installed; NexusMcpAdapter.call_tool "
                "works standalone, or `pip install mcp` for a transport server"
            ) from exc
        app = FastMCP("nexus-world", host=host, port=port)
        adapter = self

        @app.tool()
        def trunk_status() -> Dict:
            return adapter.call_tool("trunk_status")

        @app.tool()
        def fork_dream(plan: list, commit: bool = False) -> Dict:
            return adapter.call_tool("fork_dream",
                                     {"plan": plan, "commit": commit})

        @app.tool()
        def verify_blueprint(plan: list) -> Dict:
            return adapter.call_tool("verify_blueprint", {"plan": plan})

        @app.tool()
        def step_trunk(action: Optional[dict] = None) -> Dict:
            return adapter.call_tool("step_trunk", {"action": action or {}})

        @app.tool()
        def export_glb(path: str = "nexus_world.glb") -> Dict:
            return adapter.call_tool("export_glb", {"path": path})

        @app.tool()
        def set_goal(terms: list, max_ticks: int = 0) -> Dict:
            return adapter.call_tool("set_goal",
                                     {"terms": terms, "max_ticks": max_ticks})

        @app.tool()
        def surprise_poll(max_items: int = 16) -> Dict:
            return adapter.call_tool("surprise_poll",
                                     {"max_items": max_items})

        @app.tool()
        def surprise_stats() -> Dict:
            return adapter.call_tool("surprise_stats")

        app.run(transport="sse")
        return app


__all__ = ["NexusMcpAdapter", "TOOLS"]
