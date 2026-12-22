"""
netron_bridge.py -- blueprint_gate counterexamples -> Netron-AGI / Z3.

nexus_world_verify_blueprint() (C) returns a deterministic counterexample:
violation bitmask + offending entity + witness state hash + measured
peak stress / CoM margin. This module turns that report into a
JSON-serialisable constraint set a Netron-AGI verification ladder
(V0..V6 style) can consume, and -- when `z3` is installed -- checks the
numeric invariants symbolically as well:

    peak_stress_ratio <= 1.0
    min_com_margin    >= 0.0
    egress_reachable  == True
    plan_energy       <= 100.0   (NW_VERIFY_ENERGY_BUDGET)

If z3 is absent the same constraints are evaluated with plain Python
comparisons (identical semantics for these linear invariants), so the
bridge is fully usable without z3.
"""
from __future__ import annotations

from dataclasses import dataclass, field
from typing import Dict, List, Optional, Sequence

from nexus_env import (
    TOOL_BLAST, TOOL_COLLECT, TOOL_GRAB_DROP, TOOL_IGNITE,
    TOOL_PLACE_INVENTORY, TOOL_REPAIR_STRESS, TOOL_ROPE, TOOL_ROTATE,
    TOOL_SCULPT_VOXEL, TOOL_SPAWN_BLOCK, TOOL_SPAWN_CREATURE,
    TOOL_WELD_MERGE, TOOL_WIRE_SIGNAL,
    NexusWorld, VerifyReport,
)

TOOL_ENERGY = {
    TOOL_GRAB_DROP: 0.0,
    TOOL_SPAWN_BLOCK: 3.0,
    TOOL_SCULPT_VOXEL: 1.0,
    TOOL_WELD_MERGE: 2.0,
    TOOL_WIRE_SIGNAL: 1.0,
    TOOL_REPAIR_STRESS: 1.0,
    TOOL_ROTATE: 1.0,
    TOOL_BLAST: 4.0,  # default radius 2 m x 2 energy/m (C-side exact charge)
    TOOL_ROPE: 1.0,
    TOOL_COLLECT: 0.5,
    TOOL_PLACE_INVENTORY: 1.0,
    TOOL_SPAWN_CREATURE: 5.0,
    TOOL_IGNITE: 1.0,
}
ENERGY_BUDGET = 100.0


@dataclass
class BlueprintConstraints:
    peak_stress_ratio: float
    min_com_margin: float
    egress_reachable: bool
    plan_energy: float
    witness_state_hash: int
    offending_entity_id: int
    violations: List[str] = field(default_factory=list)

    def to_dict(self) -> dict:
        return {
            "constraints": {
                "peak_stress_ratio<=": 1.0,
                "min_com_margin>=": 0.0,
                "egress_reachable==": True,
                "plan_energy<=": ENERGY_BUDGET,
            },
            "measured": {
                "peak_stress_ratio": self.peak_stress_ratio,
                "min_com_margin": self.min_com_margin,
                "egress_reachable": self.egress_reachable,
                "plan_energy": self.plan_energy,
            },
            "witness_state_hash": self.witness_state_hash,
            "offending_entity_id": self.offending_entity_id,
            "violations": self.violations,
            "satisfied": self.check()["satisfied"],
        }

    def check(self) -> Dict:
        """Evaluate invariants (z3 if available, else plain comparisons)."""
        try:
            import z3  # type: ignore
        except Exception:
            ok = (self.peak_stress_ratio <= 1.0
                  and self.min_com_margin >= 0.0
                  and self.egress_reachable
                  and self.plan_energy <= ENERGY_BUDGET)
            return {"satisfied": bool(ok), "backend": "python",
                    "counterexample": None if ok else self._cex()}
        ps = z3.Real("peak_stress_ratio")
        cm = z3.Real("min_com_margin")
        en = z3.Real("plan_energy")
        eg = z3.Bool("egress_reachable")
        solver = z3.Solver()
        solver.add(ps <= 1.0, cm >= 0.0, eg == True, en <= ENERGY_BUDGET)  # noqa: E712
        solver.add(ps == float(self.peak_stress_ratio))
        solver.add(cm == float(self.min_com_margin))
        solver.add(eg == bool(self.egress_reachable))
        solver.add(en == float(self.plan_energy))
        res = solver.check()
        ok = res == z3.sat
        return {"satisfied": bool(ok), "backend": "z3",
                "counterexample": None if ok else self._cex()}

    def _cex(self) -> dict:
        # Deterministic counterexample payload for a CEGIS repair loop:
        # Nexus can replan inside a Dream Fork against exactly these numbers.
        broken = []
        if self.peak_stress_ratio > 1.0:
            broken.append("OVER_STRESS")
        if self.min_com_margin < 0.0:
            broken.append("COM_UNSTABLE")
        if not self.egress_reachable:
            broken.append("EGRESS_BLOCKED")
        if self.plan_energy > ENERGY_BUDGET:
            broken.append("ENERGY_OVER")
        return {
            "witness_state_hash": self.witness_state_hash,
            "offending_entity_id": self.offending_entity_id,
            "broken_invariants": broken,
            "hint": ("repair inside a Dream Fork: reduce stack load / widen "
                     "support, keep an egress path, then re-verify"),
        }


def plan_energy(plan: Sequence) -> float:
    total = 0.0
    for p in plan:
        op = p.tool_op if hasattr(p, "tool_op") else (
            p.get("tool_op", 0) if isinstance(p, dict) else 0)
        total += TOOL_ENERGY.get(int(op), 0.0)
    return total


class BlueprintGate:
    """Wraps NexusWorld.verify_blueprint with Netron-ready output."""

    def __init__(self, world: NexusWorld):
        self.world = world

    def verify(self, plan: Sequence) -> Dict:
        report: VerifyReport = self.world.verify_blueprint(plan)
        egress_ok = "EGRESS_BLOCKED" not in report.violations
        constraints = BlueprintConstraints(
            peak_stress_ratio=report.peak_stress_ratio,
            min_com_margin=report.min_com_margin,
            egress_reachable=egress_ok,
            plan_energy=plan_energy(plan),
            witness_state_hash=report.witness_state_hash,
            offending_entity_id=report.offending_entity_id,
            violations=report.violations,
        )
        out = constraints.to_dict()
        out["passed"] = report.passed
        out["report"] = report.to_dict()
        return out

    def repair_hint(self, verification: Dict) -> Optional[Dict]:
        """Counterexample for CEGIS-style repair, or None if the plan passes
        both the C gate and the symbolic check."""
        if verification.get("passed") and verification.get("constraints"):
            measured = verification["measured"]
            if (measured["peak_stress_ratio"] <= 1.0
                    and measured["egress_reachable"]
                    and measured["plan_energy"] <= ENERGY_BUDGET):
                return None
        return BlueprintConstraints(
            peak_stress_ratio=verification["measured"]["peak_stress_ratio"],
            min_com_margin=verification["measured"]["min_com_margin"],
            egress_reachable=verification["measured"]["egress_reachable"],
            plan_energy=verification["measured"]["plan_energy"],
            witness_state_hash=verification["witness_state_hash"],
            offending_entity_id=verification["offending_entity_id"],
            violations=verification.get("violations", []),
        ).check()["counterexample"]


__all__ = ["BlueprintGate", "BlueprintConstraints", "plan_energy", "ENERGY_BUDGET"]
