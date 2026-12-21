"""quickstart.py -- build the C lib first (make / cmake --build build),
then:  python3 examples/quickstart.py

Shows: batched stepping, a GoalVM curriculum, fork-dreaming, the Netron
blueprint gate, a latent world-model fit, and a .glb export.
"""
import os
import sys

sys.path.insert(0, os.path.join(os.path.dirname(__file__), "..", "python"))

import numpy as np

import nexus_env as ne
from nexus_env import NexusBatchEnv, NexusWorld, make_goal
import world_model as wm
from netron_bridge import BlueprintGate


def main():
    # 1) Batched training worlds: one C call per step for all envs.
    with NexusBatchEnv(8, seed=1000) as env:
        env.reset()
        actions = np.zeros((8, 9), dtype=np.float32)
        actions[:, 0] = 0.6  # walk forward
        for _ in range(120):
            out = env.step_batch(actions)
        print("batch after 120 ticks: rewards", np.round(out["reward"], 2),
              "hash[:2]", [hex(int(h)) for h in out["state_hash"][:2]])

    # 2) Trunk + GoalVM + fork-dream + blueprint gate + world model + glb.
    with NexusWorld(seed=42, enable_wal=True) as trunk:
        trunk.reset(42)
        trunk.set_goal(make_goal([
            {"op": ne.GOAL_REACH_POS, "weight": 1.0, "threshold": 1.2,
             "target_xyz": (0.0, 1.0, 6.0)},
            {"op": ne.GOAL_KEEP_STRESS_BELOW, "weight": 0.5, "threshold": 1.0},
        ], max_ticks=900))

        # Dream: rehearse in a fork; the Trunk is untouched until commit.
        fork = trunk.fork()
        for _ in range(150):
            fork.step([0.8, 0, 0, 0, 0, 0, 0, 0, 0])
        print(f"dream fork hash={fork.state_hash():016x} "
              f"trunk hash={trunk.state_hash():016x} (unchanged)")
        fork.close()

        # Verify a build plan before committing anything live.
        gate = BlueprintGate(trunk)
        # four isolated wood blocks in a row on clear ground (z+3.5 ahead
        # of the starter cluster, no stacked load, no partial supports)
        build_plan = [ne.make_action(
            tool_op=ne.TOOL_SPAWN_BLOCK,
            tool_param=(-2.4 + 1.2 * i, 0, 3.5, float(ne.MAT_WOOD)))
            for i in range(4)]
        verdict = gate.verify(build_plan)
        print(f"blueprint gate: passed={verdict['passed']} "
              f"peak_stress={verdict['measured']['peak_stress_ratio']:.3f} "
              f"satisfied={verdict['satisfied']}")

        # Latent world model on structured telemetry (no pixels).
        data = wm.collect_rollouts(trunk, 400, seed=7)
        model = wm.NumpyLatentPredictor()
        mse = model.fit(data["feats"], data["actions"], data["targets"])
        print(f"ridge world-model fit MSE={mse:.4f} "
              f"(surprise hook ready for dreaming-memory flagging)")

        # Checkpoint the world as glTF.
        out_glb = os.path.join(os.path.dirname(__file__), "nexus_world.glb")
        trunk.export_glb(out_glb)
        print(f"exported {out_glb} ({os.path.getsize(out_glb)} bytes)")


if __name__ == "__main__":
    main()
