"""gym_random.py -- Gymnasium API smoke: random rollouts + render sample.

Requires: pip install gymnasium numpy, and the built C library.
    python3 examples/gym_random.py
Then use GymNexusEnv with any Gymnasium-compatible RL stack
(Stable-Baselines3 PPO etc.) -- action is Box(11), obs is Dict.
"""
import os
import sys

sys.path.insert(0, os.path.join(os.path.dirname(__file__), "..", "python"))

import numpy as np

from nexus_env import GymNexusEnv


def main():
    env = GymNexusEnv(seed=123, render_mode="rgb_array")
    obs, info = env.reset(seed=123)
    print("reset:", {k: v.shape for k, v in obs.items()}, info)
    total = 0.0
    for t in range(200):
        action = env.action_space.sample()
        action[9] = 0.0  # tool_op encoded as float in slots 9/10 if wanted
        obs, reward, terminated, truncated, info = env.step(action)
        total += reward
        if terminated or truncated:
            print(f"episode ended at {t}: done_reason={info['done_reason']}")
            obs, info = env.reset(seed=999 + t)
    img = env.render()
    print(f"200 random steps done, total reward {total:.3f}, "
          f"render {img.shape} {img.dtype}, hash {info['state_hash']:016x}")
    env.close()


if __name__ == "__main__":
    main()
