#!/usr/bin/env python3
"""Publish nexus_world SHM snapshots for the Win32 viewer soak test.

Steps a world with FULL_RAY observations and publishes every tick to
the "nexus_world_snap" segment via NexusWorld.publish_shm(), so the
read-only viewer (viewer/win32_gl_viewer.c) has a live Trunk to attach
to. Runs for --seconds, then exits 0 after printing a PUBLISHER_DONE
line with the tick count (the validation script checks the Trunk kept
stepping while the viewer was attached).

Usage: python scripts/shm_publisher.py [--seconds 75] [--seed 7]
"""
import argparse
import os
import sys
import time

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "python"))

from nexus_env import NW_OBS_FLAG_FULL_RAY, NexusWorld  # noqa: E402


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--seconds", type=float, default=75.0)
    ap.add_argument("--seed", type=int, default=7)
    args = ap.parse_args()
    ticks = 0
    t_end = time.time() + args.seconds
    with NexusWorld(seed=args.seed) as w:
        w.reset(args.seed, obs_flags=NW_OBS_FLAG_FULL_RAY)
        w.publish_shm()
        while time.time() < t_end:
            w.step([0.3, 0.0, 0.0, 0.05, 0.0, 0.0, 0.0, 0.0, 0.0],
                   obs_flags=NW_OBS_FLAG_FULL_RAY)
            w.publish_shm()
            ticks += 1
            if ticks % 120 == 0:
                print(f"publisher tick={ticks}", flush=True)
            time.sleep(0.001)
    print(f"PUBLISHER_DONE ticks={ticks}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
