# Copyright 2026 OhhO Robotics
# SPDX-License-Identifier: Apache-2.0
"""Train or check the arm pick. Run from the repository root:

    export PYTHONPATH=omnibot-ai-engines:omnibot-ai-ros2/omnibot_rl
    python -m rl_engine.mujoco_arm.train --out runs/arm_ppo
    python -m rl_engine.mujoco_arm.train --out runs/arm_ppo --check 1000
"""

from __future__ import annotations

import argparse

import numpy as np

from rl_engine.mujoco_arm.env import PickEnv


def check(folder, episodes, seed=10_000, randomize=True) -> dict:
    """Success rate of the exported policy on fresh random scenes."""
    import onnxruntime

    session = onnxruntime.InferenceSession(f"{folder}/policy.onnx", providers=["CPUExecutionProvider"])
    env = PickEnv(episodes, seed=seed, randomize=randomize)
    view = env.observe()
    result = np.zeros(episodes, dtype=int)  # 0 running, 1 picked, 2 failed
    lifted = np.zeros(episodes, dtype=bool)
    for _ in range(env.limit):
        view, _, ended, late, info = env.step(session.run(None, {"obs": view})[0])
        first = (result == 0) & (ended | late)
        lifted |= first & info["lifted"]
        result[first] = np.where(info["success"][first], 1, 2)
        if (result > 0).all():
            break
    return {"episodes": episodes, "picked": int((result == 1).sum()), "lifted": int(lifted.sum())}


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--out", required=True)
    parser.add_argument("--updates", type=int, default=1500)
    parser.add_argument("--copies", type=int, default=2048)
    parser.add_argument("--seed", type=int, default=0)
    parser.add_argument("--check", type=int, default=0, help="Score this many scenes, do not train.")
    options = parser.parse_args()
    if options.check:
        print(check(options.out, options.check))
        return
    from rl_engine.mujoco_arm import ppo

    ppo.train(
        PickEnv(options.copies, seed=options.seed),
        options.out,
        options.updates,
        seed=options.seed,
        log=lambda line: print(line, flush=True),
    )


if __name__ == "__main__":
    main()
