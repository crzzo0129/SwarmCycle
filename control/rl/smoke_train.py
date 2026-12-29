"""Run `python -m control.rl.smoke_train` for a disposable SwarmCycle PPO round trip."""
from __future__ import annotations

import os
from pathlib import Path
import subprocess
import sys
from tempfile import TemporaryDirectory

import numpy as np
from stable_baselines3 import PPO
from stable_baselines3.common.vec_env import DummyVecEnv, VecNormalize

from control.rl.swarmcycle_env import SwarmCycleEnv
from simulation.swarmcycle.model import HERE, read_json, sha256


def main():
    with TemporaryDirectory() as tmp:
        # Exercise the real CLI defaults, worker processes, evaluation and file layout.
        subprocess.run(
            [sys.executable, "-m", "control.rl.train_ppo", "--topology", "single",
             "--steps", "64", "--n-envs", "2", "--out-dir", tmp],
            check=True, env=dict(os.environ, OMP_NUM_THREADS="1", MKL_NUM_THREADS="1", CUDA_VISIBLE_DEVICES=""),
        )
        run_dir = Path(tmp) / "swarmcycle" / "single"
        metrics = read_json(run_dir / "eval_metrics.json")
        assert metrics["profile"] == "swarmcycle" and metrics["config"] == "rev_b"
        assert metrics["inertia_sha256"] == sha256(HERE / "inertia_summary.json")
        assert metrics["train_steps"] == 64 and len(metrics["per_command"]) == 6

        # Reload the fast-scene policy and its normalizer on the full scene.
        policy = PPO.load(run_dir / "ppo_policy.zip", device="cpu")
        assert policy.swarmcycle_model == {k: metrics[k] for k in ("profile", "config", "topology", "inertia_sha256")}
        base = DummyVecEnv([lambda: SwarmCycleEnv(fast_xml=False, seed=11)])
        try:
            env = VecNormalize.load(run_dir / "vec_normalize.pkl", base)
            env.training = env.norm_reward = False
            obs = env.reset()
            for _ in range(3):
                action, _ = policy.predict(obs, deterministic=True)
                obs, reward, done, _ = env.step(action)
                assert np.isfinite(obs).all() and np.isfinite(reward).all() and not done.any()
        finally:
            base.close()
    print("SwarmCycle PPO training, evaluation and replay passed.")


if __name__ == "__main__":
    main()
