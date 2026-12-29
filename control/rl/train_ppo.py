"""Train and evaluate energy-aware PPO velocity-tracking policies for SwarmCycle topologies.

Usage:
  python control/rl/train_ppo.py --topology single    --steps 600000 --n-envs 8
  python control/rl/train_ppo.py --topology side_1x2  --steps 600000 --n-envs 8
  python control/rl/train_ppo.py --topology snake_2x1 --steps 700000 --n-envs 8
  python control/rl/train_ppo.py --topology snake_3x1 --steps 800000 --n-envs 8

Current runs go under <out-dir>/swarmcycle/<topology>. Select --profile
legacy or --profile r1b_fit explicitly to reproduce historical experiments.
"""

from __future__ import annotations

import argparse
from contextlib import closing
import json
import math
from pathlib import Path
import time
import numpy as np
import torch
from stable_baselines3 import PPO
from stable_baselines3.common.vec_env import DummyVecEnv, SubprocVecEnv, VecNormalize

import sys

ROOT = Path(__file__).resolve().parents[2]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

from simulation.scripts.compose_mjcf import TOPOLOGIES, build_topology_xml
from simulation.r1b_fit.model import CONFIGS, DEFAULT, allowed
from control.rl.swarmcycle_env import DEFAULT_PROFILE, SwarmCycleEnv


def make_env(topology: str, energy_weight: float, seed: int, rank: int, *, profile=DEFAULT_PROFILE, config=DEFAULT):
    def _init():
        return SwarmCycleEnv(
            topology=topology, profile=profile, config=config,
            fast_xml=True,
            energy_weight=energy_weight,
            episode_seconds=12.0,
            seed=seed + rank * 101,
        )
    return _init


def evaluate_policy(model: PPO, vec_norm: VecNormalize, topology: str, energy_weight: float,
                    *, profile=DEFAULT_PROFILE, config=DEFAULT):
    """Evaluate standardized commands and log estimated motor power and RMSE."""
    # Different assemblies and topologies can have identical action/observation dimensions.
    spec = getattr(model, "swarmcycle_model", None)
    if profile == "swarmcycle" and spec is None:
        raise ValueError("Policy has no SwarmCycle assembly metadata. Select its original training profile.")
    if spec is not None:
        if (profile, config, topology) != (spec["profile"], spec["config"], spec["topology"]):
            raise ValueError("Evaluation model differs from the trained SwarmCycle assembly or topology")
        from simulation.swarmcycle.model import HERE, sha256
        if spec["inertia_sha256"] != sha256(HERE / "inertia_summary.json"):
            raise ValueError("SwarmCycle inertia has changed since training")
    test_cmds = [
        (0.0, 0.0),    # Balance / station-keeping
        (0.5, 0.0),    # Straight cruise 0.5 m/s
        (0.9, 0.0),    # Fast cruise 0.9 m/s
        (0.5, 0.4),    # Left curve
        (0.5, -0.4),   # Right curve
        (-0.4, 0.0),   # Reverse
    ]
    per_cmd = []
    all_vx_err, all_wz_err = [], []
    all_p_tot, all_p_w, all_p_f, all_fly_rpm = [], [], [], []
    survived = 0

    for idx, cmd in enumerate(test_cmds):
        env = SwarmCycleEnv(
            topology=topology, fast_xml=True, energy_weight=energy_weight, profile=profile, config=config,
            episode_seconds=10.0, fixed_command=cmd, seed=1000 + idx,
        )
        obs, _ = env.reset()
        done = False
        vx_errs, wz_errs, p_tots, p_ws, p_fs, f_rpms = [], [], [], [], [], []
        steps = 0
        while not done:
            obs_n = vec_norm.normalize_obs(obs)
            action, _ = model.predict(obs_n, deterministic=True)
            obs, _, term, trunc, info = env.step(action)
            done = term or trunc
            steps += 1
            if steps > 25:  # skip 0.5 s initial acceleration transient
                vx_errs.append((info["vx"] - info["vx_cmd"]) ** 2)
                wz_errs.append((info["wz"] - info["wz_cmd"]) ** 2)
                p_tots.append(info["p_total_W"])
                p_ws.append(info["p_wheel_W"])
                p_fs.append(info["p_fly_W"])
                f_rpms.append(info["fly_rpm"])
        ok = (not term) and (steps >= env.max_steps)
        if ok:
            survived += 1
        vx_rmse = math.sqrt(float(np.mean(vx_errs))) if vx_errs else 9.9
        wz_rmse = math.sqrt(float(np.mean(wz_errs))) if wz_errs else 9.9
        p_tot = float(np.mean(p_tots)) if p_tots else 0.0
        p_w = float(np.mean(p_ws)) if p_ws else 0.0
        p_f = float(np.mean(p_fs)) if p_fs else 0.0
        rpm = float(np.mean(f_rpms)) if f_rpms else 0.0
        per_cmd.append({
            "cmd_vx_ms": cmd[0], "cmd_wz_rads": cmd[1],
            "survived_10s": ok, "steps": steps,
            "vx_rmse_ms": round(vx_rmse, 3), "wz_rmse_rads": round(wz_rmse, 3),
            "power_total_W": round(p_tot, 2),
            "power_per_robot_W": round(p_tot / env.n_robots, 2),
            "wheel_power_per_robot_W": round(p_w / env.n_robots, 2),
            "flywheel_power_per_robot_W": round(p_f / env.n_robots, 2),
            "avg_flywheel_rpm": round(rpm, 1),
        })
        all_vx_err.extend(vx_errs)
        all_wz_err.extend(wz_errs)
        all_p_tot.extend(p_tots)
        all_p_w.extend(p_ws)
        all_p_f.extend(p_fs)
        all_fly_rpm.extend(f_rpms)
        env.close()

    n_rob = len(TOPOLOGIES[topology]["positions"])
    mean_p = float(np.mean(all_p_tot)) if all_p_tot else 0.0
    mean_pw = float(np.mean(all_p_w)) if all_p_w else 0.0
    mean_pf = float(np.mean(all_p_f)) if all_p_f else 0.0
    return {
        "topology": topology,
        "n_robots": n_rob,
        "survival_rate_pct": round(100.0 * survived / len(test_cmds), 1),
        "vx_rmse_ms": round(math.sqrt(float(np.mean(all_vx_err))) if all_vx_err else 9.9, 3),
        "wz_rmse_rads": round(math.sqrt(float(np.mean(all_wz_err))) if all_wz_err else 9.9, 3),
        "mean_total_power_W": round(mean_p, 2),
        "mean_power_per_robot_W": round(mean_p / n_rob, 2),
        "mean_wheel_power_per_robot_W": round(mean_pw / n_rob, 2),
        "mean_flywheel_power_per_robot_W": round(mean_pf / n_rob, 2),
        "mean_flywheel_rpm": round(float(np.mean(all_fly_rpm)) if all_fly_rpm else 0.0, 1),
        "per_command": per_cmd,
    }


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--topology", required=True, choices=TOPOLOGIES)
    parser.add_argument("--profile", choices=("swarmcycle", "legacy", "r1b_fit"), default=DEFAULT_PROFILE,
                        help="Simulation model (default: SwarmCycle)")
    parser.add_argument("--config", choices=CONFIGS, help="SwarmCycle uses rev_b. Other assemblies require --profile r1b_fit.")
    parser.add_argument("--steps", type=int, default=600_000)
    parser.add_argument("--n-envs", type=int, default=8)
    parser.add_argument("--energy-weight", type=float, default=0.008)
    parser.add_argument("--seed", type=int, default=42)
    parser.add_argument("--out-dir", type=Path, default=ROOT / "experiments" / "rl_energy")
    args = parser.parse_args()

    if args.steps <= 0 or args.n_envs <= 0:
        parser.error("--steps and --n-envs must be positive")
    selection = dict(profile=args.profile, config=args.config or DEFAULT)
    inertia_hash = None
    if args.profile == "swarmcycle":
        from simulation.swarmcycle.model import CONFIGS as current_configs, HERE, sha256
        if selection["config"] not in current_configs:
            parser.error("SwarmCycle supports only the rev_b board")
        inertia_hash = sha256(HERE / "inertia_summary.json")
        run_dir = args.out_dir / args.profile / args.topology
    elif args.profile == "legacy":
        from control.rl.swarmcycle_env import TOPOLOGY_N
        if args.config is not None or args.topology not in TOPOLOGY_N:
            parser.error("The legacy profile accepts no --config and supports only " + ", ".join(TOPOLOGY_N))
        build_topology_xml(args.topology, fast_headless=True)
        build_topology_xml(args.topology, fast_headless=False)
        run_dir = args.out_dir / args.topology
    else:
        if not allowed(selection["config"], args.topology):
            parser.error("The selected assembly lacks magnets required for this topology")
        run_dir = args.out_dir / args.profile / selection["config"] / args.topology
    run_dir.mkdir(parents=True, exist_ok=True)

    vec_cls = SubprocVecEnv if args.n_envs > 1 else DummyVecEnv
    env = vec_cls([make_env(args.topology, args.energy_weight, args.seed, i, **selection)
                   for i in range(args.n_envs)])
    with closing(VecNormalize(env, norm_obs=True, norm_reward=True, clip_obs=10.0)) as normalized:
        train(args, normalized, selection, run_dir, inertia_hash)


def train(args, env, selection, run_dir, inertia_hash):
    device = "cuda" if torch.cuda.is_available() else "cpu"
    t0 = time.time()
    print(f"[{args.profile}/{args.topology}] Starting PPO ({args.steps:,} steps, {args.n_envs} envs, device={device}, energy_w={args.energy_weight})", flush=True)

    rollout = 2048 // max(1, args.n_envs // 4)
    if args.profile == "swarmcycle":
        # SB3 always completes a rollout. Keep smoke runs short while preserving full training settings.
        rollout = min(rollout, max(2, math.ceil(args.steps / args.n_envs)))

    model = PPO(
        "MlpPolicy",
        env,
        learning_rate=3e-4,
        n_steps=rollout,
        batch_size=min(256, rollout * args.n_envs),
        n_epochs=10,
        gamma=0.99,
        gae_lambda=0.95,
        clip_range=0.2,
        ent_coef=0.002,
        policy_kwargs=dict(net_arch=dict(pi=[256, 256], vf=[256, 256])),
        device=device,
        seed=args.seed,
        verbose=1,
    )
    if inertia_hash is not None:
        # SB3 includes this metadata in the policy archive as well as the evaluation report.
        model.swarmcycle_model = dict(selection, topology=args.topology, inertia_sha256=inertia_hash)
    model.learn(total_timesteps=args.steps, progress_bar=False)
    elapsed = time.time() - t0

    model.save(run_dir / "ppo_policy.zip")
    env.save(run_dir / "vec_normalize.pkl")
    env.training = False
    env.norm_reward = False

    metrics = evaluate_policy(model, env, args.topology, args.energy_weight, **selection)
    if args.profile == "r1b_fit":
        metrics.update(selection)
    elif args.profile == "swarmcycle":
        metrics.update(model.swarmcycle_model)
    metrics["train_steps"] = model.num_timesteps if args.profile == "swarmcycle" else args.steps
    metrics["train_seconds"] = round(elapsed, 1)
    metrics["energy_weight"] = args.energy_weight
    (run_dir / "eval_metrics.json").write_text(json.dumps(metrics, indent=2, ensure_ascii=False), encoding="utf-8")
    print(f"[{args.topology}] DONE in {elapsed:.1f}s -> {json.dumps({k: v for k, v in metrics.items() if k != 'per_command'}, ensure_ascii=False)}", flush=True)


if __name__ == "__main__":
    main()
