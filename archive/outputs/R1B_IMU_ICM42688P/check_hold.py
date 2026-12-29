"""Extended upright test. Reuse the exact Rev C IMU and vehicle model."""

from __future__ import annotations

import argparse
import csv
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path

from check_balance import HERE, run

from simulation.r1b_fit.model import SPEED_CAP

# The artificial offsets are separate one-axis sensitivity tests.
OFFSETS = [(0, 0), (1, 0), (-1, 0), (20, 0), (-20, 0), (0, 0.02), (0, -0.02), (0, 0.5), (0, -0.5)]


def worker(arg):
    seed, ab, gb = arg
    trace = []
    row = run(
        "recover",
        1000,
        seed,
        profile="fast",
        duration=60,
        motor=2,
        delay=1,
        jitter=1,
        abias=ab,
        gbias=gb,
        trace=trace,
    )
    row["first_90pct_fly_s"] = next(
        (t[0] / 1000 for t in trace if abs(t[9]) >= 0.9 * SPEED_CAP["flywheel"]), None
    )
    row["last_fly_rad_s"] = round(trace[-1][9], 5)
    row["peak_pitch_after_5s_deg"] = max((abs(t[2]) for t in trace if t[0] >= 5000), default=None)
    return row


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--out", type=Path, default=HERE / "rerun")
    ap.add_argument("--workers", type=int, default=4)
    args = ap.parse_args()
    args.out.mkdir(exist_ok=True, parents=True)
    tasks = [(seed, ab, gb) for seed in range(2) for ab, gb in OFFSETS]
    with (
        ProcessPoolExecutor(max_workers=args.workers) as pool,
        (args.out / "hold.csv").open("w", encoding="utf8", newline="") as f,
    ):
        for i, item in enumerate(pool.map(worker, tasks)):
            if not i:
                out = csv.DictWriter(f, list(item))
                out.writeheader()
            out.writerow(
                {k: round(float(u), 7) if isinstance(u, float) else u for k, u in item.items()}
            )
            f.flush()
            print(
                i + 1,
                item["bias_y_mg"],
                item["bias_p_dps"],
                item["elapsed_s"],
                item["fall"],
                item["first_90pct_fly_s"],
                item["last_fly_rad_s"],
                flush=True,
            )


if __name__ == "__main__":
    main()
