#!/usr/bin/env python3
"""Cut a loopable right-leg gait out of a both-legs run_legs.py log (for --right-source replay).

Record first (sim, both legs healthy, our policy, hanging, fake IMU):
  run_legs.py --backend sim --hang --fake-imu --fast --config ../policy/biped_20260328/policy_latest.yaml \
      --torque-limit 3 --vx 0 --script "r@0.5,t@5,0@5,1@25,space@45,quit@46" --log-dir <dir>
Then:
  python tools/make_right_gait.py <dir>/run_..._sim.csv --vx 0 0.15
writes locomotion/real/right_gait_<vx>.csv: right-leg joint targets (policy frame, rad) at the policy rate
(one row per policy step, 25 Hz), a whole number of gait periods, cut where the end meets the start.
"""
import argparse
import csv
import os
import sys

import numpy as np

HERE = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, HERE)
from legs_common import SHORT_NAMES  # noqa: E402

STEPS_PER_POLICY = 4        # 100 Hz control / 25 Hz policy
SETTLE_SEC = 3.0
POLICY_DT = 0.04


def period_steps(x, lo=8, hi=60):
    x = x - x.mean()
    ac = np.correlate(x, x, "full")[len(x) - 1:]
    ac = ac / ac[0]
    hi = min(hi, len(x) // 2)
    lag = lo + int(np.argmax(ac[lo:hi]))
    return lag, float(ac[lag])


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("log")
    ap.add_argument("--vx", nargs="+", type=float, required=True)
    ap.add_argument("--periods", type=int, default=3, help="how many gait periods to keep")
    ap.add_argument("--out-dir", default=HERE)
    args = ap.parse_args()

    with open(args.log) as f:
        rows = list(csv.DictReader(f))
    run_idx = [i for i, r in enumerate(rows) if r["state"] == "RUNNING"]
    if not run_idx:
        sys.exit("RUNNING 구간이 없다")
    first = run_idx[0]
    names = [f"tgt_{n}" for n in SHORT_NAMES[6:12]]

    for vx in args.vx:
        # policy-step ends: the 4th 100 Hz tick of each interpolation segment holds the policy target itself
        sel = [i for i in run_idx if (i - first + 1) % STEPS_PER_POLICY == 0
               and abs(float(rows[i]["cmd_vx"]) - vx) < 1e-6]
        if not sel:
            print(f"vx {vx}: 해당 구간 없음")
            continue
        t0 = float(rows[sel[0]]["t"])
        sel = [i for i in sel if float(rows[i]["t"]) >= t0 + SETTLE_SEC]
        x = np.array([[float(rows[i][n]) for n in names] for i in sel])
        P, peak = period_steps(x[:, 2])                         # right hip pitch
        n_per = max(1, min(args.periods, len(x) // P - 1))
        best = None
        for L in range(n_per * P - 2, n_per * P + 3):
            for s in range(0, len(x) - L):
                gap = np.linalg.norm(x[s + L] - x[s])
                if best is None or gap < best[0]:
                    best = (gap, s, L)
        gap, s, L = best
        seg = x[s:s + L]
        out = os.path.join(args.out_dir, f"right_gait_{vx:.2f}.csv")
        with open(out, "w") as f:
            f.write(f"# from {os.path.basename(args.log)} (both legs, hanging, fake IMU), vx {vx:.2f}, "
                    f"period {P} steps = {P * POLICY_DT:.2f}s (autocorr {peak:.2f}), {L} steps kept, "
                    f"loop gap {gap:.3f} rad\n")
            f.write("# t," + ",".join(SHORT_NAMES[6:12]) + "\n")
            for k, v in enumerate(seg):
                f.write(f"{k * POLICY_DT:.2f}," + ",".join(f"{a:.5f}" for a in v) + "\n")
        amp = (seg.max(0) - seg.min(0))
        print(f"vx {vx:.2f}: 주기 {P} 스텝 ({P * POLICY_DT:.2f}s, 자기상관 {peak:.2f}), {L} 스텝 저장, "
              f"이음매 차이 {gap:.3f} rad, 진폭(p-p) hip_pitch {amp[2]:.2f} knee {amp[3]:.2f} → {out}")


if __name__ == "__main__":
    main()
