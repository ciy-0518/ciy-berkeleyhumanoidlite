#!/usr/bin/env python3
"""Leg calibration (read only: ping + parameter read; motors must be unpowered/IDLE, moved by hand).

Same computation as upstream scripts/calibrate_joints.py (min/max of the sign-applied reading per
joint, minus the ideal value at the mechanical limit), but: ends with Enter instead of the gamepad,
takes bus names as arguments, does not open the Humanoid class (IMU/gamepad), and reads positions
with parameter reads only.

  python calibrate_legs.py --left-bus can0 --right-bus can1
Writes locomotion/real/calibration.yaml (old file is backed up with a timestamp).
"""
import argparse
import os
import select
import shutil
import sys
import time

import numpy as np
import yaml

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from legs_common import (AXIS_SIGNS, CALIB_IDEAL_DEG, CALIB_USE_MIN, CAN_IDS, HERE,  # noqa: E402
                         SHORT_NAMES, SIDES, calib_direction_text, classify_bus, import_recoil, open_bus,
                         ping_ids)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--left-bus", required=True)
    ap.add_argument("--right-bus", required=True)
    ap.add_argument("--out", default=os.path.join(HERE, "calibration.yaml"))
    args = ap.parse_args()
    if args.left_bus == args.right_bus:
        sys.exit("왼다리와 오른다리 버스가 같다.")

    recoil = import_recoil()
    buses = {}
    for side, name in (("left", args.left_bus), ("right", args.right_bus)):
        bus, err = open_bus(recoil, name)
        if bus is None:
            for b in buses.values():
                b.stop()
            sys.exit(err)
        buses[side] = bus
    for side, name in (("left", args.left_bus), ("right", args.right_bus)):
        ids = ping_ids(buses[side])
        role, text = classify_bus(ids)
        print(f"[{name}] 응답 {ids} → {text}")
        if role != f"{side}_leg":
            sys.exit(f"{name} 이(가) {side} 다리 버스가 아니다. 중단.")

    P = recoil.Parameter.POSITION_CONTROLLER_POSITION_MEASURED

    def read_all():
        vals = np.full(12, np.nan)
        for i in range(12):
            raw = buses[SIDES[i]]._read_parameter_f32(CAN_IDS[i], P, timeout=0.02)
            if raw is not None:
                vals[i] = raw * AXIS_SIGNS[i]
        return vals

    print("\n모터 힘이 없는 상태(IDLE, 전원만)에서, 각 관절을 손으로 아래 방향의 기구 한계까지 밀었다가 놓는다.")
    for i in range(12):
        print(f"  {i:2d} {SHORT_NAMES[i]:18s} {calib_direction_text(i)}")
    print("모든 관절을 한 번씩 끝까지 민 뒤 Enter.\n")

    limits = read_all()
    if np.isnan(limits).any():
        missing = [SHORT_NAMES[i] for i in range(12) if np.isnan(limits[i])]
        sys.exit(f"위치를 못 읽은 관절: {missing}")
    print("initial:", [f"{v:.2f}" for v in limits])

    try:
        while True:
            r = read_all()
            for i in range(12):
                if np.isnan(r[i]):
                    continue
                limits[i] = min(limits[i], r[i]) if CALIB_USE_MIN[i] else max(limits[i], r[i])
            print(f"\r{time.strftime('%H:%M:%S')} " + " ".join(f"{v:+.2f}" for v in limits), end="", flush=True)
            if select.select([sys.stdin], [], [], 0.05)[0]:
                sys.stdin.readline()
                break
    except KeyboardInterrupt:
        print("\n중단 (파일 안 씀)")
        return
    finally:
        for b in buses.values():
            b.stop()

    ideal = np.deg2rad(CALIB_IDEAL_DEG)
    offsets = limits - ideal
    print("\n\nfinal readings at the limits:", [f"{v:.4f}" for v in limits])
    print("offsets:", [f"{v:.4f}" for v in offsets])

    if os.path.exists(args.out):
        bak = args.out.replace(".yaml", f"_{time.strftime('%Y%m%d_%H%M%S')}.yaml")
        shutil.copy2(args.out, bak)
        print(f"이전 파일 백업: {bak}")
    with open(args.out, "w") as f:
        yaml.dump({"position_offsets": [float(v) for v in offsets],
                   "created": time.strftime("%Y-%m-%d %H:%M:%S"),
                   "buses": {"left": args.left_bus, "right": args.right_bus}}, f)
    print(f"저장: {args.out}")
    print("\n다음: 모든 관절을 똑바로 내린 상태에서 "
          f"`leg_check.py --buses {args.left_bus} {args.right_bus} --read` 로 오프셋 적용값이 0 근처인지 확인.")


if __name__ == "__main__":
    main()
