#!/usr/bin/env python3
"""Bus / motor check (read only: ping + parameter read, no mode change, no parameter write).

  python leg_check.py --buses can0 can1
  python leg_check.py --buses can0 can1 --read [--calibration calibration.yaml]

Classifies each bus:
  {1,3,5,7,11,13} all answer -> left leg bus
  {2,4,6,8,12,14} all answer -> right leg bus
  only IDs within 1..10      -> looks like an ARM bus (do not use)
"""
import argparse
import os
import sys
import time

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from legs_common import (CAN_IDS, HERE, SHORT_NAMES, SIDES, AXIS_SIGNS, classify_bus,  # noqa: E402
                         import_recoil, load_calibration, open_bus, ping_ids)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--buses", nargs="+", required=True, help="e.g. can0 can1 (no default)")
    ap.add_argument("--read", action="store_true", help="print leg joint positions at 10 Hz")
    ap.add_argument("--calibration", default=os.path.join(HERE, "calibration.yaml"))
    ap.add_argument("--hz", type=float, default=10.0)
    args = ap.parse_args()

    recoil = import_recoil()
    buses, roles = {}, {}
    for name in args.buses:
        bus, err = open_bus(recoil, name)
        if bus is None:
            print(err)
            continue
        buses[name] = bus
        ids = ping_ids(buses[name])
        role, text = classify_bus(ids)
        roles[name] = role
        print(f"[{name}] 응답 ID: {ids} → {text}")

    left = [b for b, r in roles.items() if r == "left_leg"]
    right = [b for b, r in roles.items() if r == "right_leg"]
    if any(r == "arm" for r in roles.values()):
        print("\n!! 팔 버스로 보이는 것이 있다. 다리 작업에 쓰지 말 것 (팔 어댑터를 뽑는다).")
    print(f"\n판정: 왼다리={left or '없음'} 오른다리={right or '없음'}")
    if len(left) == 1 and len(right) == 1:
        print(f"run_legs.py 에는 --left-bus {left[0]} --right-bus {right[0]}")

    if args.read:
        if not (left or right):
            print("다리 버스가 없어 --read 를 하지 않는다.")
        else:
            offs = load_calibration(args.calibration)
            print(f"calibration: {args.calibration if offs is not None else '없음 (오프셋 적용값 생략)'}")
            joints = []
            for i, (side, cid) in enumerate(zip(SIDES, CAN_IDS)):
                bus_name = (left if side == "left" else right)
                if bus_name:
                    joints.append((i, buses[bus_name[0]], cid))
            P = recoil.Parameter.POSITION_CONTROLLER_POSITION_MEASURED
            try:
                while True:
                    t0 = time.perf_counter()
                    lines = []
                    for i, bus, cid in joints:
                        raw = bus._read_parameter_f32(cid, P, timeout=0.02)
                        if raw is None:
                            lines.append(f"{i:2d} {SHORT_NAMES[i]:18s} id{cid:2d}   응답 없음")
                            continue
                        signed = raw * AXIS_SIGNS[i]
                        s = f"{i:2d} {SHORT_NAMES[i]:18s} id{cid:2d} raw {raw:+7.3f}  부호적용 {signed:+7.3f}"
                        if offs is not None:
                            s += f"  오프셋적용 {signed - offs[i]:+7.3f} ({np.rad2deg(signed - offs[i]):+6.1f}°)"
                        lines.append(s)
                    print("\033[2J\033[H" + time.strftime("%H:%M:%S") + "  (Ctrl+C 종료)\n" + "\n".join(lines),
                          flush=True)
                    time.sleep(max(0.0, 1.0 / args.hz - (time.perf_counter() - t0)))
            except KeyboardInterrupt:
                pass

    for b in buses.values():
        b.stop()


if __name__ == "__main__":
    main()
