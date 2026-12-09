#!/usr/bin/env python3
"""IMU check (read only). Finds the HiWonder IM10A port/baud and prints orientation for axis checks.

  python imu_check.py --scan
  python imu_check.py --port /dev/ttyUSB0 --baud 460800 [--remap "x,-y,z"]

Never writes IMU settings. If no quaternion frames (0x59) arrive, it only reports that
the IMU output content must be changed.
"""
import argparse
import os
import sys
import time

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from imu_hiwonder import BAUDS, T_GYRO, T_QUAT, HiWonderImu, probe, scan_ports  # noqa: E402
from legs_common import GRAVITY, apply_remap, parse_remap, quat_rotate_inverse  # noqa: E402

GUIDE = """
축 확인 방법 (로봇 몸통 기준: x 앞, y 왼쪽, z 위 — MuJoCo IMU 사이트와 같은 기준)
  1) 똑바로 두면            g ≈ ( 0,  0, -1)
  2) 앞으로 숙이면          g_x > 0,  숙이는 동안 w_y > 0
  3) 왼쪽이 내려가게 기울이면 g_y > 0,  기울이는 동안 w_x < 0
  4) 위에서 볼 때 반시계로 돌리면  w_z > 0
  'acc' 열은 가속도계로 계산한 g (정지 상태에서 쿼터니언 g 와 같아야 함)
  축이 다르면 --remap 으로 맞춘다. 예: 앞으로 숙였는데 g_y 가 + 로 변하면 IMU 의 y 가 몸통 x 이므로 "y,-x,z" 같은 식.
"""


def do_scan():
    ports = scan_ports()
    if not ports:
        print("/dev/ttyUSB* 장치가 없다. IMU USB 연결을 확인.")
        return 1
    found = []
    for p in ports:
        for b in BAUDS:
            c = probe(p, b)
            if "error" in c:
                print(f"{p} @ {b}: 열기 실패 ({c['error']})")
                break
            desc = ", ".join(f"0x{k:02X}:{v}" for k, v in sorted(c.items())) or "프레임 없음"
            print(f"{p} @ {b:6d}: {desc}")
            if c.get(T_GYRO) or c.get(T_QUAT):
                found.append((p, b, c))
    if not found:
        print("\n0x55 프레임(0x52 각속도 / 0x59 쿼터니언)이 들어오는 조합이 없다.")
        return 1
    p, b, c = max(found, key=lambda x: sum(x[2].values()))
    print(f"\n찾음: --port {p} --baud {b}")
    if not c.get(T_QUAT):
        print("경고: 쿼터니언(0x59) 프레임이 없다. IMU 출력 내용에 quaternion 을 켜야 한다 "
              "(이 도구는 IMU 설정을 쓰지 않는다 → 사용자에게 보고).")
    if not c.get(T_GYRO):
        print("경고: 각속도(0x52) 프레임이 없다. IMU 출력 내용에 angular velocity 를 켜야 한다.")
    return 0


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--scan", action="store_true")
    ap.add_argument("--port", default=None)
    ap.add_argument("--baud", type=int, default=None)
    ap.add_argument("--remap", default=None, help='body axes from IMU axes, e.g. "x,-y,z" or "y,-x,z"')
    ap.add_argument("--hz", type=float, default=10.0)
    args = ap.parse_args()

    if args.scan:
        sys.exit(do_scan())
    if not args.port or not args.baud:
        ap.error("--port 와 --baud 를 주거나 --scan 을 쓴다 (기본값 없음)")

    M = parse_remap(args.remap)
    imu = HiWonderImu(args.port, args.baud).start()
    print(GUIDE)
    t0 = time.time()
    try:
        while True:
            time.sleep(1.0 / args.hz)
            q_raw, w_raw, acc, last = imu.read()
            q, w = apply_remap(M, q_raw, w_raw)
            g = quat_rotate_inverse(q, GRAVITY)
            a = M @ acc
            g_acc = -a / np.linalg.norm(a) if np.linalg.norm(a) > 1e-6 else np.zeros(3)
            age = time.perf_counter() - last if last else float("inf")
            hints = []
            if g[0] > 0.3:
                hints.append("앞으로 숙임?")
            if g[1] > 0.3:
                hints.append("왼쪽이 내려감?")
            print(f"q=({q[0]:+.3f},{q[1]:+.3f},{q[2]:+.3f},{q[3]:+.3f}) "
                  f"w=({w[0]:+.2f},{w[1]:+.2f},{w[2]:+.2f}) rad/s "
                  f"g=({g[0]:+.2f},{g[1]:+.2f},{g[2]:+.2f}) acc=({g_acc[0]:+.2f},{g_acc[1]:+.2f},{g_acc[2]:+.2f}) "
                  f"age={age * 1000:4.0f}ms {' '.join(hints)}")
            if time.time() - t0 > 2 and not imu.counts.get(T_QUAT):
                print("  ! 쿼터니언(0x59) 프레임이 안 온다 → IMU 출력 설정에서 quaternion 을 켜야 함 (설정 쓰기는 안 함)")
            if time.time() - t0 > 2 and not imu.counts.get(T_GYRO):
                print("  ! 각속도(0x52) 프레임이 안 온다")
    except KeyboardInterrupt:
        pass
    finally:
        imu.stop()
        print(f"\nframes: {', '.join(f'0x{k:02X}:{v}' for k, v in sorted(imu.counts.items()))}, "
              f"bad checksum {imu.bad_checksum}")


if __name__ == "__main__":
    main()
