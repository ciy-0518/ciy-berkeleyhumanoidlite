#!/usr/bin/env python3
"""Leg CAN check, done the same way as the arm check scripts/motor/ping_biarm.py (read only).

Same as ping_biarm.py:
  * bus opened with recoil.Bus(channel=<name>, bitrate=1000000)
  * ping = recoil frame RECEIVE_PDO_1 [0xCA] -> wait for TRANSMIT_PDO_1 [0xCA] from that ID
  * IDs in ascending order, one try each, no pause between IDs, 0.1 s wait per ID (recoil default)
  * bus.stop() at the end
Added for the legs:
  * bus names are an argument (--buses), no default
  * the wait for a reply has a hard deadline: error frames do not restart it
    (recoil's receive() restarts its timeout on every frame, so an error-frame flood never ends it)
  * error frames are counted and decoded into one line (bus-off, protocol, no ACK, ...)
  * `ip -details -statistics link show <bus>` summary before and after, plus the adapter serial
  * verdict: left leg {1,3,5,7,11,13} / right leg {2,4,6,8,12,14} / arm / which joints are missing
Never changes motor mode, never writes a parameter. Only ping and parameter reads.

Usage (from locomotion/real/):
  env PYTHONPATH= ~/venvs/bhl_loco/bin/python ping_legs.py --buses can0 can1
  ... ping_legs.py --buses can0 --ids 1 3 5 7 11 13        # only some IDs
  ... ping_legs.py --buses can0 can1 --read                # + position once
  ... ping_legs.py --buses can0 can1 --watch               # + position at 10 Hz (Ctrl+C)
  ... ping_legs.py --buses can1 --ids 2 4 6 8 12 14 --watch --calibration calibration.yaml
                                                          # + joint angle (sign + offset applied, B-3/B-4)
  ... ping_legs.py --buses can0 can1 --info                # + firmware version, mode, error, bus voltage
"""
import argparse
import math
import os
import struct
import subprocess
import sys
import time

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from legs_common import AXIS_SIGNS, CAN_IDS, import_recoil, load_calibration  # noqa: E402

import can  # noqa: E402

LEFT_IDS = [1, 3, 5, 7, 11, 13]
RIGHT_IDS = [2, 4, 6, 8, 12, 14]
JOINT_OF_ID = {
    1: "왼 hip_roll", 3: "왼 hip_yaw", 5: "왼 hip_pitch", 7: "왼 knee", 11: "왼 ankle_pitch", 13: "왼 ankle_roll",
    2: "오른 hip_roll", 4: "오른 hip_yaw", 6: "오른 hip_pitch", 8: "오른 knee", 12: "오른 ankle_pitch",
    14: "오른 ankle_roll",
}
PING_TIMEOUT = 0.1          # recoil Bus.ping() default, what ping_biarm.py uses
READ_TIMEOUT = 0.1
LISTEN_BEFORE = 0.3         # listen this long before sending anything

# linux/can/error.h
ERR_CLASS = [(0x001, "TX 시간초과"), (0x002, "중재 실패"), (0x004, "컨트롤러"), (0x008, "프로토콜"),
             (0x010, "트랜시버"), (0x020, "ACK 없음"), (0x040, "BUS-OFF"), (0x080, "버스 오류"),
             (0x100, "재시작됨")]
ERR_CTRL = [(0x01, "RX 넘침"), (0x02, "TX 넘침"), (0x04, "RX 경고"), (0x08, "TX 경고"),
            (0x10, "RX 패시브"), (0x20, "TX 패시브"), (0x40, "액티브 복귀")]
ERR_PROT = [(0x01, "비트"), (0x02, "프레임 형식"), (0x04, "비트 스터핑"), (0x08, "우성비트 못 보냄"),
            (0x10, "열성비트 못 보냄"), (0x20, "과부하"), (0x40, "액티브 에러"), (0x80, "송신 중")]


# ---------------------------------------------------------------- interface info (read only)
def link_info(name):
    """Parse `ip -details -statistics link show <name>`. None if the interface does not exist."""
    r = subprocess.run(["ip", "-details", "-statistics", "link", "show", name],
                       capture_output=True, text=True, timeout=2)
    if r.returncode != 0:
        return None
    lines = r.stdout.splitlines()
    info = {"up": False, "state": "?", "bitrate": None, "sample_point": None, "restart_ms": None,
            "qlen": None, "bus_errors": None, "error_pass": None, "bus_off": None, "restarts": None}
    first = lines[0]
    info["up"] = "<" in first and "UP" in first.split("<")[1].split(">")[0].split(",")
    toks = first.split()
    if "qlen" in toks:
        info["qlen"] = toks[toks.index("qlen") + 1]
    for i, ln in enumerate(lines):
        t = ln.split()
        if "can" in t and "state" in t:
            info["state"] = t[t.index("state") + 1]
            if "restart-ms" in t:
                info["restart_ms"] = t[t.index("restart-ms") + 1]
        if "bitrate" in t:
            info["bitrate"] = int(t[t.index("bitrate") + 1])
            if "sample-point" in t:
                info["sample_point"] = t[t.index("sample-point") + 1]
        if t[:2] == ["re-started", "bus-errors"] and i + 1 < len(lines):
            v = lines[i + 1].split()
            if len(v) >= 6:
                info["restarts"], info["bus_errors"], info["error_pass"], info["bus_off"] = v[0], v[1], v[4], v[5]
    return info


def adapter_serial(name):
    try:
        dev = os.path.realpath(f"/sys/class/net/{name}/device")       # .../3-3.2:1.0
        with open(os.path.join(os.path.dirname(dev), "serial")) as f:
            return f.read().strip()
    except OSError:
        return "?"


def fmt_info(i):
    return (f"{'UP' if i['up'] else 'DOWN'} / CAN {i['state']} / bitrate {i['bitrate']} sample-point "
            f"{i['sample_point']} / qlen {i['qlen']} / 누적 bus-errors {i['bus_errors']} "
            f"error-pass {i['error_pass']} bus-off {i['bus_off']}")


def reset_cmd(name):
    return (f"sudo ip link set {name} down; sudo ip link set {name} type can bitrate 1000000; "
            f"sudo ip link set {name} up      (또는 ./can_up.sh {name})")


# ---------------------------------------------------------------- error frames
class ErrStats:
    def __init__(self):
        self.n = 0
        self.cls, self.ctrl, self.prot = {}, {}, {}
        self.tec = self.rec = None

    def add(self, m):
        self.n += 1
        a, d = m.arbitration_id, bytes(m.data) + bytes(8)
        for bit, s in ERR_CLASS:
            if a & bit:
                self.cls[s] = self.cls.get(s, 0) + 1
        if a & 0x004:
            for bit, s in ERR_CTRL:
                if d[1] & bit:
                    self.ctrl[s] = self.ctrl.get(s, 0) + 1
        if a & 0x008:
            for bit, s in ERR_PROT:
                if d[2] & bit:
                    self.prot[s] = self.prot.get(s, 0) + 1
        if a & 0x200:
            self.tec, self.rec = d[6], d[7]

    def line(self):
        if not self.n:
            return "에러 프레임 0"
        def j(dct):
            return ", ".join(f"{k} {v}" for k, v in sorted(dct.items(), key=lambda x: -x[1]))
        s = f"에러 프레임 {self.n}: {j(self.cls)}"
        if self.ctrl:
            s += f" | 컨트롤러: {j(self.ctrl)}"
        if self.prot:
            s += f" | 프로토콜: {j(self.prot)}"
        if self.tec is not None:
            s += f" | 오류카운터 TX {self.tec} RX {self.rec}"
        return s


# ---------------------------------------------------------------- ping / read with a hard deadline
class LegBus:
    def __init__(self, recoil, name):
        self.recoil = recoil
        self.name = name
        self.bus = recoil.Bus(channel=name, bitrate=1000000)       # same call as ping_biarm.py
        self.raw = self.bus._Bus__bus                              # its python-can bus, for deadline reads
        self.err = ErrStats()
        self.tx_fail = 0
        self.last_tx_error = ""

    def listen(self, seconds):
        end = time.monotonic() + seconds
        while (left := end - time.monotonic()) > 0:
            m = self.raw.recv(timeout=left)
            if m is not None and m.is_error_frame:
                self.err.add(m)

    def _send(self, frame):
        try:
            self.bus.transmit(frame)                              # same frame/call as recoil
            return True
        except can.CanError as e:
            self.tx_fail += 1
            self.last_tx_error = str(e)
            return False

    def _wait(self, dev, func, timeout):
        """First data frame from dev with func before the deadline (error frames are counted)."""
        end = time.monotonic() + timeout
        while (left := end - time.monotonic()) > 0:
            try:
                m = self.raw.recv(timeout=left)
            except can.CanError:
                return None
            if m is None:
                return None
            if m.is_error_frame:
                self.err.add(m)
                continue
            if (m.arbitration_id & 0x7F) == dev and (m.arbitration_id >> 7) == func:
                return m
        return None

    def ping(self, dev):
        r = self.recoil
        if not self._send(r.CANFrame(dev, r.Function.RECEIVE_PDO_1, size=1, data=b"\xCA")):
            return False
        m = self._wait(dev, r.Function.TRANSMIT_PDO_1, PING_TIMEOUT)
        return m is not None and len(m.data) > 0 and m.data[0] == 0xCA

    def read_param(self, dev, param, fmt="<f"):
        r = self.recoil
        if not self._send(r.CANFrame(dev, r.Function.RECEIVE_SDO, size=3,
                                     data=struct.pack("<BH", 0x02 << 5, param))):
            return None
        m = self._wait(dev, r.Function.TRANSMIT_SDO, READ_TIMEOUT)
        if m is None or len(m.data) < 4:
            return None
        return struct.unpack(fmt, bytes(m.data[0:4]))[0]

    def stop(self):
        try:
            self.bus.stop()
        except Exception:  # noqa: BLE001
            pass


# ---------------------------------------------------------------- verdict
def verdict(ok, asked):
    s, asked = set(ok), set(asked)
    if not s:
        return "none", "응답 없음"
    if s & {9, 10}:                                  # arm IDs: left 1,3,5,7,9 / right 2,4,6,8,10
        return "arm", "팔 버스로 보임 (ID 9/10 응답. 다리 작업에 쓰지 말 것)"
    left, right = s & set(LEFT_IDS), s & set(RIGHT_IDS)
    if left and right:
        return "mixed", "왼다리·오른다리 ID 가 섞여 있음 (버스 두 개가 이어졌거나 ID 설정 이상)"
    side, ids = ("left", LEFT_IDS) if left else ("right", RIGHT_IDS)
    name = "왼다리" if side == "left" else "오른다리"
    miss = [i for i in ids if i in asked and i not in s]
    if not miss:
        full = set(ids) <= asked
        return (f"{side}_leg" if full else f"{side}_part"), f"{name} 버스, 물어본 ID 모두 응답"
    return f"{side}_part", f"{name} 버스, 빠진 ID {miss} ({', '.join(JOINT_OF_ID[i] for i in miss)})"


def hint(lb, ok):
    e = lb.err
    if not ok and (e.n or lb.tx_fail):
        prot = sum(e.prot.values())
        out = ["  → 통신이 안 됩니다."]
        if e.cls.get("ACK 없음") and not prot:
            out.append("    ACK 없음만 있음 = 받아 주는 모터가 없음: 24 V, 커넥터 빠짐, 단선 순서로 확인")
        if prot or e.cls.get("BUS-OFF"):
            out.append("    프로토콜 오류·BUS-OFF = 선로 신호가 깨짐: CANH/CANL 바뀜, 쇼트, 종단 저항, 다른 속도의 장치")
        out.append("    고친 뒤 이 버스를 다시 올리기: " + reset_cmd(lb.name))
        return "\n".join(out)
    if ok and e.n:
        return "  ! 응답은 있지만 에러 프레임도 있음 → 커넥터 접촉·종단 저항 의심"
    return ""


# ---------------------------------------------------------------- main
def check(recoil, name, ids):
    print(f"\n===== {name}  (어댑터 시리얼 {adapter_serial(name)})")
    info = link_info(name)
    if info is None:
        print("  인터페이스 없음. `ip -br link` 로 이름 확인 (USB 를 다시 꽂으면 이름이 바뀔 수 있음)")
        return None, None
    print("  시작 전: " + fmt_info(info))
    if not info["up"]:
        print(f"  내려가 있음 → ./can_up.sh {name}")
        return None, None
    if info["bitrate"] != 1000000:
        print(f"  ! bitrate 가 1 Mbps 가 아님 ({info['bitrate']}) → ./can_up.sh {name}")
    if info["state"] == "BUS-OFF":
        print("  ! 이미 BUS-OFF (이 어댑터는 자동 재시작 미지원). 핑을 보내도 나가지 않음.")
        print("    다시 올리기: " + reset_cmd(name))
        return None, None

    try:
        lb = LegBus(recoil, name)
    except Exception as e:  # noqa: BLE001
        print(f"  열기 실패: {e}")
        return None, None

    lb.listen(LISTEN_BEFORE)
    if lb.err.n:
        print(f"  아무것도 보내기 전 {LISTEN_BEFORE:.1f}초: {lb.err.line()}")
    before_n = lb.err.n
    ok = []
    t0 = time.monotonic()
    for dev in ids:
        good = lb.ping(dev)
        if good:
            ok.append(dev)
        label = JOINT_OF_ID.get(dev, "팔 ID" if dev <= 10 else "?")
        print(f"  {'✅' if good else '❌'} ID {dev:2d} {label:16s} {'online' if good else 'offline'}")
    lb.listen(0.05)
    dt = time.monotonic() - t0
    role, text = verdict(ok, ids)
    print(f"  응답 {ok} → {text}   ({dt:.2f}초)")
    print(f"  핑 동안 에러 프레임 {lb.err.n - before_n} / 전체 {lb.err.line()}")
    if lb.tx_fail:
        print(f"  송신 실패 {lb.tx_fail}회 (마지막: {lb.last_tx_error})")
    after = link_info(name)
    if after:
        print("  끝난 뒤: " + fmt_info(after))
        if after["state"] == "BUS-OFF":
            print("  ! 핑 도중 BUS-OFF 로 빠짐. 다시 올리기: " + reset_cmd(name))
    h = hint(lb, ok)
    if h:
        print(h)
    return lb, (role, ok)


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--buses", nargs="+", required=True, help="예: can0 can1 (기본값 없음)")
    ap.add_argument("--ids", nargs="+", type=int, default=list(range(1, 15)), help="기본 1~14")
    ap.add_argument("--read", action="store_true", help="응답한 모터 위치 한 번 (raw, 부호·오프셋 미적용)")
    ap.add_argument("--watch", action="store_true", help="응답한 모터 위치 10 Hz (Ctrl+C)")
    ap.add_argument("--info", action="store_true", help="응답한 모터 펌웨어 버전·모드·에러·전원 전압 (읽기만)")
    ap.add_argument("--calibration", default=None, help="--read/--watch 에 관절각(부호·오프셋 적용, 도)도 표시")
    args = ap.parse_args()
    offs = load_calibration(args.calibration) if args.calibration else None
    if args.calibration and offs is None:
        sys.exit(f"캘리브레이션 파일 없음: {args.calibration}")
    ids = sorted(set(args.ids))

    recoil = import_recoil()
    buses, results = {}, {}
    try:
        for name in args.buses:
            lb, res = check(recoil, name, ids)
            if lb is not None:
                buses[name], results[name] = lb, res

        print("\n===== 판정")
        for name in args.buses:
            if name in results:
                print(f"  {name}: {verdict(results[name][1], ids)[1]}")
            else:
                print(f"  {name}: 검사 못 함 (위 메시지)")
        left = [n for n, (r, _) in results.items() if r == "left_leg"]
        right = [n for n, (r, _) in results.items() if r == "right_leg"]
        if len(left) == 1 and len(right) == 1:
            print(f"  OK → --left-bus {left[0]} --right-bus {right[0]}")

        targets = [(n, d) for n, (_, ok) in results.items() for d in ok]
        if args.info and targets:
            P = recoil.Parameter
            print("\n===== 모터 정보 (읽기만)")
            for n, d in targets:
                lb = buses[n]
                fw = lb.read_param(d, P.FIRMWARE_VERSION, "<I")
                mode = lb.read_param(d, P.MODE, "<I")
                errc = lb.read_param(d, P.ERROR, "<I")
                vbus = lb.read_param(d, P.POWERSTAGE_BUS_VOLTAGE_MEASURED)
                wdt = lb.read_param(d, P.WATCHDOG_TIMEOUT, "<I")
                fws = "?" if fw is None else f"0x{fw:08X}"
                print(f"  {n} ID {d:2d} {JOINT_OF_ID.get(d, '?'):16s} 펌웨어 {fws} 모드 {mode} 에러 {errc} "
                      f"전압 {'?' if vbus is None else f'{vbus:.1f} V'} 워치독 {wdt}")

        if (args.read or args.watch) and targets:
            P = recoil.Parameter.POSITION_CONTROLLER_POSITION_MEASURED

            def snap():
                rows = []
                for n, d in targets:
                    p = buses[n].read_param(d, P)
                    txt = "응답 없음" if p is None else f"raw {p:+8.3f} rad"
                    if p is not None and offs is not None and d in CAN_IDS:
                        i = CAN_IDS.index(d)
                        txt += f"   관절 {math.degrees(p * AXIS_SIGNS[i] - offs[i]):+7.1f}°"
                    rows.append(f"  {n} ID {d:2d} {JOINT_OF_ID.get(d, '?'):16s} " + txt)
                return rows
            if args.watch:
                try:
                    while True:
                        t = time.monotonic()
                        errs = "  ".join(f"{n}: {lb.err.n}" for n, lb in buses.items())
                        print("\033[2J\033[H" + time.strftime("%H:%M:%S")
                              + "  raw 위치" + (" + 관절각(캘리브레이션 적용)" if offs is not None else " (부호·오프셋 미적용)") + ". Ctrl+C 종료\n" + "\n".join(snap())
                              + f"\n  누적 에러 프레임  {errs}", flush=True)
                        time.sleep(max(0.0, 0.1 - (time.monotonic() - t)))
                except KeyboardInterrupt:
                    print()
            else:
                print("\n===== 위치 한 번 (raw rad, 부호·오프셋 미적용)")
                print("\n".join(snap()))
    finally:
        for lb in buses.values():
            lb.stop()


if __name__ == "__main__":
    try:
        main()
    except KeyboardInterrupt:
        print("\n중단")
        sys.exit(130)
