"""HiWonder IM10A (WIT protocol, 0x55 frames) reader — read only, never writes IMU settings.

Frame parsing and scaling are copied from upstream berkeley_humanoid_lite_lowlevel/robot/imu.py
(SerialImu). We do not import that module because importing it pulls in
robot/__init__.py -> humanoid.py -> omegaconf + inputs (gamepad), and imu.py itself needs
loop_rate_limiters. Added here: checksum check, configurable port/baud, frame counters, and a
'last changed' time used by the stale-IMU safety check.
Needs pyserial + numpy only.
"""
import glob
import struct
import threading
import time

import numpy as np

FRAME_LEN = 11
T_ACC, T_GYRO, T_ANGLE, T_QUAT = 0x51, 0x52, 0x53, 0x59
BAUDS = [9600, 115200, 230400, 460800]


class HiWonderImu:
    def __init__(self, port, baud, timeout=0.05):
        import serial
        self.port, self.baud = port, baud
        self.ser = serial.Serial(port, baud, timeout=timeout)
        self.acc = np.zeros(3)            # g
        self.gyro_dps = np.zeros(3)       # deg/s
        self.angle_deg = np.zeros(3)      # roll, pitch, yaw (deg)
        self.quat = np.array([1.0, 0, 0, 0])  # w, x, y, z
        self.counts = {}
        self.bad_checksum = 0
        self.last_change = 0.0            # perf_counter of last quat/gyro value change
        self._stop = threading.Event()
        self._thread = None
        self._lock = threading.Lock()

    # ---- parsing
    def _read_frame(self):
        b = self.ser.read(1)
        if not b or b[0] != 0x55:
            return
        rest = self.ser.read(FRAME_LEN - 1)
        if len(rest) != FRAME_LEN - 1:
            return
        if (0x55 + sum(rest[:-1])) & 0xFF != rest[-1]:
            self.bad_checksum += 1
            return
        ftype = rest[0]
        d1, d2, d3, d4 = struct.unpack("<hhhh", rest[1:9])
        self.counts[ftype] = self.counts.get(ftype, 0) + 1
        now = time.perf_counter()
        with self._lock:
            if ftype == T_ACC:
                self.acc[:] = np.array([d1, d2, d3]) * 16.0 / 32768.0
            elif ftype == T_GYRO:
                new = np.array([d1, d2, d3]) * 2000.0 / 32768.0
                if not np.array_equal(new, self.gyro_dps):
                    self.last_change = now
                self.gyro_dps[:] = new
            elif ftype == T_ANGLE:
                self.angle_deg[:] = np.array([d1, d2, d3]) * 180.0 / 32768.0
            elif ftype == T_QUAT:
                new = np.array([d1, d2, d3, d4]) / 32768.0
                if not np.array_equal(new, self.quat):
                    self.last_change = now
                self.quat[:] = new

    def _run(self):
        while not self._stop.is_set():
            try:
                self._read_frame()
            except Exception as e:  # noqa: BLE001
                print(f"[IMU] read error: {e}")
                time.sleep(0.01)

    def start(self):
        self._thread = threading.Thread(target=self._run, daemon=True)
        self._thread.start()
        return self

    def stop(self):
        self._stop.set()
        if self._thread:
            self._thread.join(timeout=1.0)
        try:
            self.ser.close()
        except Exception:  # noqa: BLE001
            pass

    def read(self):
        """-> (quat wxyz, gyro rad/s, acc g, last_change perf_counter)"""
        with self._lock:
            return (self.quat.copy(), np.deg2rad(self.gyro_dps), self.acc.copy(), self.last_change)


def probe(port, baud, seconds=0.6):
    """Open port at baud, count valid 0x55 frames by type. Returns dict type->count (empty if none)."""
    try:
        imu = HiWonderImu(port, baud, timeout=0.02)
    except Exception as e:  # noqa: BLE001
        return {"error": str(e)}
    t_end = time.time() + seconds
    try:
        while time.time() < t_end:
            imu._read_frame()
    finally:
        imu.ser.close()
    return dict(imu.counts)


def scan_ports():
    # ttyUSB only: opening a ttyACM Arduino (e.g. the gripper board) would reset it via DTR
    return sorted(glob.glob("/dev/ttyUSB*"))
