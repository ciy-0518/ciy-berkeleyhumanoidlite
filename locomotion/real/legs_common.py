"""Shared constants and helpers for the 12-joint biped legs (real robot tools).

Only numpy / pyyaml / python-can are needed here (runs on the Jetson and the robot PC).
Joint order, CAN IDs and axis signs are the same as upstream
berkeley_humanoid_lite_lowlevel/robot/humanoid.py and csrc/real_humanoid.h.
"""
import os
import sys
import time

import numpy as np
import yaml

HERE = os.path.dirname(os.path.abspath(__file__))
REPO_ROOT = os.path.abspath(os.path.join(HERE, "..", ".."))  # Berkeley-Humanoid-Lite-Lowlevel


def import_recoil():
    """Import this repo's berkeley_humanoid_lite_lowlevel.recoil (needs python-can only)."""
    if REPO_ROOT not in sys.path:
        sys.path.insert(0, REPO_ROOT)
    import berkeley_humanoid_lite_lowlevel.recoil as recoil
    return recoil


# policy order == robot order
JOINT_NAMES = [
    "leg_left_hip_roll_joint", "leg_left_hip_yaw_joint", "leg_left_hip_pitch_joint",
    "leg_left_knee_pitch_joint", "leg_left_ankle_pitch_joint", "leg_left_ankle_roll_joint",
    "leg_right_hip_roll_joint", "leg_right_hip_yaw_joint", "leg_right_hip_pitch_joint",
    "leg_right_knee_pitch_joint", "leg_right_ankle_pitch_joint", "leg_right_ankle_roll_joint",
]
SHORT_NAMES = [n.replace("leg_", "").replace("_joint", "") for n in JOINT_NAMES]
SIDES = ["left"] * 6 + ["right"] * 6
CAN_IDS = [1, 3, 5, 7, 11, 13, 2, 4, 6, 8, 12, 14]
LEFT_IDS = {1, 3, 5, 7, 11, 13}
RIGHT_IDS = {2, 4, 6, 8, 12, 14}
# --legs: which joints (policy order indices) are driven. "right" = right leg only, left leg unpowered
LEG_SETS = {"both": list(range(12)), "right": list(range(6, 12))}
AXIS_SIGNS = np.array([-1, 1, -1, -1, -1, 1, -1, 1, 1, 1, 1, 1], dtype=np.float64)

# joint ranges [rad] from the assets MJCF (berkeley_humanoid_lite_biped.xml)
JOINT_RANGES = np.array([
    [-0.1745, 1.5708], [-0.9817, 0.5890], [-1.8980, 0.9817], [0.0000, 2.4435], [-0.7854, 0.7854], [-0.2618, 0.2618],
    [-1.5708, 0.1745], [-0.5890, 0.9817], [-1.8980, 0.9817], [0.0000, 2.4435], [-0.7854, 0.7854], [-0.2618, 0.2618],
])

# upstream scripts/calibrate_joints.py: ideal reading at the mechanical limit, and whether that
# limit is the min (True) or max (False) of the sign-applied reading
CALIB_IDEAL_DEG = np.array([-10, 33.75, 56.25, 0, -45, -15, 10, -33.75, 56.25, 0, -45, 15], dtype=np.float64)
CALIB_USE_MIN = [True, False, False, True, True, True, False, True, False, True, True, False]

# what a + move looks like (computed with tools/gen_joint_signs.py; base frame x fwd, y left, z up)
PLUS_DESC = [
    "발이 로봇 왼쪽(바깥)으로 벌어짐, 발끝은 왼쪽으로 돎",
    "발이 로봇 왼쪽(바깥)으로 감, 발끝은 오른쪽(안쪽)으로 돎",
    "다리 전체가 뒤로 감 (허벅지를 뒤로 젖힘)",
    "무릎이 굽음 (정강이가 뒤로 접힘)",
    "발끝이 내려감",
    "발바닥 왼쪽(바깥) 가장자리가 올라감",
    "발이 로봇 왼쪽(안쪽)으로 모임, 발끝은 왼쪽(안쪽)으로 돎",
    "발이 로봇 왼쪽(안쪽)으로 감, 발끝은 오른쪽(바깥)으로 돎",
    "다리 전체가 뒤로 감 (허벅지를 뒤로 젖힘)",
    "무릎이 굽음 (정강이가 뒤로 접힘)",
    "발끝이 내려감",
    "발바닥 왼쪽(안쪽) 가장자리가 올라감",
]
MINUS_DESC = [
    "발이 오른쪽(안쪽)으로 모임",
    "발이 오른쪽(안쪽)으로 감, 발끝은 왼쪽(바깥)으로 돎",
    "다리 전체가 앞으로 들림",
    "무릎이 펴짐",
    "발끝이 올라감",
    "발바닥 오른쪽(안쪽) 가장자리가 올라감",
    "발이 오른쪽(바깥)으로 벌어짐",
    "발이 오른쪽(바깥)으로 감, 발끝은 왼쪽(안쪽)으로 돎",
    "다리 전체가 앞으로 들림",
    "무릎이 펴짐",
    "발끝이 올라감",
    "발바닥 오른쪽(바깥) 가장자리가 올라감",
]


def calib_direction_text(i):
    """Which way to push joint i for calibration (towards the limit the upstream script records)."""
    if CALIB_USE_MIN[i]:
        return f"− 방향 끝까지 ({MINUS_DESC[i]}), 이상값 {CALIB_IDEAL_DEG[i]:+.2f}°"
    return f"+ 방향 끝까지 ({PLUS_DESC[i]}), 이상값 {CALIB_IDEAL_DEG[i]:+.2f}°"


# ---------------------------------------------------------------- calibration / frames
def load_calibration(path):
    if not path or not os.path.exists(path):
        return None
    with open(path) as f:
        data = yaml.safe_load(f)
    offs = np.array(data["position_offsets"], dtype=np.float64)
    if offs.shape != (12,):
        raise ValueError(f"{path}: position_offsets must have 12 values, got {offs.shape}")
    return offs


def motor_to_joint(raw, offsets):
    """Same as upstream: measured = raw * sign - offset."""
    return raw * AXIS_SIGNS - offsets


def joint_to_motor(q, offsets):
    """Same as upstream: motor target = (target + offset) * sign."""
    return (q + offsets) * AXIS_SIGNS


# ---------------------------------------------------------------- bus check
def can_iface_problem(name):
    """None if the SocketCAN interface exists and is up, else a message (checked before opening,
    because a failed recoil.Bus() prints an extra error from its __del__)."""
    base = f"/sys/class/net/{name}"
    if not os.path.isdir(base):
        return f"[{name}] 인터페이스가 없다 (어댑터 연결과 이름 확인: ip -br link)"
    try:
        with open(os.path.join(base, "flags")) as f:
            up = int(f.read().strip(), 16) & 0x1
    except OSError:
        up = 1
    if not up:
        return f"[{name}] 내려가 있다: sudo ip link set {name} up type can bitrate 1000000"
    return None


def open_bus(recoil, name):
    """Open a recoil.Bus or return (None, message)."""
    msg = can_iface_problem(name)
    if msg:
        return None, msg
    try:
        return recoil.Bus(channel=name, bitrate=1_000_000), None
    except Exception as e:  # noqa: BLE001
        return None, f"[{name}] 열기 실패: {e}"


def ping_ids(bus, ids=range(1, 15), timeout=0.05):
    """Ping each id once (pass only the ids you may talk to: with --legs right, never left-leg ids)."""
    ok = []
    for i in ids:
        try:
            if bus.ping(i, timeout=timeout):
                ok.append(i)
        except Exception as e:  # noqa: BLE001
            print(f"  ping {i} error: {e}")
        time.sleep(0.002)
    return ok


def classify_bus(ids):
    s = set(ids)
    if LEFT_IDS <= s and not (s & RIGHT_IDS):
        return "left_leg", "왼다리 버스"
    if RIGHT_IDS <= s and not (s & LEFT_IDS):
        return "right_leg", "오른다리 버스"
    if s and s <= set(range(1, 11)) and not (s & {11, 12, 13, 14}):
        return "arm", "팔 버스로 보임(사용 금지)"
    if not s:
        return "none", "응답 없음"
    return "unknown", "알 수 없음"


# ---------------------------------------------------------------- IMU axis remap
def parse_remap(spec):
    """'x,-y,z' -> 3x3 signed permutation M with v_body = M @ v_imu. None -> identity."""
    if not spec:
        return np.eye(3)
    parts = [p.strip() for p in spec.split(",")]
    if len(parts) != 3:
        raise ValueError(f"--remap needs 3 comma-separated axes, got {spec!r}")
    M = np.zeros((3, 3))
    for row, p in enumerate(parts):
        sgn = -1.0 if p.startswith("-") else 1.0
        ax = p.lstrip("+-")
        if ax not in ("x", "y", "z"):
            raise ValueError(f"bad axis {p!r} in --remap")
        M[row, "xyz".index(ax)] = sgn
    if abs(abs(np.linalg.det(M)) - 1) > 1e-9:
        raise ValueError(f"--remap {spec!r} uses an axis twice")
    if np.linalg.det(M) < 0:
        raise ValueError(f"--remap {spec!r} is a mirror (left-handed); a real mounting is always a rotation. "
                         "Flip one more axis sign.")
    return M


def quat_to_mat(q):
    w, x, y, z = q
    return np.array([
        [1 - 2 * (y * y + z * z), 2 * (x * y - w * z), 2 * (x * z + w * y)],
        [2 * (x * y + w * z), 1 - 2 * (x * x + z * z), 2 * (y * z - w * x)],
        [2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y)],
    ])


def mat_to_quat(R):
    t = np.trace(R)
    if t > 0:
        s = np.sqrt(t + 1.0) * 2
        q = [0.25 * s, (R[2, 1] - R[1, 2]) / s, (R[0, 2] - R[2, 0]) / s, (R[1, 0] - R[0, 1]) / s]
    elif R[0, 0] > R[1, 1] and R[0, 0] > R[2, 2]:
        s = np.sqrt(1.0 + R[0, 0] - R[1, 1] - R[2, 2]) * 2
        q = [(R[2, 1] - R[1, 2]) / s, 0.25 * s, (R[0, 1] + R[1, 0]) / s, (R[0, 2] + R[2, 0]) / s]
    elif R[1, 1] > R[2, 2]:
        s = np.sqrt(1.0 + R[1, 1] - R[0, 0] - R[2, 2]) * 2
        q = [(R[0, 2] - R[2, 0]) / s, (R[0, 1] + R[1, 0]) / s, 0.25 * s, (R[1, 2] + R[2, 1]) / s]
    else:
        s = np.sqrt(1.0 + R[2, 2] - R[0, 0] - R[1, 1]) * 2
        q = [(R[1, 0] - R[0, 1]) / s, (R[0, 2] + R[2, 0]) / s, (R[1, 2] + R[2, 1]) / s, 0.25 * s]
    q = np.array(q)
    return q if q[0] >= 0 else -q


def apply_remap(M, quat_imu, gyro_imu):
    """Body orientation R_wb = R_wi @ M^T, body gyro = M @ gyro_imu (v_body = M v_imu)."""
    if np.allclose(M, np.eye(3)):
        return np.asarray(quat_imu, dtype=np.float64), np.asarray(gyro_imu, dtype=np.float64)
    R = quat_to_mat(np.asarray(quat_imu, dtype=np.float64)) @ M.T
    return mat_to_quat(R), M @ np.asarray(gyro_imu, dtype=np.float64)


def quat_rotate_inverse(q, v):
    """Same formula as upstream RlController (q = [w, x, y, z])."""
    q_w, q_vec = q[0], np.asarray(q[1:4])
    a = v * (2.0 * q_w ** 2 - 1.0)
    b = np.cross(q_vec, v) * q_w * 2.0
    c = q_vec * np.dot(q_vec, v) * 2.0
    return a - b + c


GRAVITY = np.array([0.0, 0.0, -1.0])
