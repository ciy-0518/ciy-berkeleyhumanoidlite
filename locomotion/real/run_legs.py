#!/usr/bin/env python3
"""Leg policy runner for the 12-joint biped — real robot (--backend can) or MuJoCo (--backend sim).

Policy / observation / safety code is shared by both backends. Observation and action math is the
same as upstream RlController (and locomotion/sim_fixed_cmd.py): obs 45 = cmd 3 + gyro 3 +
projected gravity 3 + (q - default) 12 + dq 12 + previous action 12; target = clip(a) * scale + default.

Keys (raw terminal, no Enter):
  r        POSITION mode, move from the current pose to the default pose in 4 s
  t        run the policy (only after r has finished)
  space/q  all joints DAMPING (any time)
  0..5     command vx = 0 / 0.15 / 0.25 / 0.35 / 0.5 / 0.6 (vy = wz = 0; change with --key-speeds)
           note: the upstream biped policy only swings its legs in the air (hanging) from vx ~0.45 up
  Ctrl+C   DAMPING, IDLE after 2 s, close buses, exit (also on any exception)

Real robot (B-5):
  python run_legs.py --backend can --left-bus can0 --right-bus can1 \
      --config ../policy/biped_20260328/policy_latest.yaml --fake-imu --torque-limit 3
Sim test:
  python run_legs.py --backend sim --hang --fake-imu --config ... --script "r@0,t@5,2@8,space@20,quit@22"

Right leg only (left leg unpowered; only the right bus is opened, left-leg ids never get a frame):
  python run_legs.py --backend can --legs right --right-bus can1 --config ... --fake-imu --torque-limit 3 --vx 0 \
      [--right-source replay]
  --right-source policy (default): policy input for the left leg = default pose, velocity 0; right outputs used.
  --right-source replay: loop right_gait_<vx>.csv (right-leg targets the policy produced with both legs, sim,
      hanging; made by tools/make_right_gait.py), nearest vx to the number key, 1 s fade-in from the default pose.

Dependencies for --backend can: numpy, onnxruntime, pyyaml, python-can, pyserial (no torch/omegaconf/inputs).
--backend sim additionally needs mujoco (robot PC).
"""
import argparse
import csv
import os
import select
import sys
import termios
import time
import tty

import numpy as np
import onnxruntime as ort
import yaml

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from legs_common import (AXIS_SIGNS, CAN_IDS, GRAVITY, HERE, JOINT_NAMES, JOINT_RANGES, LEG_SETS,  # noqa: E402
                         RIGHT_IDS, SHORT_NAMES, SIDES, apply_remap, classify_bus, import_recoil, joint_to_motor, load_calibration, open_bus,
                         motor_to_joint, parse_remap, ping_ids, quat_rotate_inverse)

CONTROL_DT = 0.01          # 100 Hz command rate
INIT_SEC = 4.0
REPLAY_RAMP_SEC = 1.0      # replay: fade from the default pose into the recorded gait
MODE_IDLE, MODE_DAMPING, MODE_POSITION = "IDLE", "DAMPING", "POSITION"
ST_DAMPING, ST_INIT, ST_READY, ST_RUNNING = "DAMPING", "INIT", "READY", "RUNNING"


# =============================================================== policy
class Policy:
    def __init__(self, cfg_path, onnx_override=None):
        with open(cfg_path) as f:
            cfg = yaml.safe_load(f)
        self.cfg = cfg
        if list(cfg["joints"]) != JOINT_NAMES:
            raise RuntimeError(f"joint order in {cfg_path} differs from the robot order:\n{cfg['joints']}")
        assert cfg["num_actions"] == 12 and cfg["num_joints"] == 12
        self.nobs = cfg["num_observations"]
        self.hist = cfg.get("history_length", 0) or 0
        self.default_q = np.array(cfg["default_joint_positions"], dtype=np.float64)
        self.scale = float(cfg["action_scale"])
        self.a_lo, self.a_hi = cfg["action_limit_lower"], cfg["action_limit_upper"]
        self.policy_dt = float(cfg["policy_dt"])
        path = onnx_override or cfg["policy_checkpoint_path"]
        if not os.path.isabs(path):
            for base in (os.path.dirname(os.path.abspath(cfg_path)), os.getcwd()):
                if os.path.exists(os.path.join(base, path)):
                    path = os.path.join(base, path)
                    break
            else:
                path = os.path.join(os.path.dirname(os.path.abspath(cfg_path)), os.path.basename(path))
        self.path = path
        self.sess = ort.InferenceSession(path, providers=["CPUExecutionProvider"])
        self.key = self.sess.get_inputs()[0].name
        self.reset()

    def reset(self):
        self.obs_buf = np.zeros((1, self.nobs * (self.hist + 1)), dtype=np.float32)
        self.prev_actions = np.zeros(12, dtype=np.float32)
        self.last_obs = np.zeros(self.nobs, dtype=np.float32)
        self.last_raw = np.zeros(12, dtype=np.float32)

    def step(self, cmd, gyro, quat, q, dq):
        proj_g = quat_rotate_inverse(np.asarray(quat, dtype=np.float64), GRAVITY)
        obs = np.concatenate([cmd, gyro, proj_g, q - self.default_q, dq, self.prev_actions]).astype(np.float32)
        self.obs_buf[:] = np.concatenate([self.obs_buf[0, self.nobs:], obs])
        raw = np.asarray(self.sess.run(None, {self.key: self.obs_buf})[0][0], dtype=np.float32)
        clipped = np.clip(raw, self.a_lo, self.a_hi).astype(np.float32)
        self.prev_actions[:] = clipped
        self.last_obs, self.last_raw = obs, raw
        return clipped.astype(np.float64) * self.scale + self.default_q


def load_gaits(gait_dir):
    """right_gait_<vx>.csv -> {vx: (N, 6) right-leg joint targets at policy rate} (tools/make_right_gait.py)."""
    out = {}
    if not os.path.isdir(gait_dir):
        return out
    for fn in sorted(os.listdir(gait_dir)):
        if fn.startswith("right_gait_") and fn.endswith(".csv"):
            try:
                vx = float(fn[len("right_gait_"):-4])
            except ValueError:
                continue
            arr = np.genfromtxt(os.path.join(gait_dir, fn), delimiter=",", comments="#")
            out[vx] = np.atleast_2d(arr)[:, 1:7]
    return out


# =============================================================== IMU sources
class FakeImu:
    kind = "fake"

    def read(self):
        return np.array([1.0, 0, 0, 0]), np.zeros(3), time.perf_counter()

    def stop(self):
        pass


class SerialImuSource:
    kind = "serial"

    def __init__(self, port, baud, remap):
        from imu_hiwonder import HiWonderImu
        self.M = parse_remap(remap)
        self.imu = HiWonderImu(port, baud).start()

    def read(self):
        q, w, _acc, last = self.imu.read()
        q, w = apply_remap(self.M, q, w)
        return q, w, last

    def stop(self):
        self.imu.stop()


# =============================================================== backends
class CanBackend:
    name = "can"

    def __init__(self, left_bus, right_bus, legs="both"):
        """legs="right": only the right bus is opened and only right-leg ids ever get a frame."""
        if legs == "both" and left_bus == right_bus:
            raise SystemExit("--left-bus 와 --right-bus 가 같다.")
        self.recoil = import_recoil()
        self.legs = legs
        self.active = LEG_SETS[legs]
        self.bus_names = {"left": left_bus, "right": right_bus} if legs == "both" else {"right": right_bus}
        self.buses = {}
        for side, name in self.bus_names.items():
            bus, err = open_bus(self.recoil, name)
            if bus is None:
                self.close()
                raise SystemExit(err)
            self.buses[side] = bus
        self.joints = {i: (self.buses[SIDES[i]], CAN_IDS[i]) for i in self.active}
        self.inject = None

    def check_buses(self):
        lines, ok = [], True
        if self.legs == "right":
            want = sorted(RIGHT_IDS)
            ids = ping_ids(self.buses["right"], ids=want, timeout=0.1)
            ok = ids == want
            lines.append(f"  right = {self.bus_names['right']}: 오른다리 ID 만 핑 {want} → 응답 {ids} "
                         f"{'(6개 모두)' if ok else '(빠짐 ' + str(sorted(set(want) - set(ids))) + ')'}")
            return ok, "\n".join(lines)
        for side in ("left", "right"):
            ids = ping_ids(self.buses[side])
            role, text = classify_bus(ids)
            lines.append(f"  {side:5s} = {self.bus_names[side]}: 응답 ID {ids} → {text}")
            if role != f"{side}_leg":
                ok = False
        return ok, "\n".join(lines)

    def configure(self, kp, kd, tl):
        r = self.recoil
        for i, (bus, cid) in self.joints.items():
            bus.set_mode(cid, r.Mode.IDLE)
            time.sleep(0.001)
            bus.write_position_kp(cid, float(kp[i]))
            time.sleep(0.001)
            bus.write_position_kd(cid, float(kd[i]))
            time.sleep(0.001)
            bus.write_torque_limit(cid, float(tl[i]))
            time.sleep(0.001)
            bus.feed(cid)
            bus.set_mode(cid, r.Mode.DAMPING)

    def set_mode_all(self, mode):
        r = self.recoil
        m = {MODE_IDLE: r.Mode.IDLE, MODE_DAMPING: r.Mode.DAMPING, MODE_POSITION: r.Mode.POSITION}[mode]
        for bus, cid in self.joints.values():
            if mode == MODE_POSITION:
                bus.feed(cid)
            bus.set_mode(cid, m)
            time.sleep(0.0002)

    def _recv(self, bus, cid):
        f = bus.receive(filter_device_id=cid, timeout=0.002)
        if f is None or len(f.data) < 8:
            return np.nan, np.nan
        p, v = bus.unpack("<ff", bytes(f.data[0:8]))
        return p, v

    def exchange(self, targets_m):
        """PDO2 to every joint (left/right pairs like upstream). Returns motor-frame pos, vel (NaN = no answer)."""
        pos, vel = np.full(12, np.nan), np.full(12, np.nan)
        for k in range(6):
            pair = [i for i in (k, k + 6) if i in self.joints]
            for i in pair:
                bus, cid = self.joints[i]
                bus.transmit_pdo_2(cid, float(targets_m[i]), 0.0)
            for i in pair:
                bus, cid = self.joints[i]
                pos[i], vel[i] = self._recv(bus, cid)
        return pos, vel

    def advance(self, dt):
        pass

    def close(self):
        for b in self.buses.values():
            try:
                b.stop()
            except Exception:  # noqa: BLE001
                pass


class SimBackend:
    """MuJoCo biped that behaves like the motors: per-joint mode, on-motor PD in the motor frame."""
    name = "sim"

    def __init__(self, args, offsets, default_q, physics_dt):
        import mujoco
        sys.path.insert(0, os.path.join(HERE, ".."))
        from sim_fixed_cmd import DEFAULT_MJCF, load_model
        self.mj = mujoco
        self.m = load_model(args.mjcf or DEFAULT_MJCF)
        self.m.opt.timestep = physics_dt
        self.d = mujoco.MjData(self.m)
        names = [self.m.actuator(i).name for i in range(self.m.nu)]
        assert names == JOINT_NAMES, names
        self.offsets = offsets
        self.active = LEG_SETS[args.legs]
        self.substeps = int(round(CONTROL_DT / physics_dt))
        self.mode = [MODE_IDLE] * 12
        self.kp = np.zeros(12)
        self.kd = np.zeros(12)
        self.tl = np.zeros(12)
        self.target_m = np.zeros(12)
        self.hang = not args.floor
        self.t = 0.0
        self.inject = None  # (kind, time)
        self.imu_frozen = None
        self.imu_adr = self.m.sensor("frame_pos").adr[0]
        sd = 3 * self.m.nu
        self.sd = sd

        self.d.qpos[3:7] = [1, 0, 0, 0]
        if self.hang:
            self.d.qpos[7:] = 0.0                      # limp legs hang straight
            self.d.qpos[0:3] = 0.0
            mujoco.mj_kinematics(self.m, self.d)
            low = min(self._foot_bottom(s) for s in ("left", "right"))
            self.pin_pos = np.array([0.0, 0.0, args.hang_height - low])
        else:
            self.d.qpos[7:] = default_q                # standing on the floor, held until 't'
            self.pin_pos = np.array([0.0, 0.0, 0.0])
        self.pinned = True
        self.d.qpos[0:3] = self.pin_pos
        mujoco.mj_forward(self.m, self.d)

        self.viewer = None
        if args.viewer:
            import mujoco.viewer
            self.viewer = mujoco.viewer.launch_passive(self.m, self.d)
        self.renderer = self.writer = None
        if args.video:
            import imageio
            w, h = 960, 544
            self.m.vis.global_.offwidth = max(self.m.vis.global_.offwidth, w)
            self.m.vis.global_.offheight = max(self.m.vis.global_.offheight, h)
            self.renderer = mujoco.Renderer(self.m, height=h, width=w)
            self.cam = mujoco.MjvCamera()
            self.cam.type = mujoco.mjtCamera.mjCAMERA_TRACKING
            self.cam.trackbodyid = self.m.body("base").id
            self.cam.distance, self.cam.azimuth, self.cam.elevation = 1.8, 135.0, -10.0
            os.makedirs(os.path.dirname(os.path.abspath(args.video)), exist_ok=True)
            self.writer = imageio.get_writer(args.video, fps=25, codec="libx264", quality=8)
            self.frame_every = 4
            self.n_ticks = 0

    def _foot_bottom(self, side):
        b = self.m.body(f"leg_{side}_ankle_roll").id
        lows = []
        for g in range(self.m.ngeom):
            if self.m.geom_bodyid[g] == b and self.m.geom_contype[g]:
                R = self.d.geom_xmat[g].reshape(3, 3)
                lows.append(self.d.geom_xpos[g][2] - np.abs(R[2, :]) @ self.m.geom_size[g])
        return min(lows)

    # ---- motor-like interface
    def check_buses(self):
        return True, "  sim backend (버스 확인 생략)"

    def configure(self, kp, kd, tl):
        self.kp, self.kd, self.tl = np.array(kp, float), np.array(kd, float), np.array(tl, float)
        self.mode = [MODE_DAMPING if i in self.active else MODE_IDLE for i in range(12)]

    def set_mode_all(self, mode):
        for i in self.active:
            self.mode[i] = mode

    def _raw(self):
        q = self.d.qpos[7:].copy()
        dq = self.d.qvel[6:].copy()
        return joint_to_motor(q, self.offsets), dq * AXIS_SIGNS

    def exchange(self, targets_m):
        self.target_m = np.array(targets_m, float)
        pos, vel = self._raw()
        if self.inject and self.inject[0] == "noresp" and self.t >= self.inject[1]:
            pos[3], vel[3] = np.nan, np.nan
        return pos, vel

    def release_base(self):
        if not self.hang:
            self.pinned = False

    def advance(self, dt):
        for _ in range(self.substeps):
            raw, raw_v = self._raw()
            tau_m = np.zeros(12)
            for i in range(12):
                if self.mode[i] == MODE_POSITION:
                    tau_m[i] = self.kp[i] * (self.target_m[i] - raw[i]) - self.kd[i] * raw_v[i]
                elif self.mode[i] == MODE_DAMPING:
                    tau_m[i] = -self.kd[i] * raw_v[i]
            tau_m = np.clip(tau_m, -self.tl, self.tl)
            self.d.ctrl[:] = tau_m * AXIS_SIGNS
            if self.pinned:
                self.d.qpos[0:3] = self.pin_pos
                self.d.qpos[3:7] = [1, 0, 0, 0]
                self.d.qvel[0:6] = 0
            self.mj.mj_step(self.m, self.d)
        self.t += dt
        if self.viewer is not None:
            self.viewer.sync()
        if self.writer is not None:
            if self.n_ticks % self.frame_every == 0:
                self.renderer.update_scene(self.d, camera=self.cam)
                self.writer.append_data(self.renderer.render())
            self.n_ticks += 1

    # ---- IMU from the MuJoCo sensors (body frame)
    def imu_read(self):
        q = self.d.sensordata[self.sd:self.sd + 4].copy()
        w = self.d.sensordata[self.sd + 4:self.sd + 7].copy()
        if self.inject and self.inject[0] == "imufreeze" and self.t >= self.inject[1]:
            if self.imu_frozen is None:
                self.imu_frozen = (q, w, self.t)
            return self.imu_frozen
        return q, w, self.t  # timestamps in sim time (works with --fast)

    def imu_height(self):
        return float(self.d.sensordata[self.imu_adr + 2])

    def base_xy(self):
        return self.d.qpos[0:2].copy()

    def close(self):
        if self.writer is not None:
            self.writer.close()
        if self.viewer is not None:
            self.viewer.close()


class SimImu:
    kind = "sim"

    def __init__(self, backend):
        self.b = backend

    def read(self):
        return self.b.imu_read()

    def stop(self):
        pass


# =============================================================== key input
class Keys:
    def __init__(self, script):
        self.events = []
        if script:
            for item in script.split(","):
                k, t = item.strip().split("@")
                self.events.append((float(t), {"space": " ", "sp": " "}.get(k, k)))
            self.events.sort()
        self.tty = sys.stdin.isatty()
        self.old = None
        if self.tty:
            self.old = termios.tcgetattr(sys.stdin)
            tty.setcbreak(sys.stdin.fileno())

    def poll(self, t):
        out = []
        while self.events and self.events[0][0] <= t + 1e-9:
            out.append(self.events.pop(0)[1])
        if self.tty:
            while select.select([sys.stdin], [], [], 0)[0]:
                c = sys.stdin.read(1)
                if not c:
                    break
                out.append(c)
        return out

    def restore(self):
        if self.old is not None:
            termios.tcsetattr(sys.stdin, termios.TCSADRAIN, self.old)
            self.old = None


# =============================================================== runner
class Runner:
    def __init__(self, args):
        self.args = args
        self.policy = Policy(args.config, args.policy)
        cfg = self.policy.cfg
        self.default_q = self.policy.default_q
        self.kp = np.array(cfg["joint_kp"], float) * np.ones(12) if args.kp is None else np.full(12, args.kp)
        self.kd = np.array(cfg["joint_kd"], float) * np.ones(12) if args.kd is None else np.full(12, args.kd)
        self.tl = np.full(12, args.torque_limit)
        self.lo = JOINT_RANGES[:, 0] + args.range_margin
        self.hi = JOINT_RANGES[:, 1] - args.range_margin
        self.steps_per_policy = int(round(self.policy.policy_dt / CONTROL_DT))
        self.active = LEG_SETS[args.legs]
        self.inactive = [i for i in range(12) if i not in self.active]
        self.replay = None
        if args.right_source == "replay":
            self.replay = load_gaits(args.gait_dir)
            if not self.replay:
                raise SystemExit(f"재생할 궤적이 없다: {args.gait_dir}/right_gait_<vx>.csv (tools/make_right_gait.py)")
            print("재생 궤적: " + ", ".join(f"vx {v:.2f} ({len(g)} 스텝 = {len(g) * self.policy.policy_dt:.2f}s)"
                                         for v, g in sorted(self.replay.items())))
        self.rep_vx, self.rep_idx, self.rep_steps = None, 0, 0

        offs = load_calibration(args.calibration)
        if args.backend == "can":
            if offs is None:
                raise SystemExit(f"캘리브레이션 파일이 없다: {args.calibration}  (calibrate_legs.py 를 먼저)")
        elif offs is None:
            offs = np.zeros(12)
        self.offsets = offs

        if args.backend == "can" and not args.fake_imu and not args.imu_port:
            raise SystemExit("IMU 를 정해야 한다: --imu-port/--imu-baud 또는 --fake-imu")
        if args.backend == "can":
            if args.legs == "right":
                if not args.right_bus:
                    raise SystemExit("--legs right 는 --right-bus 가 필요하다 (기본값 없음)")
            elif not args.left_bus or not args.right_bus:
                raise SystemExit("--backend can 은 --left-bus 와 --right-bus 가 필요하다 (기본값 없음)")
            self.backend = CanBackend(args.left_bus, args.right_bus, args.legs)
        else:
            self.backend = SimBackend(args, offs, self.default_q, float(cfg.get("physics_dt", 0.0005)))
        if args.inject:
            kind, t = args.inject.split("@")
            self.backend.inject = (kind, float(t))

        if args.fake_imu:
            self.imu = FakeImu()
        elif args.imu_port:
            self.imu = SerialImuSource(args.imu_port, args.imu_baud, args.remap)
        elif args.backend == "sim":
            self.imu = SimImu(self.backend)
        else:
            raise SystemExit("IMU 를 정해야 한다: --imu-port/--imu-baud 또는 --fake-imu")

        self.key_speeds = {str(i): float(v) for i, v in enumerate(args.key_speeds.split(","))}
        self.state = ST_DAMPING
        self.cmd = np.array([args.vx, args.vy, args.wz], dtype=np.float64)
        self.q = np.full(12, np.nan)
        self.dq = np.zeros(12)
        self.q_valid = np.zeros(12)       # last valid joint pos (policy frame)
        self.miss = np.zeros(12, int)
        self.target = np.zeros(12)        # joint-frame target sent this tick
        self.policy_target = self.default_q.copy()
        self.seg_a = self.seg_b = self.default_q.copy()
        self.seg_k = 0
        self.tick_in_state = 0
        self.init_start = None
        self.clamp_count = 0
        self.faults = []
        self.t = 0.0
        self.max_track = 0.0
        self.running_start_xy = None
        self.run_end_xy = None
        self.run_time = 0.0
        self.sim_fell_at = None

        os.makedirs(args.log_dir, exist_ok=True)
        stamp = time.strftime("%Y%m%d_%H%M%S")
        self.log_path = os.path.join(args.log_dir, f"run_{stamp}_{args.backend}.csv")
        self.log_f = open(self.log_path, "w", newline="")
        self.log = csv.writer(self.log_f)
        self.log.writerow(["t", "state", "cmd_vx", "cmd_vy", "cmd_wz"]
                          + [f"obs{i}" for i in range(self.policy.nobs)]
                          + [f"act_{n}" for n in SHORT_NAMES] + [f"tgt_{n}" for n in SHORT_NAMES]
                          + [f"meas_{n}" for n in SHORT_NAMES])

    # ---- helpers
    def imu_now(self):
        """Clock that matches the IMU timestamps: sim time for the MuJoCo IMU, wall clock otherwise."""
        return self.backend.t if self.imu.kind == "sim" else time.perf_counter()

    def say(self, msg):
        print(f"\r[{self.t:7.2f}s] {msg}", flush=True)

    def to_damping(self, reason):
        if self.state == ST_RUNNING and isinstance(self.backend, SimBackend):
            self.run_end_xy = self.backend.base_xy()
            self.run_time += self.tick_in_state * CONTROL_DT
        if self.state != ST_DAMPING:
            self.backend.set_mode_all(MODE_DAMPING)
        self.state = ST_DAMPING
        self.tick_in_state = 0
        self.say(f"DAMPING ← {reason}")

    def fault(self, reason):
        self.faults.append((self.t, reason))
        self.to_damping(f"[안전장치] {reason}")

    def handle_key(self, k):
        if k in (" ", "q"):
            self.to_damping("키 입력")
        elif k == "r":
            if self.state not in (ST_DAMPING, ST_READY):
                self.say("r: DAMPING/READY 에서만 된다")
                return
            if np.isnan(self.q).any():
                bad = [SHORT_NAMES[i] for i in range(12) if np.isnan(self.q[i])]
                self.say(f"r 거부: 위치를 못 읽은 관절 {bad}")
                return
            self.init_start = self.q.copy()
            self.backend.set_mode_all(MODE_POSITION)
            self.state, self.tick_in_state = ST_INIT, 0
            self.say("INIT: 기본 자세로 4초 보간")
        elif k == "t":
            if self.state != ST_READY:
                self.say("t: r 보간이 끝난(READY) 뒤에만 된다")
                return
            self.policy.reset()
            self.rep_vx, self.rep_idx, self.rep_steps = None, 0, 0
            self.policy_target = self.target.copy()
            self.seg_a = self.seg_b = self.target.copy()
            self.seg_k = self.steps_per_policy
            self.state, self.tick_in_state = ST_RUNNING, 0
            if hasattr(self.backend, "release_base"):
                self.backend.release_base()
                self.running_start_xy = self.backend.base_xy()
            self.say(f"RUNNING: 정책 실행, cmd=({self.cmd[0]:.2f},{self.cmd[1]:.2f},{self.cmd[2]:.2f})")
        elif k in self.key_speeds:
            self.cmd[:] = [self.key_speeds[k], 0.0, 0.0]
            self.say(f"명령 vx={self.cmd[0]:.2f}")
        elif k == "quit":
            raise KeyboardInterrupt

    def compute_target(self, quat, gyro):
        a = self.args
        if self.state == ST_DAMPING:
            return np.where(np.isnan(self.q), self.q_valid, self.q)
        if self.state == ST_INIT:
            p = min(1.0, (self.tick_in_state + 1) * CONTROL_DT / INIT_SEC)
            tgt = self.init_start * (1 - p) + self.default_q * p
            if p >= 1.0:
                self.state, self.tick_in_state = ST_READY, 0
                self.say("READY: 기본 자세 도착 (t 로 정책 실행)")
            return tgt
        if self.state == ST_READY:
            return self.default_q.copy()
        # RUNNING
        if self.seg_k >= self.steps_per_policy:
            if self.replay is not None:
                raw_tgt = self.replay_target()
            else:
                raw_tgt = self.policy.step(self.cmd, gyro, quat, self.q_valid, self.dq)
                if a.left_prev_action == "zero" and self.inactive:
                    self.policy.prev_actions[self.inactive] = 0.0
            raw_tgt[self.inactive] = self.default_q[self.inactive]
            delta = raw_tgt - self.policy_target
            lim = np.clip(delta, -a.max_step, a.max_step)
            n = int(np.sum(np.abs(delta - lim) > 1e-9))
            if n:
                self.clamp_count += n
            self.policy_target = self.policy_target + lim
            self.seg_a, self.seg_b, self.seg_k = self.target.copy(), self.policy_target.copy(), 0
        self.seg_k += 1
        if a.interp == "hold":
            return self.seg_b.copy()
        return self.seg_a + (self.seg_b - self.seg_a) * (self.seg_k / self.steps_per_policy)

    def replay_target(self):
        """Next recorded right-leg target (policy rate). Starts at the phase closest to the default pose and
        fades in over REPLAY_RAMP_SEC; a number key switches to the recording with the nearest vx (same phase)."""
        vx = min(self.replay, key=lambda v: abs(v - self.cmd[0]))
        seq = self.replay[vx]
        d_r = self.default_q[6:12]
        if self.rep_vx is None:
            self.rep_idx = int(np.argmin(np.linalg.norm(seq - d_r, axis=1)))
        elif vx != self.rep_vx:
            self.rep_idx = int(round(self.rep_idx / len(self.replay[self.rep_vx]) * len(seq))) % len(seq)
            self.say(f"재생 궤적 vx {vx:.2f} 로 바꿈")
        else:
            self.rep_idx = (self.rep_idx + 1) % len(seq)
        self.rep_vx = vx
        w = min(1.0, self.rep_steps * self.policy.policy_dt / REPLAY_RAMP_SEC)
        self.rep_steps += 1
        tgt = self.default_q.copy()
        tgt[6:12] = d_r + w * (seq[self.rep_idx] - d_r)
        return tgt

    # ---- main
    def run(self):
        a = self.args
        ok, text = self.backend.check_buses()
        print("버스 확인:\n" + text)
        if not ok:
            raise SystemExit("다리 버스 판정이 맞지 않아 종료한다. (ping_legs.py 로 확인)")

        # wait for the IMU (real serial only)
        if self.imu.kind == "serial":
            t0 = time.perf_counter()
            while time.perf_counter() - t0 < 1.5:
                if self.imu.read()[2] > t0:
                    break
                time.sleep(0.02)
            else:
                raise SystemExit("IMU 값이 들어오지 않는다 (imu_check.py 로 확인, 또는 --fake-imu)")

        print(f"\n정책: {self.policy.path}")
        print(f"kp {self.kp[0]:g}  kd {self.kd[0]:g}  토크제한 {self.tl[0]:g} Nm  max-step {a.max_step} rad  "
              f"보간 {a.interp}  IMU {self.imu.kind}{' remap ' + a.remap if a.remap else ''}")
        print(f"다리: {a.legs}  오른다리 목표: {a.right_source}"
              + (f"  (왼다리 입력은 기본 자세·속도 0, 이전 행동 {a.left_prev_action})" if a.legs == "right" else ""))
        print(f"캘리브레이션: {a.calibration if a.backend == 'can' or os.path.exists(a.calibration) else '없음(0)'}")
        if a.backend == "can":
            if a.legs == "right":
                print("\n[legs-only-confirm] 오른다리 모터 6개(ID 2,4,6,8,12,14)에만 kp/kd/토크제한을 쓰고 DAMPING 으로 바꾼다.")
                print(f"  오른다리 버스 {a.right_bus}. 왼다리 ID 로는 아무것도 보내지 않는다.")
            else:
                print("\n[legs-only-confirm] 다리 모터 12개에 kp/kd/토크제한을 쓰고 DAMPING 으로 바꾼다.")
                print(f"  왼다리 버스 {a.left_bus}, 오른다리 버스 {a.right_bus}")
            print("  팔 어댑터는 뽑았는가? 로봇은 거치대에 매달려 발이 떠 있는가?")
            ans = input("  계속하려면 y: ").strip()
            if ans != "y":
                raise SystemExit("취소")

        keys = None
        try:
            self.backend.configure(self.kp, self.kd, self.tl)
            print("모터 설정 완료 → DAMPING.  키: r 기본자세 / t 정책 / space,q 정지 / 0-5 속도 / Ctrl+C 종료\n")
            keys = Keys(a.script)
            next_t = time.perf_counter()
            last_status = -1.0
            while True:
                for k in keys.poll(self.t):
                    self.handle_key(k)
                quat, gyro, imu_last = self.imu.read()

                self.target = self.compute_target(quat, gyro)
                if self.state != ST_DAMPING:
                    self.target = np.clip(self.target, self.lo, self.hi)
                    pre = self.target
                else:
                    pre = None
                pos_m, vel_m = self.backend.exchange(joint_to_motor(self.target, self.offsets))
                q = motor_to_joint(pos_m, self.offsets)
                dq = vel_m * AXIS_SIGNS
                q[self.inactive] = self.default_q[self.inactive]     # --legs right: left leg = default pose
                dq[self.inactive] = 0.0
                miss = np.isnan(q)
                self.miss = np.where(miss, self.miss + 1, 0)
                self.q = q
                self.q_valid = np.where(miss, self.q_valid, q)
                self.dq = np.where(miss, self.dq, dq)

                # ---- safety checks
                if self.state != ST_DAMPING:
                    if (self.miss >= a.max_miss).any():
                        bad = [f"{SHORT_NAMES[i]}(id{CAN_IDS[i]})" for i in range(12) if self.miss[i] >= a.max_miss]
                        self.fault(f"모터 응답 없음 {a.max_miss}회 연속: {bad}")
                    elif pre is not None:
                        err = np.abs(self.q_valid - pre)
                        self.max_track = max(self.max_track, float(err.max()))
                        if err.max() > a.track_limit:
                            i = int(err.argmax())
                            self.fault(f"추종 오차 {err[i]:.2f} rad > {a.track_limit}: {SHORT_NAMES[i]} "
                                       f"(목표 {pre[i]:+.2f}, 측정 {self.q_valid[i]:+.2f})")
                        elif self.imu.kind != "fake" and self.imu_now() - imu_last > a.imu_stale:
                            self.fault(f"IMU 값이 {a.imu_stale}s 넘게 안 바뀜")
                elif (self.miss == a.max_miss).any():
                    self.say(f"경고: 응답 없는 모터 {[SHORT_NAMES[i] for i in range(12) if self.miss[i] == a.max_miss]}")

                self.log.writerow([f"{self.t:.3f}", self.state, *np.round(self.cmd, 3),
                                   *np.round(self.policy.last_obs, 4), *np.round(self.policy.last_raw, 4),
                                   *np.round(self.target, 4), *np.round(self.q, 4)])

                if (isinstance(self.backend, SimBackend) and not self.backend.hang and self.state == ST_RUNNING
                        and self.sim_fell_at is None and self.backend.imu_height() < 0.35):
                    self.sim_fell_at = self.t
                    self.say("[SIM] 정책 실행 중 넘어짐")

                if self.t - last_status >= 1.0 - 1e-6:
                    last_status = self.t
                    extra = ""
                    if isinstance(self.backend, SimBackend):
                        extra = f" imu_z={self.backend.imu_height():.2f}"
                        if self.backend.imu_height() < 0.35 and not self.backend.hang:
                            extra += " [SIM 넘어짐]"
                    print(f"\r[{self.t:7.2f}s] {self.state:8s} cmd=({self.cmd[0]:.2f},{self.cmd[1]:.2f},"
                          f"{self.cmd[2]:.2f}) 최대추종오차={self.max_track:.2f} max-step제한={self.clamp_count}"
                          f"{extra}", flush=True)

                self.backend.advance(CONTROL_DT)
                self.t += CONTROL_DT
                self.tick_in_state += 1
                if a.backend == "can" or not a.fast:
                    next_t += CONTROL_DT
                    sl = next_t - time.perf_counter()
                    if sl > 0:
                        time.sleep(sl)
                    elif sl < -0.1:
                        next_t = time.perf_counter()
        except KeyboardInterrupt:
            print("\n종료: DAMPING → 2초 → IDLE")
        finally:
            if keys is not None:
                keys.restore()
            self.shutdown()

    def shutdown(self):
        try:
            if self.state != ST_DAMPING:
                self.to_damping("종료")
            self.backend.set_mode_all(MODE_DAMPING)
            t_end = time.perf_counter() + 2.0
            while time.perf_counter() < t_end:
                pos_m, _ = self.backend.exchange(joint_to_motor(self.q_valid, self.offsets))
                self.backend.advance(CONTROL_DT)
                if self.args.backend == "can" or not self.args.fast:
                    time.sleep(CONTROL_DT)
            self.backend.set_mode_all(MODE_IDLE)
        except Exception as e:  # noqa: BLE001
            print(f"shutdown error: {e}")
        finally:
            summary = ""
            if isinstance(self.backend, SimBackend) and not self.backend.hang and self.running_start_xy is not None:
                end = self.run_end_xy if self.run_end_xy is not None else self.backend.base_xy()
                d = end - self.running_start_xy
                fell = "없음" if self.sim_fell_at is None else f"{self.sim_fell_at:.2f}s 에 넘어짐"
                summary = (f"  sim(floor): 정책 실행 {self.run_time:.1f}s 동안 이동 x={d[0]:+.2f} y={d[1]:+.2f} m, "
                           f"정책 실행 중 넘어짐: {fell}")
            self.backend.close()
            self.imu.stop()
            self.log_f.close()
            print(f"IDLE, 버스 닫음. 로그: {self.log_path}")
            print(f"  안전장치 발동: {self.faults or '없음'}  max-step 제한 {self.clamp_count}회  "
                  f"최대 추종오차 {self.max_track:.2f} rad")
            if summary:
                print(summary)


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--backend", choices=["can", "sim"], required=True)
    ap.add_argument("--config", required=True, help="deploy yaml (policy_latest.yaml or upstream policy_biped_25hz_a.yaml)")
    ap.add_argument("--policy", default=None, help="onnx path (default: from the yaml)")
    ap.add_argument("--legs", choices=["both", "right"], default="both",
                    help="right: drive only the right leg (left leg unpowered; only --right-bus needed)")
    ap.add_argument("--right-source", choices=["policy", "replay"], default="policy",
                    help="policy: live policy, left-leg input = default pose; replay: recorded right_gait_<vx>.csv")
    ap.add_argument("--gait-dir", default=HERE, help="where right_gait_<vx>.csv are (replay)")
    ap.add_argument("--left-prev-action", choices=["policy", "zero"], default="policy",
                    help="--legs right: left part of the previous-action input (policy's own output, or 0)")
    ap.add_argument("--left-bus", default=None)
    ap.add_argument("--right-bus", default=None)
    ap.add_argument("--calibration", default=os.path.join(HERE, "calibration.yaml"))
    ap.add_argument("--imu-port", default=None)
    ap.add_argument("--imu-baud", type=int, default=None)
    ap.add_argument("--remap", default=None)
    ap.add_argument("--fake-imu", action="store_true")
    ap.add_argument("--vx", type=float, default=0.25)
    ap.add_argument("--vy", type=float, default=0.0)
    ap.add_argument("--wz", type=float, default=0.0)
    ap.add_argument("--key-speeds", default="0,0.15,0.25,0.35,0.5,0.6", help="vx for number keys 0,1,2,...")
    ap.add_argument("--torque-limit", type=float, default=4.0)
    ap.add_argument("--kp", type=float, default=None, help="override yaml kp")
    ap.add_argument("--kd", type=float, default=None, help="override yaml kd")
    ap.add_argument("--max-step", type=float, default=0.15, help="max target change per policy step [rad]")
    ap.add_argument("--range-margin", type=float, default=0.05)
    ap.add_argument("--track-limit", type=float, default=0.8)
    ap.add_argument("--max-miss", type=int, default=10)
    ap.add_argument("--imu-stale", type=float, default=0.2)
    ap.add_argument("--interp", choices=["linear", "hold"], default="linear")
    ap.add_argument("--script", default=None, help='timed keys, e.g. "r@0,t@5,2@8,space@20,quit@22"')
    ap.add_argument("--log-dir", default=os.path.join(HERE, "logs"))
    # sim only
    ap.add_argument("--hang", action="store_true", help="sim: base fixed in the air (default)")
    ap.add_argument("--floor", action="store_true", help="sim: on the floor, base held until t")
    ap.add_argument("--hang-height", type=float, default=0.10, help="sim: foot clearance when hanging [m]")
    ap.add_argument("--mjcf", default=None)
    ap.add_argument("--viewer", action="store_true")
    ap.add_argument("--video", default=None)
    ap.add_argument("--fast", action="store_true", help="sim: do not wait for real time")
    ap.add_argument("--inject", default=None, help="sim test: noresp@T or imufreeze@T")
    args = ap.parse_args()
    if args.hang and args.floor:
        ap.error("--hang 과 --floor 는 하나만")
    if args.backend == "can" and (args.floor or args.hang or args.fast or args.inject or args.video):
        ap.error("--hang/--floor/--fast/--inject/--video 는 sim 전용")
    if args.imu_port and args.imu_baud is None:
        ap.error("--imu-port 를 쓰면 --imu-baud 도 준다")
    Runner(args).run()


if __name__ == "__main__":
    main()
