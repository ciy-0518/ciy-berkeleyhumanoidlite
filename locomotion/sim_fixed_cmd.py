#!/usr/bin/env python3
"""MuJoCo sim2sim for the Berkeley Humanoid Lite biped policy, with a fixed velocity command.

Re-implements the upstream scripts/sim2sim/play_mujoco.py loop
(berkeley_humanoid_lite/environments/mujoco.py::MujocoSimulator +
berkeley_humanoid_lite_lowlevel/policy/rl_controller.py::RlController)
with numpy only, so it runs without torch, omegaconf or a gamepad.

Differences from upstream (on purpose):
  * the command comes from --vx/--vy/--wz (no gamepad); vy is NOT halved
    (upstream halves the gamepad's vy axis before sending it).
  * the command is (vx, vy, wz) for --walk-sec seconds, then (0, 0, 0) for --stand-sec.
  * --headless runs as fast as possible; --video writes an mp4 via offscreen rendering.
  * the MJCF path is given explicitly (upstream hard-codes data/mjcf/, which no longer
    matches the assets submodule layout).

Nothing here talks to CAN or to motors.

Example:
  ~/venvs/bhl_loco/bin/python locomotion/sim_fixed_cmd.py \
      --config locomotion/policy/biped_20260328/policy_latest.yaml --vx 0.3
"""

import argparse
import os
import time

import numpy as np
import onnxruntime as ort
import yaml
import mujoco
import mujoco.viewer

HERE = os.path.dirname(os.path.abspath(__file__))
DEFAULT_MJCF = os.path.expanduser(
    "~/code_workspace/bhl_upstream/source/berkeley_humanoid_lite_assets/data/robots/"
    "berkeley_humanoid/berkeley_humanoid_lite/mjcf/bhl_biped_scene.xml")


def quat_rotate_inverse(q, v):
    """Same formula as upstream RlController.quat_rotate_inverse (q = [w, x, y, z])."""
    q_w, q_vec = q[0], q[1:4]
    a = v * (2.0 * q_w ** 2 - 1.0)
    b = np.cross(q_vec, v) * q_w * 2.0
    c = q_vec * np.dot(q_vec, v) * 2.0
    return a - b + c


def resolve_policy_path(cfg_path, policy_path):
    if os.path.isabs(policy_path) and os.path.exists(policy_path):
        return policy_path
    for base in (os.path.dirname(os.path.abspath(cfg_path)), os.getcwd()):
        p = os.path.join(base, policy_path)
        if os.path.exists(p):
            return p
    # fall back: policy.onnx next to the yaml
    p = os.path.join(os.path.dirname(os.path.abspath(cfg_path)), os.path.basename(policy_path))
    if os.path.exists(p):
        return p
    raise FileNotFoundError(f"policy not found: {policy_path}")


def load_model(mjcf_path):
    """Load the MJCF, redirecting meshes to <robot>/meshes/.

    The assets submodule MJCF references 'assets/merged/<name>.stl' but the STL files
    live in '<robot>/meshes/<name>.stl'. We patch the paths in memory (no file edits).
    """
    spec = mujoco.MjSpec.from_file(mjcf_path)
    mesh_dir = os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(mjcf_path))), "meshes")
    if os.path.isdir(mesh_dir):
        spec.meshdir = mesh_dir
        for m in spec.meshes:
            m.file = os.path.basename(m.file)
    return spec.compile()


class OnnxPolicy:
    def __init__(self, path):
        self.sess = ort.InferenceSession(path, providers=["CPUExecutionProvider"])
        self.key = self.sess.get_inputs()[0].name

    def __call__(self, obs):
        return np.asarray(self.sess.run(None, {self.key: obs})[0])


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--config", required=True)
    ap.add_argument("--policy", default=None, help="override policy_checkpoint_path (.onnx)")
    ap.add_argument("--mjcf", default=DEFAULT_MJCF)
    ap.add_argument("--vx", type=float, default=0.3)
    ap.add_argument("--vy", type=float, default=0.0)
    ap.add_argument("--wz", type=float, default=0.0)
    ap.add_argument("--walk-sec", type=float, default=15.0)
    ap.add_argument("--stand-sec", type=float, default=5.0)
    ap.add_argument("--headless", action="store_true", help="no viewer, run faster than real time")
    ap.add_argument("--video", default=None, help="write mp4 here (offscreen render)")
    ap.add_argument("--video-size", default="960x544")
    ap.add_argument("--log", default=None, help="write per-step csv here")
    args = ap.parse_args()

    with open(args.config) as f:
        cfg = yaml.safe_load(f)

    nj = cfg["num_joints"]
    na = cfg["num_actions"]
    nobs = cfg["num_observations"]
    hist = cfg.get("history_length", 0) or 0
    act_idx = np.array(cfg["action_indices"], dtype=int)
    default_q = np.array(cfg["default_joint_positions"], dtype=np.float32)
    default_q_act = default_q if na == nj else default_q[10:]
    kp = np.array(cfg["joint_kp"], dtype=np.float64) * np.ones(nj)
    kd = np.array(cfg["joint_kd"], dtype=np.float64) * np.ones(nj)
    eff = np.array(cfg["effort_limits"], dtype=np.float64)
    a_lo, a_hi = cfg["action_limit_lower"], cfg["action_limit_upper"]
    a_scale = cfg["action_scale"]
    policy_dt, physics_dt = cfg["policy_dt"], cfg["physics_dt"]
    substeps = int(round(policy_dt / physics_dt))
    assert nj == 12, "this wrapper is for the 12-joint biped model"

    policy_path = resolve_policy_path(args.config, args.policy or cfg["policy_checkpoint_path"])
    policy = OnnxPolicy(policy_path)

    model = load_model(args.mjcf)
    model.opt.timestep = physics_dt
    data = mujoco.MjData(model)
    # model joint order must match the config joint order
    mj_names = [model.actuator(i).name for i in range(model.nu)]
    if mj_names != list(cfg["joints"]):
        raise RuntimeError(f"joint order mismatch\nmjcf: {mj_names}\ncfg : {cfg['joints']}")

    sd = 3 * model.nu  # sensordata: pos(nu) vel(nu) torque(nu) | quat(4) gyro(3) acc(3) pos(3) linvel(3)
    imu_pos_adr = model.sensor("frame_pos").adr[0]

    def joint_pos():
        return data.sensordata[0:nj].copy()

    def joint_vel():
        return data.sensordata[nj:2 * nj].copy()

    def base_quat():
        return data.sensordata[sd:sd + 4].copy()

    def base_angvel():
        return data.sensordata[sd + 4:sd + 7].copy()

    # reset (upstream MujocoSimulator.reset)
    data.qpos[0:3] = cfg["default_base_position"]
    data.qpos[3:7] = [1.0, 0.0, 0.0, 0.0]
    data.qpos[7:] = default_q
    data.qvel[:] = 0
    mujoco.mj_forward(model, data)

    gravity = np.array([0.0, 0.0, -1.0], dtype=np.float32)
    obs_buf = np.zeros((1, nobs * (hist + 1)), dtype=np.float32)
    prev_actions = np.zeros(na, dtype=np.float32)

    print(f"policy: {policy_path}")
    print(f"mjcf  : {args.mjcf}")
    print(f"policy {1/policy_dt:.0f} Hz, physics {1/physics_dt:.0f} Hz, substeps {substeps}")
    print(f"command ({args.vx}, {args.vy}, {args.wz}) for {args.walk_sec}s, then (0,0,0) for {args.stand_sec}s")

    viewer = None
    if not args.headless:
        viewer = mujoco.viewer.launch_passive(model, data)

    renderer = writer = cam = None
    if args.video:
        import imageio
        w, h = (int(x) for x in args.video_size.split("x"))
        model.vis.global_.offwidth = max(model.vis.global_.offwidth, w)
        model.vis.global_.offheight = max(model.vis.global_.offheight, h)
        renderer = mujoco.Renderer(model, height=h, width=w)
        cam = mujoco.MjvCamera()
        cam.type = mujoco.mjtCamera.mjCAMERA_TRACKING
        cam.trackbodyid = model.body("base").id
        cam.distance, cam.azimuth, cam.elevation = 2.0, 135.0, -15.0
        os.makedirs(os.path.dirname(os.path.abspath(args.video)), exist_ok=True)
        writer = imageio.get_writer(args.video, fps=round(1 / policy_dt), codec="libx264", quality=8)

    log_rows = []
    n_steps = int(round((args.walk_sec + args.stand_sec) / policy_dt))
    start_xy = data.qpos[0:2].copy()
    fell_at = None
    xy_at_stop = None
    t_wall0 = time.perf_counter()

    for k in range(n_steps):
        t = k * policy_dt
        walking = t < args.walk_sec
        cmd = np.array([args.vx, args.vy, args.wz] if walking else [0.0, 0.0, 0.0], dtype=np.float32)
        if not walking and xy_at_stop is None:
            xy_at_stop = data.qpos[0:2].copy()

        # --- observation (upstream RlController.update) ---
        q = joint_pos()[act_idx].astype(np.float32) - default_q_act
        dq = joint_vel()[act_idx].astype(np.float32)
        quat = base_quat().astype(np.float32)
        proj_g = quat_rotate_inverse(quat, gravity).astype(np.float32)
        obs_buf[:] = np.concatenate([obs_buf[0, nobs:], cmd, base_angvel().astype(np.float32),
                                     proj_g, q, dq, prev_actions])
        raw = policy(obs_buf)[0]
        clipped = np.clip(raw, a_lo, a_hi).astype(np.float32)
        prev_actions[:] = clipped
        target_act = clipped * a_scale + default_q_act

        # --- physics (upstream MujocoSimulator.step/_apply_actions) ---
        step_t0 = time.perf_counter()
        target = np.zeros(nj)
        target[act_idx] = target_act
        for _ in range(substeps):
            tau = kp * (target - joint_pos()) + kd * (-joint_vel())
            data.ctrl[:] = np.clip(tau, -eff, eff)
            mujoco.mj_step(model, data)

        imu_z = data.sensordata[imu_pos_adr + 2]
        if fell_at is None and (imu_z < 0.35 or proj_g[2] > -0.5):
            fell_at = t
            print(f"[FALL] t={t:.2f}s imu_z={imu_z:.3f} proj_g_z={proj_g[2]:.2f}")

        log_rows.append([t, *cmd, *data.qpos[0:3], imu_z, *proj_g, *raw])

        if viewer is not None:
            if not viewer.is_running():
                break
            viewer.sync()
        if renderer is not None:
            renderer.update_scene(data, camera=cam)
            writer.append_data(renderer.render())
        if viewer is not None and not args.headless:
            dt_left = policy_dt - (time.perf_counter() - step_t0)
            if dt_left > 0:
                time.sleep(dt_left)

        if k % round(1 / policy_dt) == 0:
            print(f"t={t:5.1f}s cmd=({cmd[0]:.2f},{cmd[1]:.2f},{cmd[2]:.2f}) "
                  f"base_xy=({data.qpos[0]:+.2f},{data.qpos[1]:+.2f}) imu_z={imu_z:.3f} g_z={proj_g[2]:+.2f}")

    if writer is not None:
        writer.close()
    if viewer is not None:
        viewer.close()

    end_xy = data.qpos[0:2].copy()
    if xy_at_stop is None:
        xy_at_stop = end_xy
    walk_dist = xy_at_stop - start_xy
    stand_drift = np.linalg.norm(end_xy - xy_at_stop)
    print("==== summary ====")
    print(f"sim time {n_steps * policy_dt:.1f}s (wall {time.perf_counter() - t_wall0:.1f}s)")
    print(f"walk phase displacement x={walk_dist[0]:+.2f} m y={walk_dist[1]:+.2f} m "
          f"(avg vx {walk_dist[0] / max(args.walk_sec, 1e-6):+.2f} m/s, cmd {args.vx})")
    print(f"stand phase drift {stand_drift:.3f} m")
    print(f"fell: {'NO' if fell_at is None else f'YES at t={fell_at:.2f}s'}")
    if args.video:
        print(f"video: {os.path.abspath(args.video)}")

    if args.log:
        hdr = ("t,cmd_vx,cmd_vy,cmd_wz,base_x,base_y,base_z,imu_z,g_x,g_y,g_z,"
               + ",".join(f"a{i}" for i in range(na)))
        np.savetxt(args.log, np.array(log_rows), delimiter=",", header=hdr, comments="", fmt="%.5f")


if __name__ == "__main__":
    main()
