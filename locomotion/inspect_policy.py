#!/usr/bin/env python3
"""Print the deploy yaml summary and the ONNX input/output signature of a policy.

  ~/venvs/bhl_loco/bin/python locomotion/inspect_policy.py \
      locomotion/policy/biped_20260328/policy_latest.yaml [--onnx path/to/policy.onnx]
"""
import argparse
import os

import numpy as np
import onnxruntime as ort
import yaml

ap = argparse.ArgumentParser()
ap.add_argument("config")
ap.add_argument("--onnx", default=None)
args = ap.parse_args()

with open(args.config) as f:
    cfg = yaml.safe_load(f)

print("== yaml ==")
print("policy_checkpoint_path:", cfg.get("policy_checkpoint_path"))
print("joints (order):")
for i, (n, q) in enumerate(zip(cfg["joints"], cfg["default_joint_positions"])):
    print(f"  {i:2d} {n:30s} default {q:+.3f}")
for k in ("joint_kp", "joint_kd", "effort_limits"):
    v = cfg[k]
    print(f"{k}: {sorted(set(v)) if isinstance(v, list) else v}")
for k in ("control_dt", "policy_dt", "physics_dt", "num_observations", "history_length",
          "num_actions", "action_scale", "action_limit_lower", "action_limit_upper",
          "action_indices", "command_velocity", "default_base_position"):
    print(f"{k}: {cfg.get(k)}")

onnx_path = args.onnx or os.path.join(os.path.dirname(os.path.abspath(args.config)), "policy.onnx")
print("\n== onnx ==", onnx_path)
sess = ort.InferenceSession(onnx_path, providers=["CPUExecutionProvider"])
for x in sess.get_inputs():
    print("input :", x.name, x.shape, x.type)
for y in sess.get_outputs():
    print("output:", y.name, y.shape, y.type)
inp = sess.get_inputs()[0]
out = sess.run(None, {inp.name: np.zeros((1, cfg["num_observations"] * (cfg.get("history_length", 0) + 1)),
                                         dtype=np.float32)})[0]
print("zero-obs action:", np.round(out, 3))
