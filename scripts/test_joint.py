"""Headless smoke test — sweeps R_index_proximal_joint from 0 → 1.5 rad.

Run inside the container (no display required):
    python3 /workspace/hand_mujoco/scripts/test_joint.py

A successful run confirms:
  1. The MJCF scene loads without error.
  2. Mesh files are found at /workspace/robot_assets/meshes.
  3. The position actuator drives the joint and the qpos tracks it.
  4. The equality constraint causes R_index_intermediate_joint to follow at ~1× ratio.
"""

import mujoco
import numpy as np
import time

MODEL_PATH = "/workspace/hand_mujoco/model/scene.xml"

print("Loading model …")
model = mujoco.MjModel.from_xml_path(MODEL_PATH)
data  = mujoco.MjData(model)
mujoco.mj_resetData(model, data)

print(f"  DOF: {model.nv}  actuators: {model.nu}  equality constraints: {model.neq}")

# Locate the actuator and the two joints we want to observe
act_id      = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_ACTUATOR, "index")
jnt_prox_id = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_JOINT,    "R_index_proximal_joint")
jnt_int_id  = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_JOINT,    "R_index_intermediate_joint")

qpos_prox = model.jnt_qposadr[jnt_prox_id]
qpos_int  = model.jnt_qposadr[jnt_int_id]

print(f"\nSweeping R_index_proximal_joint (actuator '{mujoco.mj_id2name(model, mujoco.mjtObj.mjOBJ_ACTUATOR, act_id)}')")
print(f"  actuator id={act_id}  proximal qposadr={qpos_prox}  intermediate qposadr={qpos_int}")
print(f"\n{'target':>8}  {'proximal':>10}  {'intermediate':>13}  {'mimic_ratio':>12}")
print("-" * 50)

targets = np.linspace(0.0, 1.5, 16)
for target in targets:
    data.ctrl[act_id] = target
    # Step enough times for the position controller to converge (timestep default 0.002 s)
    for _ in range(100):
        mujoco.mj_step(model, data)
    prox = data.qpos[qpos_prox]
    inte = data.qpos[qpos_int]
    ratio = (inte / prox) if abs(prox) > 1e-4 else float("nan")
    print(f"{target:>8.3f}  {prox:>10.4f}  {inte:>13.4f}  {ratio:>12.3f}")
    time.sleep(0.05)

print("\nSmoke test complete.")
print("Expected: proximal tracks target, intermediate ≈ 1× proximal (mimic constraint).")
