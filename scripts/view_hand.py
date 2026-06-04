"""Interactive MuJoCo viewer for the DFQ right hand.

Run inside the container:
    python3 /workspace/hand_mujoco/scripts/view_hand.py

Requires a display (DISPLAY env var + /tmp/.X11-unix mount provided by build_and_run.sh).
Press Escape or close the window to exit.
"""

import mujoco
import mujoco.viewer

MODEL_PATH = "/workspace/hand_mujoco/model/scene.xml"

model = mujoco.MjModel.from_xml_path(MODEL_PATH)
data  = mujoco.MjData(model)

print(f"Loaded: {model.nv} DOF  {model.nu} actuators  {model.neq} equality constraints")
print("Joints:")
for i in range(model.njnt):
    name = mujoco.mj_id2name(model, mujoco.mjtObj.mjOBJ_JOINT, i)
    print(f"  [{i}] {name}")

print("\nOpening viewer — press Escape to quit.")

with mujoco.viewer.launch_passive(model, data) as viewer:
    while viewer.is_running():
        mujoco.mj_step(model, data)
        viewer.sync()
