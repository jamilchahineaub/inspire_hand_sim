# hand_mujoco

A **MuJoCo simulation** of the Inspire RH56 (DFQ) right dexterous hand, with a ROS 2
bridge that mirrors a teleoperated hand in real time.

It subscribes to `/hand_finger_angles` (published by
[inspire_hand_teleop](https://github.com/jamilchahineaub/inspire_hand_teleop)) and drives
the simulated hand's 6 DOF: index, middle, ring, pinky, thumb bend, thumb rotation.

Use it to develop and visualise hand teleoperation without the physical hardware.

---

## Requirements

- Docker with NVIDIA GPU support (`nvidia-container-toolkit`) for rendering
- An X server on the host (Linux desktop)
- A running [inspire_hand_teleop](https://github.com/jamilchahineaub/inspire_hand_teleop)
  pipeline publishing `/hand_finger_angles`

---

## Quick start

```bash
git clone https://github.com/jamilchahineaub/inspire_hand_sim.git
cd hand_mujoco
./build_and_run.sh          # builds the image and opens a container with GPU + X11
```

Inside the container, build the shared message package once, then run the bridge:
```bash
source /opt/ros/humble/setup.bash
cd /workspace/hand_mujoco/ros2_ws
colcon build --symlink-install --packages-select hand_perception_msgs
source install/setup.bash
python3 /workspace/hand_mujoco/scripts/mujoco_hand_ros2_bridge.py
```

A MuJoCo viewer opens and the hand follows the teleoperated hand. (After the first
build, future runs only need the two `source` lines + the `python3` command.)

---

## Layout

```
model/dfq_right_hand.xml    MuJoCo model — joints, mimic couplings, actuators
model/scene.xml             floor + lighting, includes the hand
scripts/mujoco_hand_ros2_bridge.py   subscribes /hand_finger_angles → drives the sim
scripts/view_hand.py        standalone interactive viewer (no ROS)
scripts/test_joint.py       headless single-joint smoke test
build_and_run.sh            build the image + run the container (GPU + X11 + host net)
Dockerfile                  nvidia/opengl + ROS 2 Humble + MuJoCo
```

The model was translated from the manufacturer URDF. The thumb base bodies use
`quat` (rather than `euler`) because URDF and MuJoCo use different rotation-order
conventions for compound rotations — without this the thumb is mis-oriented.

---

## License

MIT — see [LICENSE](LICENSE).
