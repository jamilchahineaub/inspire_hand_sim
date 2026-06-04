#!/usr/bin/env python3
"""MuJoCo ↔ ROS 2 bridge: visualise /hand_finger_angles in the DFQ hand viewer.

First-time setup (inside the hand_mujoco container):
    source /opt/ros/humble/setup.bash
    cd /workspace/hand_mujoco/ros2_ws
    colcon build --symlink-install --packages-select hand_perception_msgs
    source install/setup.bash

Then run this script (in the same shell, after sourcing):
    python3 /workspace/hand_mujoco/scripts/mujoco_hand_ros2_bridge.py

The bridge subscribes to /hand_finger_angles, finds the first Right-hand entry,
and drives the MuJoCo model actuators so the viewer mirrors the teleop hand.

Actuator mapping (RH56 ANGLE_SET 0–1000 → MuJoCo position ctrl):
  index      → index       ctrlrange 0.0 – 1.7 rad
  middle     → middle      ctrlrange 0.0 – 1.7 rad
  ring       → ring        ctrlrange 0.0 – 1.7 rad
  pinky      → pinky       ctrlrange 0.0 – 1.7 rad
  thumb_bend → thumb_pitch ctrlrange −0.1 – 0.6 rad
  thumb_yaw  held at thumb_yaw_rest (param, default 0.6 rad) for natural opposition
             — rotation is not recoverable from 2-D MediaPipe landmarks, so it is
             parked at a fixed, tunable resting angle rather than left at 0 (which
             sits at one extreme of travel and looks twisted/backwards).

Tune the thumb resting rotation live:
    python3 mujoco_hand_ros2_bridge.py --ros-args -p thumb_yaw_rest:=0.4
"""

import os
import sys
import pathlib
import threading

import numpy as np
import mujoco
import mujoco.viewer
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data

# ---------------------------------------------------------------------------
# Actuator mapping: field_name → (actuator_name, ctrl_min, ctrl_max)
# ctrl = ctrl_min + (cmd / 1000.0) * (ctrl_max - ctrl_min)
# ---------------------------------------------------------------------------
_ACTUATOR_MAP = {
    'index':      ('index',       0.0,  1.7),
    'middle':     ('middle',      0.0,  1.7),
    'ring':       ('ring',        0.0,  1.7),
    'pinky':      ('pinky',       0.0,  1.7),
    'thumb_bend': ('thumb_pitch', -0.1, 0.6),
    'thumb_rot':  ('thumb_yaw',   -0.1, 1.3),
}

_SCENE_XML = pathlib.Path(__file__).parent.parent / 'model' / 'scene.xml'


def _find_actuator_ids(model: mujoco.MjModel) -> dict:
    """Return {actuator_name: index} for all actuators in the model."""
    ids = {}
    for i in range(model.nu):
        name = mujoco.mj_id2name(model, mujoco.mjtObj.mjOBJ_ACTUATOR, i)
        if name:
            ids[name] = i
    return ids


class MujocoHandBridge(Node):
    def __init__(self, model: mujoco.MjModel, data: mujoco.MjData, actuator_ids: dict):
        super().__init__('mujoco_hand_bridge')
        self._model = model
        self._data = data
        self._actuator_ids = actuator_ids
        self._lock = threading.Lock()

        # Thumb rotation (yaw) is not recoverable from 2-D landmarks, so park it
        # at a fixed, tunable resting angle that gives natural opposition.
        # Live-tunable: sweep it from another terminal and watch the viewer:
        #   ros2 param set /mujoco_hand_bridge thumb_yaw_rest 1.2
        # Which human hand drives the robot (MediaPipe handedness label).
        self.declare_parameter('target_handedness', 'Right')
        self._target_hand = str(self.get_parameter('target_handedness').value)

        self.declare_parameter('thumb_yaw_rest', 0.6)
        self._thumb_yaw_rest = float(self.get_parameter('thumb_yaw_rest').value)
        self._apply_thumb_yaw()

        # Thumb static MOUNT orientation correction (degrees, local roll/pitch/yaw).
        # The thumb base sits in gimbal lock in the MJCF, so rather than guess euler
        # triples we edit the body's quaternion live. Sweep and watch the viewer:
        #   ros2 param set /mujoco_hand_bridge thumb_mount_roll_deg 180
        self.declare_parameter('thumb_mount_roll_deg',  0.0)
        self.declare_parameter('thumb_mount_pitch_deg', 0.0)
        self.declare_parameter('thumb_mount_yaw_deg',   0.0)
        self._bid = mujoco.mj_name2id(
            model, mujoco.mjtObj.mjOBJ_BODY, 'R_thumb_proximal_base')
        self._thumb_quat0 = (
            model.body_quat[self._bid].copy() if self._bid >= 0 else None)
        self._apply_thumb_mount()

        self.add_on_set_parameters_callback(self._on_set_params)

        # Import here so the node fails fast with a clear message if msgs not built.
        try:
            from hand_perception_msgs.msg import HandFingerAnglesArray
        except ImportError:
            self.get_logger().fatal(
                'hand_perception_msgs not found.\n'
                'Inside the container run:\n'
                '  cd /workspace/hand_mujoco/ros2_ws\n'
                '  source /opt/ros/humble/setup.bash\n'
                '  colcon build --symlink-install --packages-select hand_perception_msgs\n'
                '  source install/setup.bash\n'
                'Then re-run this script.'
            )
            sys.exit(1)

        self.create_subscription(
            HandFingerAnglesArray,
            '/hand_finger_angles',
            self._cb,
            qos_profile_sensor_data,
        )
        self.get_logger().info(
            'mujoco_hand_bridge ready — subscribed to /hand_finger_angles\n'
            f'  thumb_yaw_rest = {self._thumb_yaw_rest:.2f}  '
            f'(sweep live: ros2 param set /mujoco_hand_bridge thumb_yaw_rest <val>)'
        )

    def _apply_thumb_yaw(self):
        """Write the current resting yaw into the actuator command."""
        yaw_id = self._actuator_ids.get('thumb_yaw')
        if yaw_id is not None:
            with self._lock:
                self._data.ctrl[yaw_id] = self._thumb_yaw_rest

    def _set_thumb_mount(self, roll: float, pitch: float, yaw: float):
        """Re-orient the thumb base body by local roll/pitch/yaw degrees.

        Edits the static body quaternion (model.body_quat) and refreshes the
        kinematics, so the whole thumb subtree (mesh + child joints) rotates.
        Rotations are applied in the body's LOCAL frame (post-multiply), so
        'roll' is a twist about the thumb's own long axis.
        """
        if self._thumb_quat0 is None:
            return
        q = self._thumb_quat0.copy()
        for axis, deg in ((np.array([1.0, 0.0, 0.0]), roll),
                          (np.array([0.0, 1.0, 0.0]), pitch),
                          (np.array([0.0, 0.0, 1.0]), yaw)):
            if deg == 0.0:
                continue
            corr = np.zeros(4)
            mujoco.mju_axisAngle2Quat(corr, axis, np.radians(deg))
            out = np.zeros(4)
            mujoco.mju_mulQuat(out, q, corr)   # local-frame rotation
            q = out
        with self._lock:
            self._model.body_quat[self._bid] = q
            mujoco.mj_forward(self._model, self._data)

    def _apply_thumb_mount(self):
        """Apply mount orientation from the current parameter values (startup)."""
        self._set_thumb_mount(
            float(self.get_parameter('thumb_mount_roll_deg').value),
            float(self.get_parameter('thumb_mount_pitch_deg').value),
            float(self.get_parameter('thumb_mount_yaw_deg').value),
        )

    def _on_set_params(self, params):
        """Live tuning of the thumb resting yaw and mount orientation.

        On a set call get_parameter() still returns the OLD value (commit happens
        only after this returns successfully), so mount values are read from the
        incoming params list, falling back to the current value otherwise.
        """
        from rcl_interfaces.msg import SetParametersResult
        mount = {
            'thumb_mount_roll_deg':  float(self.get_parameter('thumb_mount_roll_deg').value),
            'thumb_mount_pitch_deg': float(self.get_parameter('thumb_mount_pitch_deg').value),
            'thumb_mount_yaw_deg':   float(self.get_parameter('thumb_mount_yaw_deg').value),
        }
        mount_changed = False
        for p in params:
            if p.name == 'thumb_yaw_rest':
                self._thumb_yaw_rest = float(p.value)
                self._apply_thumb_yaw()
                self.get_logger().info(f'thumb_yaw_rest → {self._thumb_yaw_rest:.2f}')
            elif p.name in mount:
                mount[p.name] = float(p.value)
                mount_changed = True
        if mount_changed:
            self._set_thumb_mount(mount['thumb_mount_roll_deg'],
                                  mount['thumb_mount_pitch_deg'],
                                  mount['thumb_mount_yaw_deg'])
            self.get_logger().info(
                f'thumb mount → roll {mount["thumb_mount_roll_deg"]:.0f} '
                f'pitch {mount["thumb_mount_pitch_deg"]:.0f} '
                f'yaw {mount["thumb_mount_yaw_deg"]:.0f} (deg)')
        return SetParametersResult(successful=True)

    def _cb(self, msg):
        for hand in msg.hands:
            if hand.handedness != self._target_hand:
                continue
            with self._lock:
                for field, (act_name, lo, hi) in _ACTUATOR_MAP.items():
                    act_id = self._actuator_ids.get(act_name)
                    if act_id is None:
                        continue
                    cmd = getattr(hand, f'{field}_cmd', 0)
                    self._data.ctrl[act_id] = lo + (cmd / 1000.0) * (hi - lo)
            break


def main():
    if not _SCENE_XML.exists():
        print(f'ERROR: scene.xml not found at {_SCENE_XML}', file=sys.stderr)
        sys.exit(1)

    model = mujoco.MjModel.from_xml_path(str(_SCENE_XML))
    data  = mujoco.MjData(model)
    actuator_ids = _find_actuator_ids(model)

    rclpy.init()
    node = MujocoHandBridge(model, data, actuator_ids)

    # Spin ROS 2 in a background thread so the viewer loop owns the main thread
    # (mujoco.viewer.launch_passive requires the main thread on some platforms).
    spin_thread = threading.Thread(target=rclpy.spin, args=(node,), daemon=True)
    spin_thread.start()

    with mujoco.viewer.launch_passive(model, data) as viewer:
        viewer.cam.distance = 0.6
        viewer.cam.azimuth  = 45.0
        viewer.cam.elevation = -20.0
        while viewer.is_running():
            mujoco.mj_step(model, data)
            viewer.sync()

    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
