# SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
# SPDX-License-Identifier: Apache-2.0

"""Drive G1 Pink frame tasks from the SOMA body independently of its source."""

import numpy as np
from scipy.spatial.transform import Rotation

from isaaccapture.retargeting_engine.interface import BaseRetargeter
from isaaccapture.retargeters.soma.nodes import soma_port


class SomaToG1(BaseRetargeter):
    def __init__(self, settings, action_type, enable_motion=True):
        self.settings = settings
        self.action_type = action_type
        self.enable_motion = enable_motion
        self._reset()
        super().__init__("soma_to_g1")

    def _reset(self):
        s = self.settings
        self.neutral = None
        self.held = np.zeros(self.action_type.types[0].shape, dtype=np.float32)
        for start, pos, quat in (
            (0, s.nominal_left_wrist_pos, s.nominal_left_wrist_quat_xyzw),
            (7, s.nominal_right_wrist_pos, s.nominal_right_wrist_quat_xyzw),
            (14, s.robot_pelvis_world, s.robot_pelvis_quat_xyzw),
        ):
            self.held[start : start + 7] = np.r_[pos, quat]
        if len(self.held) == 63:
            base = Rotation.from_quat(s.robot_pelvis_quat_xyzw)
            for side, elbow, shoulder in (("left", 21, 35), ("right", 28, 42)):
                origin = s.robot_pelvis_world + base.apply(
                    getattr(s, f"robot_{side}_shoulder_offset")
                )
                wrist = getattr(s, f"nominal_{side}_wrist_pos")
                quat = getattr(s, f"nominal_{side}_wrist_quat_xyzw")
                self.held[elbow : elbow + 7] = np.r_[0.5 * (origin + wrist), quat]
                self.held[shoulder : shoulder + 7] = np.r_[origin, quat]

    def input_spec(self):
        return {"soma": soma_port()}

    def output_spec(self):
        return {"action": self.action_type}

    def _compute_fn(self, inputs, outputs, context):
        if context.execution_events.reset:
            self._reset()
        if self.enable_motion and not inputs["soma"].is_none:
            self._update(inputs["soma"][0])
        outputs["action"][0] = self.held.copy()

    def _update(self, frame):
        names = frame.skeleton.names
        ids = [
            names.index(n)
            for n in (
                "Hips",
                "Chest",
                "LeftArm",
                "RightArm",
                "LeftForeArm",
                "RightForeArm",
                "LeftHand",
                "RightHand",
            )
        ]
        if not frame.observed[ids].all():
            return
        p, rotations = frame.forward_kinematics()
        hip, chest, ls, rs, le, re, lw, rw = ids
        up = p[chest] - p[hip]
        left = p[ls] - p[rs]
        forward = np.cross(left, up)
        if min(np.linalg.norm(forward), np.linalg.norm(up)) < 1e-7:
            return
        up /= np.linalg.norm(up)
        forward /= np.linalg.norm(forward)
        torso = Rotation.from_matrix(
            np.column_stack((forward, np.cross(up, forward), up))
        )
        wrists = Rotation.from_matrix(rotations[[lw, rw]])
        s = self.settings
        base = Rotation.from_quat(s.robot_pelvis_quat_xyzw)
        # Keep neutral-heading calibration local to G1 so other consumers retain global motion.
        if self.neutral is None:
            self.neutral = (torso, wrists)
        neutral, wrist_rest = self.neutral
        align = base * neutral.inv()
        relative = (neutral.inv() * torso).as_euler("ZXY") * s.torso_orientation_scale
        limits = np.deg2rad(
            [s.torso_yaw_limit_deg, s.torso_roll_limit_deg, s.torso_pitch_limit_deg]
        )
        target = base * Rotation.from_euler("ZXY", np.clip(relative, -limits, limits))
        self.held[17:21] = target.as_quat()
        for i, (side, shoulder, elbow, wrist) in enumerate(
            (("left", ls, le, lw), ("right", rs, re, rw))
        ):
            origin = s.robot_pelvis_world + target.apply(
                getattr(s, f"robot_{side}_shoulder_offset")
            )
            upper = align.apply(p[elbow] - p[shoulder])
            lower = align.apply(p[wrist] - p[elbow])
            mid = origin + upper * (s.robot_upper_arm_length / np.linalg.norm(upper))
            end = mid + lower * (s.robot_forearm_length / np.linalg.norm(lower))
            delta = align * wrists[i] * wrist_rest[i].inv() * align.inv()
            quat = (
                delta
                * Rotation.from_quat(getattr(s, f"nominal_{side}_wrist_quat_xyzw"))
            ).as_quat()
            self.held[i * 7 : i * 7 + 7] = np.r_[end, quat]
            if len(self.held) == 63:
                self.held[21 + i * 7 : 28 + i * 7] = np.r_[mid, target.as_quat()]
                self.held[35 + i * 7 : 42 + i * 7] = np.r_[origin, target.as_quat()]
