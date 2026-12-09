# SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
# SPDX-License-Identifier: Apache-2.0

"""Upper-body G1 actions from a persistent NVIDIA SOMA Retargeter process."""

import atexit
import json
from pathlib import Path
import socket
import subprocess

import numpy as np
from isaaccapture.retargeters.soma.nodes import soma_port
from isaaccapture.retargeting_engine.interface import BaseRetargeter, TensorGroupType
from isaaccapture.retargeting_engine.tensor_types import DLDataType, NDArrayType

G1_UPPER_JOINTS = ["waist_yaw_joint", "waist_roll_joint", "waist_pitch_joint"] + [
    f"{side}_{name}_joint"
    for side in ("left", "right")
    for name in (
        "shoulder_pitch",
        "shoulder_roll",
        "shoulder_yaw",
        "elbow",
        "wrist_roll",
        "wrist_pitch",
        "wrist_yaw",
    )
]


class SomaToNewtonG1(BaseRetargeter):
    def __init__(
        self,
        python,
        enable_motion=True,
        right_palm_roll_deg=0.0,
        right_palm_pitch_deg=0.0,
        right_palm_yaw_deg=0.0,
    ):
        super().__init__("soma_to_newton_g1")
        self.enable_motion = enable_motion
        self.action = np.zeros(len(G1_UPPER_JOINTS), np.float32)
        self.socket, child = socket.socketpair()
        try:
            self.process = subprocess.Popen(
                [
                    str(python),
                    "-I",
                    str(Path(__file__).with_name("soma_newton_worker.py")),
                    str(child.fileno()),
                ],
                pass_fds=(child.fileno(),),
            )
        finally:
            child.close()
        self.stream = self.socket.makefile("rwb")
        atexit.register(self.close)
        try:
            self.socket.settimeout(180)
            self.request(
                {
                    "joints": G1_UPPER_JOINTS,
                    "wrist_xyz": [
                        right_palm_roll_deg,
                        right_palm_pitch_deg,
                        right_palm_yaw_deg,
                    ],
                }
            )
            self.socket.settimeout(10)
        except BaseException:
            self.close()
            raise

    def request(self, message):
        self.stream.write(json.dumps(message, allow_nan=False).encode() + b"\n")
        self.stream.flush()
        line = self.stream.readline()
        if not line:
            raise RuntimeError("SOMA Retargeter worker exited; see its stderr")
        return json.loads(line)

    def close(self):
        atexit.unregister(self.close)
        self.stream.close()
        self.socket.close()
        try:
            self.process.wait(timeout=2)
        except subprocess.TimeoutExpired:
            self.process.kill()
            self.process.wait()

    def input_spec(self):
        return {"soma": soma_port()}

    def output_spec(self):
        return {
            "action": TensorGroupType(
                "g1_joint_positions",
                [
                    NDArrayType(
                        "action",
                        shape=(len(G1_UPPER_JOINTS),),
                        dtype=DLDataType.FLOAT,
                        dtype_bits=32,
                    )
                ],
            )
        }

    def _compute_fn(self, inputs, outputs, context):
        if context.execution_events.reset:
            self.request({"reset": True})
            self.action.fill(0)
        if self.enable_motion and not inputs["soma"].is_none:
            frame = inputs["soma"][0]
            positions, orientations, valid = frame.skeleton.evaluator.evaluate(
                frame.to_joint_rotations()
            )
            poses = {
                name: [*xyz.tolist(), *quat.tolist()]
                for name, xyz, quat, available in zip(
                    frame.skeleton.names, positions, orientations, valid, strict=True
                )
                if available
            }
            result = self.request({"poses": poses})
            if result is not None:
                self.action[:] = result
        outputs["action"][0] = self.action.copy()
