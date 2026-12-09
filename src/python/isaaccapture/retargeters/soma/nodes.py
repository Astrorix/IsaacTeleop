# SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
# SPDX-License-Identifier: Apache-2.0

"""Retargeting graph sources for live and prerecorded SOMA frames."""

from isaaccapture.retargeting_engine.interface import (
    BaseRetargeter,
    OptionalType,
    TensorGroupType,
    TensorType,
)
from isaaccapture.retargeting_engine.tensor_types import (
    FullBodyInput,
    FullBodyInputIndex,
)

from .motion import SomaFrame
from .tracking import PoseContinuityFilter, SomaBodyFit


class SomaFrameType(TensorType):
    def _check_instance_compatibility(self, other):
        return True

    def validate_value(self, value):
        if not isinstance(value, SomaFrame):
            raise TypeError("Expected SomaFrame")


def soma_port():
    return OptionalType(TensorGroupType("soma", [SomaFrameType("frame")]))


class FullBodyToSoma(BaseRetargeter):
    def __init__(self, skeleton, *, check_continuity=False, t_pose_axes=False):
        self.continuity = PoseContinuityFilter() if check_continuity else None
        self.fitter = SomaBodyFit(skeleton, t_pose_axes=t_pose_axes)
        super().__init__("full_body_to_soma")

    def input_spec(self):
        return {"body": OptionalType(FullBodyInput())}

    def output_spec(self):
        return {"soma": soma_port()}

    def _compute_fn(self, inputs, outputs, context):
        if context.execution_events.reset:
            self.fitter.reset()
            if self.continuity is not None:
                self.continuity.reset()
        body = inputs["body"]
        frame = (
            None
            if body.is_none
            or (
                self.continuity is not None
                and not self.continuity.accept(
                    body[FullBodyInputIndex.JOINT_POSITIONS],
                    body[FullBodyInputIndex.JOINT_VALID],
                    context.graph_time.real_time_ns,
                )
            )
            else self.fitter.fit(
                body[FullBodyInputIndex.JOINT_POSITIONS],
                body[FullBodyInputIndex.JOINT_ORIENTATIONS],
                body[FullBodyInputIndex.JOINT_VALID],
                context.graph_time.real_time_ns,
            )
        )
        if frame is None:
            outputs["soma"].set_none()
        else:
            outputs["soma"][0] = frame


class SomaPlayback(BaseRetargeter):
    def __init__(self, motion):
        self.motion = motion
        self.start_ns = None
        super().__init__("soma_playback")

    def input_spec(self):
        return {}

    def output_spec(self):
        return {"soma": soma_port()}

    def _compute_fn(self, inputs, outputs, context):
        now = context.graph_time.sim_time_ns
        if (
            self.start_ns is None
            or context.execution_events.reset
            or now < self.start_ns
        ):
            self.start_ns = now
        index = int((now - self.start_ns) * self.motion.fps / 1e9)
        outputs["soma"][0] = self.motion.frame(min(index, len(self.motion.poses) - 1))
