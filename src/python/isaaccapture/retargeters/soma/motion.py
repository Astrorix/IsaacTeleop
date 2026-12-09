# SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
# SPDX-License-Identifier: Apache-2.0

"""Identity-shaped SOMA body rig and frames (meters, Y-up, T-pose relative)."""

from dataclasses import dataclass, field
from pathlib import Path

import numpy as np
from scipy.spatial.transform import Rotation


@dataclass(frozen=True)
class SomaSkeleton:
    names: tuple[str, ...]
    parents: np.ndarray
    rest_positions: np.ndarray

    evaluator: object = field(default=None, repr=False, compare=False)

    @classmethod
    def from_identity(cls, sdk_root, identity=None):
        """Evaluate the actor's bind geometry once, outside the tracking loop."""
        import torch
        from soma import SOMALayer, Unit
        from isaaccapture.retargeting_engine.utilities.soma_body_evaluator import (
            _SomaBodyEvaluator,
        )

        kind = "soma"
        beta = scales = None
        scale = 1.0
        if identity:
            with np.load(identity, allow_pickle=False) as data:
                kind = str(data["identity_model_type"])
                beta = np.atleast_2d(data["identity_coeffs"])
                if "scale_params" in data:
                    scales = np.atleast_2d(data["scale_params"])
                scale = float(data.get("global_scale", 1.0))
                if len(beta) != 1 or (scales is not None and len(scales) != 1):
                    raise ValueError("Expected one actor identity per SOMA clip")
        layer = SOMALayer(
            data_root=Path(sdk_root).expanduser() / "assets",
            lod="low",
            enable_procedural_transforms=False,
            output_unit=Unit.METERS,
            device="cpu",
            identity_model_type=kind,
        )
        if beta is None:
            beta = np.zeros((1, layer.identity_model.num_identity_coeffs))
        with torch.inference_mode():
            layer.prepare_identity(
                torch.as_tensor(beta, dtype=torch.float32),
                scale_params=None
                if scales is None
                else torch.as_tensor(scales, dtype=torch.float32),
                global_scale=scale,
            )
            names = tuple(layer.public_joint_names[1:])
            evaluator = _SomaBodyEvaluator(layer)
            result = layer.pose(
                torch.zeros((1, len(names), 3)),
                transl=torch.zeros(1, 3),
                reference_pose=evaluator.reference_pose,
                fk_only=True,
                absolute_pose=False,
                apply_correctives=False,
            )
            rest = result["transforms"][0, 1:, :3, 3].cpu().numpy().copy()
        parents = layer.output_joint_parent_ids.cpu().numpy()[1:].astype(int) - 1
        return cls(names, parents, rest, evaluator)


@dataclass(frozen=True)
class SomaFrame:
    skeleton: SomaSkeleton
    timestamp_ns: int
    translation: np.ndarray
    local_rotations: np.ndarray
    observed: np.ndarray

    def to_joint_rotations(self):
        """Pack available local controls in Isaac Capture's keyed transport order."""
        from isaaccapture.schema import (
            Point,
            Quaternion,
            SomaBodyJoint,
            SomaBodyJointRotation,
            SomaBodyJointRotations,
        )

        by_name = {
            name.replace("_", ""): joint
            for name, joint in SomaBodyJoint.__members__.items()
        }
        entries = []
        for index in np.flatnonzero(self.observed):
            joint = by_name[self.skeleton.names[index].upper()]
            quat = Rotation.from_matrix(self.local_rotations[index]).as_quat()
            entries.append(SomaBodyJointRotation(joint, Quaternion(*quat)))
        entries.sort(key=lambda entry: int(entry.joint))
        return SomaBodyJointRotations(entries, Point(*self.translation), True)

    def forward_kinematics(self):
        """Return joint centers and world rotations relative to the SOMA T-pose."""
        rig = self.skeleton
        positions = np.empty((len(rig.names), 3))
        rotations = np.empty_like(self.local_rotations)
        for i, parent in enumerate(rig.parents):
            if parent < 0:
                positions[i] = self.translation
                rotations[i] = self.local_rotations[i]
            else:
                rotations[i] = rotations[parent] @ self.local_rotations[i]
                offset = rig.rest_positions[i] - rig.rest_positions[parent]
                positions[i] = positions[parent] + rotations[parent] @ offset
        return positions, rotations


class SomaMotion:
    """Metric, T-pose-relative SOMA body clips."""

    def __init__(self, path, sdk_root):
        with np.load(Path(path), allow_pickle=False) as data:
            if (
                str(data["unit"]) != "meters"
                or bool(data["absolute_pose"])
                or bool(data["keep_root"])
            ):
                raise ValueError(
                    "Expected metric T-pose-relative SOMA body motion without Root"
                )
            self.skeleton = SomaSkeleton.from_identity(sdk_root, path)
            if tuple(data["joint_names"]) != self.skeleton.names:
                raise ValueError(
                    "SOMA motion and identity rig have different joint orders"
                )
            self.fps = float(data["mocap_framerate"])
            self.translations = data["transl"]
            self.poses = data["poses"]
        count = len(self.translations)
        if (
            not count
            or self.translations.shape != (count, 3)
            or not 0 < self.fps < np.inf
        ):
            raise ValueError("Invalid SOMA translations or frame rate")
        shape = self.poses.shape
        if shape[:2] != (count, len(self.skeleton.names)) or shape[2:] not in (
            (3,),
            (3, 3),
        ):
            raise ValueError("Invalid SOMA rotation dimensions")
        if (
            not np.isfinite(self.poses).all()
            or not np.isfinite(self.translations).all()
        ):
            raise ValueError("Non-finite SOMA body motion")

    def frame(self, index):
        poses = self.poses[index]
        rotations = (
            Rotation.from_rotvec(poses).as_matrix() if poses.ndim == 2 else poses
        )
        return SomaFrame(
            self.skeleton,
            round(index * 1e9 / self.fps),
            self.translations[index],
            rotations,
            np.ones(len(poses), dtype=bool),
        )
