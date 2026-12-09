# SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
# SPDX-License-Identifier: Apache-2.0

"""Fit tracked bone directions on the SOMA bind skeleton, in tracking space."""

import numpy as np
from scipy.spatial.transform import Rotation

from .motion import SomaFrame

# XR_BD_body_tracking order. Foot/hand endpoints can be copies of ankles/wrists.
_BODY = (
    "Hips",
    "LeftLeg",
    "RightLeg",
    "Spine1",
    "LeftShin",
    "RightShin",
    "Spine2",
    "LeftFoot",
    "RightFoot",
    "Chest",
    None,
    None,
    "Neck1",
    "LeftShoulder",
    "RightShoulder",
    "Head",
    "LeftArm",
    "RightArm",
    "LeftForeArm",
    "RightForeArm",
    "LeftHand",
    "RightHand",
    None,
    None,
)


class PoseContinuityFilter:
    """Confirm discontinuous tracking samples before they affect the fit."""

    def __init__(self):
        self.reset()

    def reset(self):
        self.accepted = None
        self.pending = None
        self.pending_since = 0

    @staticmethod
    def _distance(a, b):
        common = np.isfinite(a).all(axis=1) & np.isfinite(b).all(axis=1)
        if not common.any():
            return np.inf
        return np.linalg.norm(a[common] - b[common], axis=1).max()

    def accept(self, positions, valid, timestamp_ns):
        points = np.where(np.asarray(valid).reshape(-1, 1), positions, np.nan)
        if not np.isfinite(points[0]).all():
            return False
        if self.accepted is None or self._distance(points, self.accepted) > 0.35:
            if self.pending is None or self._distance(points, self.pending) > 0.35:
                self.pending = points
                self.pending_since = timestamp_ns
                return False
            # Repeated polls of one stale packet can span several graph ticks.
            # A changed nearby sample or a sustained static pose confirms reacquisition.
            if (
                self._distance(points, self.pending) == 0
                and timestamp_ns - self.pending_since < 100_000_000
            ):
                return False
        self.accepted = points
        self.pending = None
        return True


class SomaBodyFit:
    """Use joint centers for swing and measured orientation changes for twist."""

    def __init__(self, skeleton, *, t_pose_axes=False):
        self.t_pose_axes = t_pose_axes
        self.skeleton = skeleton
        self.indices = [(i, skeleton.names.index(n)) for i, n in enumerate(_BODY) if n]
        self.children = [
            np.flatnonzero(skeleton.parents == i) for i in range(len(skeleton.names))
        ]
        self.reset()

    def reset(self):
        # T-pose-aligned global rotations already express the twist relative to
        # the SOMA reference. Learning an offset here would erase startup twist.
        self.offsets = (
            {dst: np.eye(3) for _, dst in self.indices} if self.t_pose_axes else {}
        )
        self.previous = np.tile(np.eye(3), (len(self.children), 1, 1))

    def fit(self, positions, quaternions, valid, timestamp_ns):
        rig = self.skeleton
        count = len(rig.names)
        seen = np.zeros(count, dtype=bool)
        points = np.zeros((count, 3))
        measurements = {}
        for src, dst in self.indices:
            if valid[src] and np.isfinite(positions[src]).all():
                seen[dst] = True
                points[dst] = positions[src]
                quat = quaternions[src]
                if np.isfinite(quat).all() and np.linalg.norm(quat) > 1e-8:
                    measurements[dst] = Rotation.from_quat(quat).as_matrix()
        if not seen[0]:
            return None
        world = np.empty_like(self.previous)
        local = self.previous.copy()
        for i, parent in enumerate(rig.parents):
            basis = np.eye(3) if parent < 0 else world[parent]
            estimate = basis @ local[i]
            measured = measurements.get(i)
            constrained = measured is not None and i in self.offsets
            if constrained:
                estimate = measured @ self.offsets[i]
            children = self.children[i]
            use = children[seen[children]] if seen[i] else []
            if len(use):
                src = rig.rest_positions[use] - rig.rest_positions[i]
                dst = points[use] - points[i]
                sn = np.linalg.norm(src, axis=1)
                dn = np.linalg.norm(dst, axis=1)
                good = (sn > 1e-6) & (dn > 1e-6)
                if good.any():
                    src = src[good] / sn[good, None]
                    dst = dst[good] / dn[good, None]
                    # One direction fixes swing only. Preserve the twist estimate.
                    if len(src) > 1 and np.linalg.matrix_rank(src, tol=0.02) < 2:
                        src, dst = src[:1], dst[:1]
                    correction, _ = Rotation.align_vectors(dst, src @ estimate.T)
                    estimate = correction.as_matrix() @ estimate
                    constrained = True
            if measured is not None and i not in self.offsets:
                self.offsets[i] = measured.T @ estimate
            # Keep unconstrained local poses exactly: repeated world/local round trips
            # accumulate parent orthogonality error down untracked finger chains.
            if constrained:
                local[i] = Rotation.from_matrix(basis.T @ estimate).as_matrix()
            world[i] = basis @ local[i]
        self.previous = local
        return SomaFrame(rig, timestamp_ns, points[0], local, seen)
