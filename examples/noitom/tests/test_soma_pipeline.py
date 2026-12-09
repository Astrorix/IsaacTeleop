# SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
# SPDX-License-Identifier: Apache-2.0

"""Check the live and native-file paths on the same turning and reaching motion."""

from types import SimpleNamespace

import numpy as np
from scipy.spatial.transform import Rotation

from isaaccapture.retargeters.G1.soma_to_g1 import SomaToG1
from isaaccapture.retargeters.soma import SomaFrame, SomaSkeleton
from isaaccapture.retargeters.soma.nodes import FullBodyToSoma, SomaPlayback
from isaaccapture.retargeting_engine.interface import (
    ComputeContext,
    GraphTime,
    OptionalTensorGroup,
    TensorGroupType,
)
from isaaccapture.retargeting_engine.tensor_types import (
    DLDataType,
    FullBodyInputIndex,
    NDArrayType,
)
from isaaccapture_examples.noitom.noitom_retargeting import NoitomRetargetingSettings


def _body_skeleton():
    names = (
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
    )
    parents = np.array(
        [-1, 0, 0, 0, 1, 2, 3, 4, 5, 6, 9, 9, 9, 10, 11, 12, 14, 15, 16, 17]
    )
    positions = np.array(
        [
            (0, 0, 0),
            (0.1, 0, 0),
            (-0.1, 0, 0),
            (0, 0.1, 0),
            (0.1, -0.4, 0),
            (-0.1, -0.4, 0),
            (0, 0.2, 0),
            (0.1, -0.8, 0),
            (-0.1, -0.8, 0),
            (0, 0.3, 0),
            (0, 0.4, 0),
            (0.1, 0.3, 0),
            (-0.1, 0.3, 0),
            (0, 0.5, 0),
            (0.2, 0.3, 0),
            (-0.2, 0.3, 0),
            (0.5, 0.3, 0),
            (-0.5, 0.3, 0),
            (0.8, 0.3, 0),
            (-0.8, 0.3, 0),
        ]
    )
    return SomaSkeleton(names, parents, positions)


def test_live_and_playback_drive_same_g1():
    rig = _body_skeleton()
    names = rig.names
    live = FullBodyToSoma(rig)
    rotations = np.tile(np.eye(3), (2, len(names), 1, 1))
    rotations[1, 0] = Rotation.from_euler("y", 30, degrees=True).as_matrix()
    rotations[1, 14] = Rotation.from_euler("z", 25, degrees=True).as_matrix()
    frames = [
        SomaFrame(rig, i * 100000000, np.array([i, 1, 0]), r, np.ones(len(names), bool))
        for i, r in enumerate(rotations)
    ]
    playback = SomaPlayback(
        SimpleNamespace(frame=frames.__getitem__, fps=10, poses=rotations)
    )
    action = TensorGroupType(
        "g1",
        [NDArrayType("action", shape=(63,), dtype=DLDataType.FLOAT, dtype_bits=32)],
    )

    def connect(source):
        return SomaToG1(NoitomRetargetingSettings(), action).connect(
            {"soma": source.output("soma")}
        )

    from_live, from_file = connect(live), connect(playback)
    for frame in frames:
        p, r = frame.forward_kinematics()
        ctx = ComputeContext(
            graph_time=GraphTime(frame.timestamp_ns, frame.timestamp_ns)
        )
        group = OptionalTensorGroup(live.input_spec()["body"])
        xyz, quats, valid = (
            np.zeros((24, 3), np.float32),
            np.zeros((24, 4), np.float32),
            np.zeros(24, np.uint8),
        )
        for src, dst in live.fitter.indices:
            xyz[src], quats[src], valid[src] = (
                p[dst],
                Rotation.from_matrix(r[dst]).as_quat(),
                1,
            )
        group[FullBodyInputIndex.JOINT_POSITIONS] = xyz
        group[FullBodyInputIndex.JOINT_ORIENTATIONS] = quats
        group[FullBodyInputIndex.JOINT_VALID] = valid
        expected = from_file.execute_pipeline({}, ctx)["action"][0]
        actual = from_live.execute_pipeline({live.name: {"body": group}}, ctx)[
            "action"
        ][0]
        np.testing.assert_allclose(actual, expected, atol=1e-5)
        group.set_none()
        np.testing.assert_array_equal(
            from_live.execute_pipeline({live.name: {"body": group}}, ctx)["action"][0],
            actual,
        )


def test_unobserved_joints_hold_local_pose_under_moving_parent():
    body = _body_skeleton()
    wrist = body.names.index("LeftHand")
    rig = SomaSkeleton(
        (*body.names, "LeftHandIndex1"),
        np.append(body.parents, wrist),
        np.vstack((body.rest_positions, body.rest_positions[wrist] + [0.04, 0, 0])),
    )
    fit = FullBodyToSoma(rig).fitter
    xyz = np.zeros((24, 3))
    for src, dst in fit.indices:
        xyz[src] = rig.rest_positions[dst]
    quat = np.tile([0.0, 0.0, 0.0, 1.0], (24, 1))
    valid = np.ones(24, dtype=bool)
    fit.fit(xyz, quat, valid, 0)
    quat[20] = Rotation.from_rotvec([0.4, -0.2, 0.3]).as_quat()
    held = fit.fit(xyz, quat, valid, 1).local_rotations[wrist].copy()
    assert not np.allclose(held, np.eye(3))
    valid[20] = False
    for step in range(2, 64):
        quat[18] = Rotation.from_rotvec([step * 0.03, 0.2, -0.1]).as_quat()
        frame = fit.fit(xyz, quat, valid, step)
        np.testing.assert_array_equal(frame.local_rotations[wrist], held)
        np.testing.assert_array_equal(frame.local_rotations[-1], np.eye(3))
        _, world = frame.forward_kinematics()
        np.testing.assert_allclose(
            world[-1], world[rig.parents[wrist]] @ held, atol=1e-12
        )
        np.testing.assert_allclose(np.linalg.det(world), 1.0, atol=1e-12, rtol=0)


def test_t_pose_axes_preserve_both_wrist_rotations_at_start_and_reset():
    rig = _body_skeleton()
    fit = FullBodyToSoma(rig, t_pose_axes=True).fitter
    xyz = np.zeros((24, 3))
    for src, dst in fit.indices:
        xyz[src] = rig.rest_positions[dst]
    quat = np.tile([0.0, 0.0, 0.0, 1.0], (24, 1))
    wrists = [rig.names.index(name) for name in ("LeftHand", "RightHand")]
    valid = np.ones(24, dtype=bool)
    for angle in (70, -45):
        fit.reset()
        rotations = Rotation.from_euler(
            "xy", [[angle, 30], [-angle, -30]], degrees=True
        )
        quat[[20, 21]] = rotations.as_quat()
        frame = fit.fit(xyz, quat, valid, 0)
        _, world = frame.forward_kinematics()
        np.testing.assert_allclose(world[wrists], rotations.as_matrix(), atol=1e-12)
