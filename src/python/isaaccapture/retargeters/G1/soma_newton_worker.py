# SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
# SPDX-License-Identifier: Apache-2.0

"""Isolated fixed-base G1 solver using NVIDIA SOMA Retargeter's scaler and IK."""

import json
from pathlib import Path
import socket
import sys

import newton
import newton.ik as ik
import numpy as np
from scipy.spatial.transform import Rotation
import warp as wp

from soma_retargeter.animation.skeleton import SkeletonInstance
from soma_retargeter.io.bvh import load_bvh
from soma_retargeter.pipelines import utils
from soma_retargeter.pipelines.ik_solver import BaseIKSolver
from soma_retargeter.robotics.human_to_robot_scaler import HumanToRobotScaler
from soma_retargeter.robotics.robot_registry import get_robot_asset_root
from soma_retargeter.utils.newton_utils import get_name_from_label
from soma_retargeter.utils.space_conversion_utils import (
    FacingDirectionType,
    SpaceConverter,
)


class FixedBaseG1:
    def __init__(self, joints, wrist_xyz):
        cfg = utils.get_retargeter_config("soma", "unitree_g1")
        asset = utils.get_source_zero_pose_asset_path(
            utils.get_source_type_from_str("soma")
        )
        skeleton, rest = load_bvh(asset)
        self.pose = SkeletonInstance(
            skeleton,
            wp.vec3(1),
            SpaceConverter(FacingDirectionType.MUJOCO).transform(
                wp.transform_identity()
            ),
        )
        self.pose.set_local_transforms(rest.local_transforms[0].copy())
        self.names = skeleton.joint_names
        self.parents = skeleton.parent_indices
        self.scaler = HumanToRobotScaler(
            skeleton,
            str(
                Path(get_robot_asset_root("unitree_g1"))
                / cfg["human_robot_scaler_config"]
            ),
        )
        self.effectors = self.scaler.effector_names()
        builder = newton.ModelBuilder()
        builder.add_mjcf(
            utils.get_target_asset_path("unitree_g1")["xml_path"],
            floating=False,
            parse_meshes=False,
            parse_visuals=False,
        )
        model = builder.finalize()
        self.state = model.state()
        newton.eval_fk(model, model.joint_q, model.joint_qd, self.state)
        bodies = [get_name_from_label(name) for name in model.body_label]
        starts = model.joint_q_start.numpy()
        self.order = [
            starts[[get_name_from_label(n) for n in model.joint_label].index(j)]
            for j in joints
        ]
        self.root = self.state.body_q.numpy()[bodies.index("pelvis"), :3]
        self.lower = model.joint_limit_lower.numpy()[self.order]
        self.upper = model.joint_limit_upper.numpy()[self.order]
        self.targets = [
            "Chest",
            "LeftArm",
            "LeftForeArm",
            "LeftHand",
            "RightArm",
            "RightForeArm",
            "RightHand",
        ]
        matches = [cfg["ik_match_table"][n] for n in self.targets]
        pos = BaseIKSolver.make_position_objectives(
            1,
            [(bodies.index(m["t_body"]), m["t_weight"]) for m in matches],
            [np.zeros((1, 3), np.float32)] * len(matches),
        )
        rot = BaseIKSolver.make_rotation_objectives(
            1,
            [(bodies.index(m["r_body"]), m["r_weight"]) for m in matches],
            [np.array([[0, 0, 0, 1]], np.float32)] * len(matches),
        )
        limits = ik.IKObjectiveJointLimit(
            joint_limit_lower=model.joint_limit_lower,
            joint_limit_upper=model.joint_limit_upper,
            weight=cfg["joint_limit_weight"],
        )
        self.solver = BaseIKSolver(model, 1, model, pos, rot, [limits])
        self.iterations = cfg["ik_iterations"]
        self.right_offset = Rotation.from_euler("xyz", wrist_xyz, degrees=True)
        self.initial = wp.clone(self.solver.joint_q)
        # Only the upper-body branches have targets; the MJCF root is fixed.
        self.solver.solve(self.state, 1)
        self.reset()

    def reset(self):
        wp.copy(self.solver.joint_q, self.initial)
        self.solver.solver.reset()

    def update(self, poses):
        if not all(name in poses for name in ["Hips", *self.targets]):
            return None
        # The retargeter's zero BVH has bent elbows. Reconstruct local transforms
        # from evaluated SOMA-X poses so its reference posture cannot alter a target.
        identity = np.array([0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 1.0])
        world = np.asarray([poses.get(name, identity) for name in self.names])
        rotations = Rotation.from_quat(world[:, 3:])
        parents = np.maximum(self.parents, 0)
        inverse = rotations[parents].inv()
        self.pose.local_transforms[:, :3] = inverse.apply(
            world[:, :3] - world[parents, :3]
        )
        self.pose.local_transforms[:, 3:] = (inverse * rotations).as_quat()
        effectors = self.scaler.compute_effectors_from_skeleton(self.pose, True)
        pelvis = effectors[self.effectors.index("Hips")]
        pelvis_inverse = Rotation.from_quat(pelvis[3:]).inv()
        for i, name in enumerate(self.targets):
            target = effectors[self.effectors.index(name)]
            p = self.root + pelvis_inverse.apply(target[:3] - pelvis[:3])
            r = pelvis_inverse * Rotation.from_quat(target[3:])
            if name == "RightHand":
                r = r * self.right_offset
            self.solver.position_objectives[i].set_target_position(0, wp.vec3(*p))
            self.solver.rotation_objectives[i].set_target_rotation(
                0, wp.vec4(*r.as_quat())
            )
        self.solver.solve(self.state, self.iterations)
        q = self.solver.joint_q.numpy()[0, self.order]
        if not np.isfinite(q).all():
            self.reset()
            return None
        return np.clip(q, self.lower, self.upper).tolist()


def main():
    with socket.socket(fileno=int(sys.argv[1])) as sock, sock.makefile("rwb") as stream:
        config = json.loads(stream.readline())
        solver = FixedBaseG1(**config)
        stream.write(b"true\n")
        stream.flush()
        for line in stream:
            packet = json.loads(line)
            if "reset" in packet:
                solver.reset()
                response = True
            else:
                response = solver.update(packet["poses"])
            stream.write(json.dumps(response, allow_nan=False).encode() + b"\n")
            stream.flush()


if __name__ == "__main__":
    main()
