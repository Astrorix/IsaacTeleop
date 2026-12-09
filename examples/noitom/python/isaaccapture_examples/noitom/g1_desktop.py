# SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
# SPDX-License-Identifier: Apache-2.0

"""View live SOMA upper-body targets on a fixed-base G1 in Isaac Lab 3."""

import argparse
import json
import os
import signal
import socket
import subprocess
import time

from isaaclab.app import add_launcher_args, launch_simulation


def drive(sim, robot, channel, process):
    import torch

    positions = robot.data.default_joint_pos.torch.clone()
    indices = None
    frames = 0
    previous = time.monotonic()
    channel.setblocking(False)
    while sim.is_running():
        if process.poll() is not None:
            raise RuntimeError(
                f"Capture process exited with status {process.returncode}"
            )
        newest = None
        try:
            while packet := channel.recv(8192):
                newest = packet
        except BlockingIOError:
            pass
        if newest is None:
            sim.render()
            time.sleep(0.002)
            continue
        sampled, names, targets = json.loads(newest)
        if indices is None:
            indices = [robot.joint_names.index(name) for name in names]
        positions[:, indices] = torch.as_tensor(targets, device=positions.device)
        robot.actuators.target_command.set_position_index(value=positions)
        for step in range(8):
            robot.write_data_to_sim()
            sim.step(render=step == 7)
            robot.update(sim.get_physics_dt())
        frames += 1
        now = time.monotonic()
        if now - previous >= 5:
            print(
                f"G1 frames={frames} capture step to render={(now - sampled) * 1000:.0f} ms",
                flush=True,
            )
            previous = now


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--g1-usd", help="Override the Isaac Lab 29-DOF G1 asset.")
    # Accept the former guided-start flag in existing launch commands.
    parser.add_argument("--calibrate", action="store_true", help=argparse.SUPPRESS)
    add_launcher_args(parser)
    args = parser.parse_args()

    from isaaclab.actuators import ImplicitActuatorCfg
    from isaaclab.scene import InteractiveScene, InteractiveSceneCfg
    from isaaclab.sim import SimulationCfg, SimulationContext
    from isaaclab.utils import clone, configclass
    from isaaclab_assets.robots.unitree import G1_29DOF_CFG
    from isaaclab_newton.physics import MJWarpSolverCfg, NewtonCfg

    cfg = SimulationCfg(
        device="cuda:0",
        dt=1 / 240,
        physics=NewtonCfg(
            solver_cfg=MJWarpSolverCfg(),
            num_substeps=1,
        ),
    )
    with launch_simulation(cfg, args):
        sim = SimulationContext(cfg)
        robot = clone(G1_29DOF_CFG)
        robot.prim_path = "{ENV_REGEX_NS}/G1"
        robot.spawn.fix_root_link = True
        if args.g1_usd:
            robot.spawn.usd_path = args.g1_usd
        robot.actuators = {
            "joints": ImplicitActuatorCfg(
                joint_names_expr=[".*"],
                stiffness=75.0,
                damping=4.0,
                armature=0.06,
                joint_effort_limit=40.0,
                joint_velocity_limit=25.0,
            )
        }

        @configclass
        class G1Scene(InteractiveSceneCfg):
            g1 = robot

        scene = InteractiveScene(G1Scene(num_envs=1, env_spacing=2.0))
        sim.set_camera_view((2.6, 0.65, 1.45), (0, 0, 0.82))
        sim.reset()
        # Compile the physics step before sampling the first live target.
        scene["g1"].actuators.target_command.set_position_index(
            value=scene["g1"].data.default_joint_pos.torch
        )
        scene.write_data_to_sim()
        sim.step()
        scene.update(sim.get_physics_dt())
        receiver, sender = socket.socketpair(type=socket.SOCK_SEQPACKET)
        with receiver, sender:
            command = [
                os.environ["ISAACCAPTURE_PYTHON"],
                "-u",
                "-m",
                "isaaccapture_examples.noitom.g1_capture",
                str(sender.fileno()),
            ]
            with subprocess.Popen(
                command,
                pass_fds=(sender.fileno(),),
                env={**os.environ, "OMP_NUM_THREADS": "2"},
            ) as process:
                sender.close()
                try:
                    drive(sim, scene["g1"], receiver, process)
                finally:
                    if process.poll() is None:
                        process.send_signal(signal.SIGINT)
                        try:
                            process.wait(timeout=10)
                        except subprocess.TimeoutExpired:
                            process.kill()


if __name__ == "__main__":
    main()
