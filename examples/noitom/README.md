<!--
SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
SPDX-License-Identifier: Apache-2.0
-->

# Noitom G1 Teleop

This example registers an external Isaac Lab task based on
`Isaac-PickPlace-Locomanipulation-G1-Abs-v0` and drives its upper-body action
pipeline from Noitom full-body mocap.

The `noitom_mocap` plugin reads Noitom Hybrid Data Server data through
MocapApi, converts each avatar update to the existing IsaacTeleop
`FullBodyPose` layout, and publishes it on tensor identifier `full_body`
inside the `noitom_mocap` OpenXR tensor collection. The Python task consumes
that stream through the generic `FullBodyTracker()` with the `body.noitom`
vendor selected. Plugin launch defaults, including the HDS endpoint, live in
[`plugin.yaml`](../../src/plugins/noitom_mocap/plugin.yaml). Before installing,
set its `--host` and `--port` arguments to the Hybrid Data Server TCP endpoint.

## Build

The Noitom SDK is not vendored in this repository. Complete the
[source-build prerequisites](https://nvidia.github.io/IsaacCapture/main/development/build_from_source/index.html), then build the
optional plugin when you need Noitom support:

```bash
cmake -B build -DBUILD_PLUGIN_NOITOM_MOCAP=ON -DISAAC_TELEOP_PYTHON_VERSION=3.12
cmake --build build --target python_package python_wheel noitom_mocap_plugin --parallel
cmake --install build
uv venv --python 3.12 --seed .venv   # skip if .venv already runs 3.12; --clear switches it (deletes its packages)
source .venv/bin/activate
uv pip install "isaaccapture[cloudxr]==X.Y+local" --find-links=./install/wheels/ --reinstall-package isaaccapture
```

Python 3.12 matches Isaac Lab 3.0, which Example 2 needs. The wheel installs
only on the Python it was built for, so use a 3.12 venv for Example 1 too.
`X.Y` is your build's version, the first two numbers of the repository's
`VERSION` file. The venv and install lines follow
[Running an example](../README.md#running-an-example); activate the venv in
every terminal you run Example 1 from.

Run `cmake --install build` again whenever `plugin.yaml` changes so the updated
configuration is copied to `install/plugins/noitom_mocap/plugin.yaml`.

By default CMake fetches MocapApi from `https://github.com/pnmocap/MocapApi`.
For offline builds, pass `-DNOITOM_MOCAP_API_ROOT=/path/to/MocapApi`.

## Live G1 upper-body teleoperation

Use a Linux desktop with Isaac Lab v3.0.0 (Newton and the `newton_gl`
visualizer). Build the Python 3.12 wheel and Noitom plugin as above. The
desktop runs in Isaac Lab's environment, capture and SOMA-X use the repository
`.venv`, and IK uses the NVIDIA soma-retargeter environment.

From the Isaac Capture repository root, prepare the two SOMA checkouts once:

```bash
mkdir -p ~/GitProjects
git lfs install
git clone https://github.com/NVlabs/SOMA-X.git ~/GitProjects/SOMA-X
git -C ~/GitProjects/SOMA-X checkout 01ab5b5c0876058bd27d34b1607d74b2e55e0cf4
git -C ~/GitProjects/SOMA-X lfs pull
git clone https://github.com/NVIDIA/soma-retargeter.git ~/GitProjects/soma-retargeter
git -C ~/GitProjects/soma-retargeter checkout cbdb2b494a2af82137bf9b6f15122d60167281c4
git -C ~/GitProjects/soma-retargeter lfs pull
(cd ~/GitProjects/soma-retargeter && uv sync --frozen --python 3.12)
uv pip install --python .venv/bin/python --find-links ./install/wheels \
  --reinstall-package isaaccapture 'isaaccapture[cloudxr,retargeters-lite]==1.9+local' \
  ~/GitProjects/SOMA-X -e ./examples/noitom
```

On first use, start the CloudXR service with `.venv/bin/python -m
isaaccapture.cloudxr.service start --accept-eula`. For subsequent runs:

```bash
./examples/noitom/run_g1_soma.sh
```

The launcher reuses the local CloudXR service or starts it using the saved
EULA acceptance. The installed plugin manifest selects the HDS address and
240 Hz polling rate. The capture graph samples FullBodyPose at 30 Hz, fits
SOMA and sends 17 waist and arm angles to the fixed-base G1. The desktop
applies the newest available command each step. The logged milliseconds
measure local capture-step start through rendering. Sensor, network and HDS
buffer time precede this measurement. Ctrl+C stops the example.

Use `ISAACLAB_PYTHON`, `ISAACCAPTURE_PYTHON`, `SOMA_X_ROOT` or
`SOMA_RETARGETER_PYTHON` for alternative installations. Pass
`--g1-usd /path/to/g1_29dof_rev_1_0.usd` to use a local 29-DOF model.
Start the Noitom stream in any pose. BVH zero rotation uses the SOMA T-pose
axes (+X left, +Y up, +Z forward). The finger direction is +X for the left
hand and −X for the right, with both palm normals along −Y. The plugin
composes local BVH rotations into world rotations before fitting.

## Example 1: Record And Replay

Record uses a Noitom wrapper around `TeleopSession` so the Noitom plugin can be
launched and consumed through the `noitom_mocap` tensor collection without
changing the shared MCAP examples. Replay uses the existing generic full-body
MCAP script because the recording uses the standard `full_body` channel.

![Noitom full-body recording](assets/record.gif)

Install the example once, then record the Noitom full-body stream:

```bash
uv pip install -e ./examples/noitom
python -m isaaccapture_examples.noitom.record_noitom_full_body \
  10 recordings/noitom_full_body.mcap
```

The resulting MCAP uses the standard `core.FullBodyPoseRecord` schema and
the standard `full_body` channel, so the generic replay script can play it back:

![Noitom MCAP replay](assets/replay.gif)

```bash
uv pip install -e ./examples/mcap_record_replay --no-sources
python -m isaaccapture_examples.mcap_record_replay.replay_full_body \
  recordings/noitom_full_body.mcap
```

## Example 2: Teleop

![Noitom G1 live teleoperation](assets/teleop.gif)

Run Isaac Lab 3.0.0 or later with the external task registration callback.
The task launches `noitom_mocap_plugin` through IsaacTeleop's plugin manager by
default. Below, `<repo>` is your IsaacCapture checkout and `<isaaclab>` your
Isaac Lab checkout.

The callback runs inside Isaac Lab's own interpreter, so install isaaccapture
and this example into *that* environment rather than a venv of your own. Build
with `-DISAAC_TELEOP_PYTHON_VERSION=3.12` as above: Isaac Lab 3.0 runs Python
3.12, and pip skips a wheel built for another version. Deactivate any venv
first, because `isaaclab.sh -p` uses `$VIRTUAL_ENV` when it is set.

```bash
deactivate    # only if a venv is active
cd <isaaclab>
./isaaclab.sh -p -m pip uninstall -y isaacteleop
./isaaclab.sh -p -m pip install "isaaccapture[cloudxr]==X.Y+local" \
  --find-links <repo>/install/wheels
./isaaclab.sh -p -m pip install -e <repo>/examples/noitom
```

Isaac Capture 1.9 requires the Isaac Lab teleoperation bridge to import
`isaaccapture` throughout its session, message and device modules. Older
Isaac Lab checkouts that import `isaacteleop` need the bridge imports and
dependency pin migrated before installing the wheel. For a build directory
from 1.5, configure a clean build tree so stale package metadata does not
interfere with Python stub generation.

Then launch the task:

```bash
cd <isaaclab>
./isaaclab.sh -p scripts/environments/teleoperation/teleop_se3_agent.py \
  --task Isaac-PickPlace-Locomanipulation-G1-Noitom-Abs-v0 \
  --visualizer kit \
  --xr \
  --external_callback isaaccapture_examples.noitom.noitom_tasks.register_tasks
```

pip treats an installed `X.Y+local` as already satisfied, so after a rebuild
replace it explicitly. `--no-deps` keeps pip from reinstalling Isaac Lab's
other packages:

```bash
cd <isaaclab>
./isaaclab.sh -p -m pip install "isaaccapture==X.Y+local" \
  --find-links <repo>/install/wheels --force-reinstall --no-deps
```

For advanced manual plugin control, start the plugin yourself and disable
auto-launch in the Isaac Lab terminal:

```bash
<repo>/install/plugins/noitom_mocap/noitom_mocap_plugin

NOITOM_MOCAP_AUTO_LAUNCH=0 \
./isaaclab.sh -p scripts/environments/teleoperation/teleop_se3_agent.py \
  --task Isaac-PickPlace-Locomanipulation-G1-Noitom-Abs-v0 \
  --visualizer kit \
  --xr \
  --external_callback isaaccapture_examples.noitom.noitom_tasks.register_tasks
```

If you run a dedicated CloudXR runtime yourself, source its environment before
starting Isaac Lab and pass Isaac Lab's flags for using the existing runtime
instead of auto-launching another one.

## Behavior

Retargeting lives in `noitom_retargeting.py` and is wired by
`noitom_tasks.py`. It maps the Noitom torso orientation and arm bones into G1
Pink IK frame targets. The robot root stays fixed; the torso task has zero
position cost and drives the three waist joints from calibration-relative
yaw, roll, and pitch. Elbow and shoulder position tasks remain optional.

Pipeline:

```text
FullBodyPose (`body.noitom` vendor)
  -> torso frame (pelvis, SPINE3, shoulders)
  -> relative torso orientation + posture-based arm targets
  -> Pink IK frame-task action [wrists, torso, optional elbows/shoulders, hands]
```

Calibration:

1. After teleop reset, retargeting clears its neutral reference.
2. Hold a stable upper-body pose; the next valid frame becomes the neutral
   reference.
3. Motion is applied relative to that neutral pose.

Default settings live in `NoitomG1Settings` and
`NoitomRetargetingSettings`. When Kit visualization is enabled, the incoming
Noitom pose is shown as a cyan stick figure anchored to the robot pelvis.

## SOMA intermediate pose

The same G1 task can consume a native SOMA body clip or fit incoming
FullBodyTracker samples to a SOMA skeleton at runtime. Both sources feed
the same SOMA-to-G1 node. Use the teleop command above after rebuilding
and installing the Isaac Capture wheel with the new retargeters.

In the Isaac Lab Python environment, make the SOMA-X SDK importable and
point the task at its downloaded body assets:

```bash
export SOMA_X_ROOT="$HOME/GitProjects/SOMA-X"
export PYTHONPATH="$SOMA_X_ROOT:${PYTHONPATH:-}"
```

Setting `SOMA_X_ROOT` selects live SOMA fitting. It uses the mean SOMA
identity unless `SOMA_IDENTITY` points to an actor identity NPZ containing
`identity_model_type` and `identity_coeffs`. The fitter aligns the shaped skeleton's bones
to measured joint directions and uses T-pose-relative orientations for twist.
Finger joints follow the hand in their rest pose. A missing pelvis produces
an absent frame. G1 holds the last action when required upper-body joints
are unavailable.

For file playback also set `SOMA_MOTION=/path/to/motion_actor_soma.npz`.
Use metric, T-pose-relative body clips in SOMA public joint order. The clip supplies the actor identity.
Playback follows simulation time, holds the final frame, and restarts on
reset. G1 establishes its neutral heading from the first valid frame;
the SOMA stream retains its original root motion.

The fixed-base solver consumes the keyed SOMA rotation controls and uses the
NVIDIA G1 scaler, joint mapping, joint limits and Newton IK solver. Heading and
root translation are removed only on the robot side. A missing upper-body target
holds the last command. The task sends 17 waist and arm angles in radians.
