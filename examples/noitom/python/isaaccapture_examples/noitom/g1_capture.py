# SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
# SPDX-License-Identifier: Apache-2.0

"""Publish fixed-base G1 commands to the Isaac Lab desktop example."""

import json
import os
import socket
import sys
import time
from contextlib import closing

from isaaccapture.deviceio import TrackerVendor
from isaaccapture.retargeters.G1.soma_newton import G1_UPPER_JOINTS, SomaToNewtonG1
from isaaccapture.retargeters.soma import SomaSkeleton
from isaaccapture.retargeters.soma.nodes import FullBodyToSoma
from isaaccapture.retargeting_engine.deviceio_source_nodes import FullBodySource
from isaaccapture.retargeting_engine.interface import OutputCombiner
from isaaccapture.teleop_session_manager import (
    PluginConfig,
    TeleopSession,
    TeleopSessionConfig,
)
from isaaccapture_examples.noitom.record_noitom_full_body import (
    DEFAULT_COLLECTION_ID,
    DEFAULT_MAX_FLATBUFFER_SIZE,
    NOITOM_VENDOR_ID,
    PLUGIN_NAME,
    PLUGIN_ROOT_ID,
    _plugin_search_paths,
)


def main(channel):
    vendor = TrackerVendor(
        NOITOM_VENDOR_ID,
        {
            "collection_id": DEFAULT_COLLECTION_ID,
            "max_flatbuffer_size": str(DEFAULT_MAX_FLATBUFFER_SIZE),
        },
    )
    body = FullBodySource("body", vendor)
    skeleton = SomaSkeleton.from_identity(os.environ["SOMA_X_ROOT"])
    fit = FullBodyToSoma(skeleton, check_continuity=True, t_pose_axes=True)
    fitted = fit.connect({"body": body.output(FullBodySource.FULL_BODY)})
    plugin = PluginConfig(
        PLUGIN_NAME, PLUGIN_ROOT_ID, _plugin_search_paths(), required=True
    )
    with closing(SomaToNewtonG1(os.environ["SOMA_RETARGETER_PYTHON"])) as solver:
        graph = solver.connect({"soma": fitted.output("soma")})
        pipeline = OutputCombiner(
            {"action": graph.output("action"), "pose": fitted.output("soma")}
        )
        config = TeleopSessionConfig(
            app_name="NoitomG1Desktop", pipeline=pipeline, plugins=[plugin]
        )
        with TeleopSession(config) as session:
            channel.setblocking(False)
            while True:
                start = time.monotonic()
                result = session.step()
                if not result["pose"].is_none:
                    targets = result["action"][0].tolist()
                    message = json.dumps(
                        (start, G1_UPPER_JOINTS, targets), allow_nan=False
                    )
                    try:
                        channel.send(message.encode())
                    except BlockingIOError:
                        pass
                time.sleep(max(0, 1 / 30 - (time.monotonic() - start)))


if __name__ == "__main__":
    with socket.socket(fileno=int(sys.argv[1])) as channel:
        main(channel)
