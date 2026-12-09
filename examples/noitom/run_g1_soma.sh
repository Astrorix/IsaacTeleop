#!/usr/bin/env bash
# SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
# SPDX-License-Identifier: Apache-2.0

set -euo pipefail
example_dir="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
repo_root="$(cd "$example_dir/../.." && pwd)"
export ISAACCAPTURE_PYTHON="${ISAACCAPTURE_PYTHON:-$repo_root/.venv/bin/python}"
export SOMA_X_ROOT="${SOMA_X_ROOT:-$HOME/GitProjects/SOMA-X}"
export SOMA_RETARGETER_PYTHON="${SOMA_RETARGETER_PYTHON:-$HOME/GitProjects/soma-retargeter/.venv/bin/python}"
lab_python="${ISAACLAB_PYTHON:-$HOME/IsaacLab/.venv/bin/python}"

unset PYTHONPATH
if ! "$ISAACCAPTURE_PYTHON" -m isaaccapture.cloudxr.service status >/dev/null; then
    "$ISAACCAPTURE_PYTHON" -m isaaccapture.cloudxr.service start
fi
source "$HOME/.cloudxr/run/cloudxr.env"
exec "$lab_python" -u "$example_dir/python/isaaccapture_examples/noitom/g1_desktop.py" --visualizer newton_gl "$@"
