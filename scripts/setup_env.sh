#!/usr/bin/env bash
# Python 3.11 environment for SAPIEN and the separate system Python used by run.
set -euo pipefail
cd "$(dirname "$0")/.."
ENV=${AS_PICTURED_ENV:-"$PWD/.venv"}
[[ -x "$ENV/bin/python" ]] || uv venv --python 3.11 "$ENV"
uv pip install --python "$ENV/bin/python" -e 'external/SimpleRUA[sim,trajectory]' -e . "setuptools<81"
"$ENV/bin/python" -B -c 'import pyarrow.parquet; from simple_rua.agents import HARNESSES; from simple_rua.recording.trajectory import write_trajectory'
"$ENV/bin/simple-rua" doctor
uv pip install --python /usr/bin/python3 --target "$ENV/agent-site" numpy==1.26.4 Pillow==13.0.0 scipy==1.17.1
