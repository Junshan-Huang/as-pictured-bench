#!/usr/bin/env bash
# Install a standalone SensorCamera environment from a private wheel build.
set -euo pipefail
dist=${1:?Pass the directory containing both SDK 9.0 wheels}
out=${2:-output/$(date +%y%m%d-%H%M%S)-optix90-env}
req=$(dirname "$0")/requirements.txt
wheels=("$dist"/{pyoptix-9.1.2,warp_optix-0.3.3}+asp.sdk90-cp312-cp312-linux_x86_64.whl)
for wheel in "${wheels[@]}"; do
    [[ -f "$wheel" ]] || { echo "Missing $wheel" >&2; exit 1; }
done
warp='https://github.com/NVIDIA/warp/releases/download/v1.20.1/warp_lang-1.20.1%2Bcu12-py3-none-manylinux_2_28_x86_64.whl#sha256=14042fd2f40010f0a1a2cc4d1e5458b27612861a23585127ea34c826b822014f'
mkdir -p "$out/tmp"
export TMPDIR="$(realpath "$out/tmp")"
export UV_CACHE_DIR="$TMPDIR/uv"
uv venv --python 3.12 "$out/env"
py=$out/env/bin/python
grep -Ev '^(ovrtx|ovstage|usd-core|pyglet|warp-lang)==' "$req" > "$TMPDIR/camera.txt"
uv pip install --python "$py" -r "$TMPDIR/camera.txt" "$warp" "${wheels[@]}"
uv pip check --python "$py"
