#!/usr/bin/env bash
# Run one entry serially. A resumed directory must belong to that same entry.
set -euo pipefail
cd "$(dirname "$0")/.."
export PATH="${AS_PICTURED_ENV:-$PWD/.venv}/bin:$PATH"
export PYTHONDONTWRITEBYTECODE=1 OMP_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1
ulimit -c 0
agent=${2:-codex}
options=$(python -B - "$agent" "${3:-}" "${4:-}" <<'PYCODE'
import sys
from as_pictured.agents import options
model, effort = options(*sys.argv[1:], suite=True)
print(model, effort or "", sep="\t")
PYCODE
)
IFS=$'\t' read -r model effort <<< "$options"
out=${1:-"$PWD/output/$(date +%y%m%d-%H%M%S)-pilot3-$agent"}
mkdir -p "$out"
export TMPDIR=$(realpath "$out")
args=(--agent "$agent" --model "$model")
if [[ -n $effort ]]; then args+=(--effort "$effort"); fi
while read -r id; do
    existing=("$out"/*-"$id"-*)
    if [[ -d ${existing[0]} ]]; then
        [[ ${#existing[@]} == 1 && -s ${existing[0]}/video/replay/2x.mp4 ]] || {
            echo "Incomplete or duplicate run for $id in $out" >&2; exit 1; }
        python -B - "${existing[0]}" "$agent" "$model" "$effort" "$id" <<'PY'
from as_pictured.leaderboard import audit
from pathlib import Path
import sys
row = audit(Path(sys.argv[1]))
if [row["harness"], row["model"], row["effort"] or "", row["task"]] != sys.argv[2:]:
    raise ValueError("Existing run differs from requested entry or task")
print(row)
PY
        continue
    fi
    echo "$(date -Iseconds) starting $id"
    as-pictured --task "$id" "${args[@]}" --output "$out" </dev/null 2>&1 | tee "$out/$id.log"
done < splits/organizeit_pilot3.txt
python -m as_pictured.leaderboard "$out"
