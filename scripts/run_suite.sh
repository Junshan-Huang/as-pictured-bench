#!/usr/bin/env bash
# Usage: run_suite.sh OUT [AGENT [MODEL [EFFORT [SPLIT]]]] [--dry-run]
# A resumed directory must belong to that same entry.
set -euo pipefail
cd "$(dirname "$0")/.."
export PATH="${AS_PICTURED_ENV:-$PWD/.venv}/bin:$PATH"
export PYTHONDONTWRITEBYTECODE=1 OMP_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1
ulimit -c 0
dry_run=false
if [[ ${!#} == --dry-run ]]; then
    dry_run=true
    set -- "${@:1:$#-1}"
fi
(( $# <= 5 )) || { echo "Expected OUT AGENT MODEL EFFORT SPLIT" >&2; exit 2; }
agent=${2:-codex}
split=${5:-organizeit_pilot3}
[[ $split =~ ^[a-zA-Z0-9_-]+$ ]] || { echo "Invalid split: $split" >&2; exit 2; }
mapfile -t tasks < "splits/$split.txt"
(( ${#tasks[@]} > 0 )) || { echo "Empty split: $split" >&2; exit 2; }
declare -A seen=()
for id in "${tasks[@]}"; do
    [[ $id =~ ^oi_[0-9]{4}$ && ! -v seen[$id] ]] || {
        echo "Invalid or repeated task: $id" >&2; exit 2; }
    seen[$id]=1
    for file in messy.json tidy.json; do
        [[ -s data/raw/OrganizeIt-Dataset/organize_it_dataset/$id/$file ]] || {
            echo "Missing $id/$file" >&2; exit 2; }
    done
done
options=$(python -B - "$agent" "${3:-}" "${4:-}" <<'PYCODE'
import sys
from as_pictured.agents import options
model, effort = options(*sys.argv[1:], suite=True)
print(model, effort or "", sep="\t")
PYCODE
)
IFS=$'\t' read -r model effort <<< "$options"
out=${1:-"$PWD/output/$(date +%y%m%d-%H%M%S)-$split-$agent"}
args=(--agent "$agent" --model "$model")
if [[ -n $effort ]]; then args+=(--effort "$effort"); fi
if $dry_run; then
    for id in "${tasks[@]}"; do
        printf '%q ' as-pictured --task "$id" "${args[@]}" --output "$out"
        echo
    done
    printf '%q ' python -m as_pictured.leaderboard "$out" --split "$split"
    echo
    exit 0
fi
mkdir -p "$out"
export TMPDIR=$(realpath "$out")
for id in "${tasks[@]}"; do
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
done
python -m as_pictured.leaderboard "$out" --split "$split"
