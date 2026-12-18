"""Pick one tidy/messy pair per OrganizeIt group_id -> splits/organizeit_v1.{txt,csv}.

The 1,000 OrganizeIt scenes come in 100 groups of 10 (same layout template,
different table textures / instances). One scene per group gives 100 scenes that
cover all 10 scenarios and 72 activities with no near-duplicates.
Selection is a deterministic hash of (seed, id), so it is reproducible.
"""
import argparse, csv, hashlib, collections
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]

def key(seed, sid):
    return hashlib.sha256(f"{seed}:{sid}".encode()).hexdigest()

def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("--index", default=ROOT / "data/raw/organizeit_hf/metadata/scene_index.csv")
    p.add_argument("--seed", default="as_pictured_v1")
    p.add_argument("--name", default="organizeit_v1")
    p.add_argument("--exclude", nargs="*", default=[], help="ids to skip (e.g. unreachable for the Panda)")
    a = p.parse_args()
    rows = list(csv.DictReader(open(a.index, encoding="utf-8-sig")))
    groups = collections.defaultdict(list)
    for r in rows:
        if r["id"] not in a.exclude:
            groups[r["group_id"]].append(r)
    picked = sorted((min(g, key=lambda r: key(a.seed, r["id"])) for g in groups.values()), key=lambda r: r["id"])
    out = ROOT / "splits"
    (out / f"{a.name}.txt").write_text("".join(r["id"] + "\n" for r in picked))
    with open(out / f"{a.name}.csv", "w", newline="") as f:
        w = csv.DictWriter(f, fieldnames=list(picked[0].keys())); w.writeheader(); w.writerows(picked)
    print(f"{len(picked)} scenes -> splits/{a.name}.txt")
    print("scenarios:", dict(collections.Counter(r["scenario"] for r in picked)))
    print("objects:", dict(sorted(collections.Counter(int(r["objects"]) for r in picked).items())))

if __name__ == "__main__":
    main()
