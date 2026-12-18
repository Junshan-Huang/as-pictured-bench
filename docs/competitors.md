# Related benchmarks (surveyed 2026-12-17)

| benchmark | goal | real-time / speed | frontier LLM agents | VLAs | gap we fill |
|---|---|---|---|---|---|
| [Vals AI Robo-bench](https://www.vals.ai/benchmarks/robo_bench) | text GOAL.md | yes, 3 min wall clock, time to first move | yes (Codex, Claude Code, ...) | no | goal **image**, whole-table rearrangement, VLAs on the same tasks |
| [VIMA-Bench](https://arxiv.org/abs/2210.03094) | multimodal prompt incl. goal scene | no | no | partial | realistic objects, timing |
| [AI2-THOR Rearrangement](https://arxiv.org/abs/2206.13396) | walkthrough of goal layout | no | no | no | single goal image, tabletop manipulation |
| [Open6DOR V2](https://arxiv.org/abs/2604.09781) | text, 6-DoF placement | no | yes | no | image goal |
| [RoboArena](https://arxiv.org/abs/2506.18123) / [NVIDIA RoboLab](https://research.nvidia.com/labs/srl/projects/robolab/leaderboard.html) | text | RoboLab reports EE speed | no | yes | image goal, LLM agents |
| [Embodied efficiency metrics](https://arxiv.org/abs/2603.19131) | text | completion time, path length | no | yes | a benchmark, not only a metric proposal |

Framing hook: Epoch AI finds robots are typically 3–10x slower than humans
([report](https://epoch.ai/blog/where-autonomy-works-evaluating-robot-capabilities-in-2026/)).
