<h1 align="center">As Pictured: A Real-Time Benchmark for<br> Goal-Image-Conditioned Robotic Manipulation</h1>

<p align="center">
  <b>Can a robot rearrange a table to match a single goal image?</b><br>
  Designed to evaluate VLMs, WAMs, and VLAs in real time. Powered by <a href="https://github.com/ctbfl/SimpleRUA">SimpleRUA</a>.
</p>

<p align="center">
  <picture>
    <source media="(max-width: 620px)" srcset="docs/media/pilot-mobile.png">
    <img src="docs/media/pilot.png" width="100%" alt="OrganizeIt pilot ranked by As Pictured Score. The table below lists each model and harness with all seven metrics.">
  </picture>
</p>

<!-- leaderboard:start -->

| Model + Harness | APS | Task<br>Progress | Time<br>Elapsed | Position<br>Error | Rotation<br>Error | Input<br>Tokens | Output<br>Tokens |
|:---|---:|---:|---:|---:|---:|---:|---:|
| **GPT-6.3-Astra**&nbsp;<sub>(high)</sub><br><sub>+ Codex</sub> | **98.47** | 100.00% | 18:46 | 3.35&nbsp;mm | 3.52° | 5,665,053 | 10,894 |
| **Claude&nbsp;Fable&nbsp;5.2**&nbsp;<sub>(high)</sub><br><sub>+ Claude Code</sub> | **64.53** | 57.62% | 36:14 | 112.15&nbsp;mm | 40.11° | 10,953,282 | — |
| **Gemini&nbsp;4&nbsp;Hydrogen**&nbsp;<sub>(high)</sub><br><sub>+ Antigravity CLI</sub> | **61.13** | 58.10% | 39:52 | 117.29&nbsp;mm | 41.74° | 34,456,187 | 250,829 |
| **Gemini&nbsp;4&nbsp;Neon**&nbsp;<sub>(high)</sub><br><sub>+ Antigravity CLI</sub> | **58.49** | 57.38% | 45:00 | 146.15&nbsp;mm | 56.78° | 17,308,412 | 220,732 |
| **Claude&nbsp;Opus&nbsp;5.5**&nbsp;<sub>(medium)</sub><br><sub>+ Claude Code</sub> | **50.99** | 38.10% | 37:14 | 120.49&nbsp;mm | 69.41° | 26,564,832 | 54,817 |
| **DeepSeek&nbsp;V4.1&nbsp;Flash**&nbsp;<sub>(high)</sub><br><sub>+ DeepSeek Harness</sub> | **9.01** | 8.33% | 45:00 | 266.60&nbsp;mm | 83.97° | 40,761,035 | 426,601 |
| **Qwen3.8-Flash-Next**&nbsp;<sub>(xhigh)</sub><br><sub>+ Qwen Code</sub> | **0.00** | 0.00% | 45:00 | 287.30&nbsp;mm | 100.38° | 8,724,116 | 249,189 |

<!-- leaderboard:end -->

Task Progress is the percentage of objects placed correctly. Scores and errors are scene averages. Time (mm:ss) and [reported tokens](docs/protocol.md#pilot-results) are totals. [View per-scene results](docs/organizeit-pilot.csv).

## Why goal images, and why real time

**As Pictured** gives the agent a robot arm, a messy table and one **goal image**. The image alone specifies where each object belongs. The agent sees the current camera view and measured robot state. Only the evaluator has access to object poses.

The first pilot uses three [OrganizeIt](https://ru-arcl.github.io/OrganizeIt/) scenes and seven [model and harness combinations](#harnesses). WAM and VLA evaluations are planned.

- **A picture is the natural spec for "put it back like this".** Small features can make a half turn difficult to distinguish. The task tests visual grounding, correspondence and spatial planning together.
- **Real time makes the number meaningful.** Two agents can reach the same final layout in 30 seconds and 10 minutes. We report elapsed task time separately from APS. Inference, tool calls and motion all count.
- **One row per base model × agent harness.** Each agent keeps its own planning and context management. SimpleRUA supplies the same robot tools, workspace permissions and clock to every entry.

The [development roadmap](docs/roadmap.md) describes how we plan to expand goal-image tasks and measure deployment time across parallel evaluations.

## Task

| | |
|---|---|
| **Start** | `messy.json`: a SAPIEN tabletop scene with a Franka Panda and a fixed scene camera |
| **Goal** | The `tidy.json` layout rendered from the same camera, shown to the agent as an image |
| **Agent sees** | Task text, goal image, robot spec and live camera frames (RGB + measured robot state) |
| **Agent controls** | `move_j`, `move_l`, `move_xyzyaw`, `gripper`, plus `observe`, `observe_goal`, `view_image`, `solve_ik`. No grasp macros, no planner, no privileged poses |
| **Workspace** | Writable per-episode `work/`, read-only images in `obs/`, sandboxed Python and Bash via `run` |
| **Ends** | The agent finishes or the task clock reaches 900 s, whichever comes first |
| **Scored** | Automatically, against `tidy.json` (see [protocol](docs/protocol.md)) |

### Metrics

| Metric | |
|---|---|
| **APS ↑** | Fraction of the initial layout gap closed, scaled to 0–100 and averaged across scenes |
| **Mean position error ↓** | Mean Euclidean distance between matched 3D centres in mm |
| **Mean rotation error ↓** | Mean shortest 3D rotation to an equivalent target orientation in degrees |
| **Success rate** | Fraction of scenes satisfying the one-second stability check at the final frame |
| **Task Progress** | Fraction of objects placed at the end of the episode (partial credit) |
| **Time elapsed** | Task seconds until agent exit or timeout |
| **Speed-adjusted score** (future) | `success × min(1, T_human / T)` |
| **Position accuracy** | Separately matched using only planar and height errors |

All final metrics use the last recorded frame at agent exit or timeout. The agent can keep adjusting the layout after reaching full placement. The private `trace/trajectory.parquet` records progress and current success at every camera frame. APS compares the final layout with the initial frame. It uses the shortest 3D rotation to an equivalent goal orientation, so a horizontal or inverted goal can earn full credit. Identical assets are matched to maximize total pose credit. See the [APS formula](docs/protocol.md#as-pictured-score-aps).

The main table takes an unweighted mean of scene scores. The two raw errors share a separate placement-based matching. We also report pooled errors over individual objects. The suite auditor computes APS from the saved poses at tick zero and `scored_tick`.

The pilot allows 3 cm of planar error, 2 cm of height error, 15° of tilt and 20° of yaw. The scorer uses the [nearest equivalent goal orientation](docs/protocol.md#asset-orientation) for each asset. For example, the brush pen can roll around its long axis while its tip direction still matters. The asset rules live in `configs/organizeit_assets.toml`.

## Data

The active pilot uses `splits/organizeit_pilot3.txt` in order. It contains the study desk (oi_0610, four objects), vanity (oi_0777, seven) and condiments (oi_0238, ten). The 16- and 32-scene lists are reserved for potential future work.

### OrganizeIt pool of 100 scenes

[OrganizeIt-Dataset](https://huggingface.co/datasets/JunshanHuang/OrganizeIt-Dataset) (CC BY 4.0) has 1,000 tabletop scenes. Each one is a human-authored **messy/tidy pair** spanning 10 settings and 72 daily activities. The scenes come in 100 groups of 10: each group shares a layout template and varies in table texture and object instances.

`organizeit_v1` takes **one scene per group**, so it has 100 tidy/messy pairs and no near-duplicates. [`scripts/make_split.py`](scripts/make_split.py) makes the selection deterministically with a hash of the seed and scene ID.

| Scenario | # | | Objects | # |
|---|---|---|---|---|
| study_desk | 20 | | 4–5 | 17 |
| kitchen_countertop | 18 | | 6–7 | 47 |
| living_room_table | 16 | | 8–9 | 16 |
| dining_table | 11 | | 10–13 | 20 |
| kids_craft_table | 9 | | | |
| bedroom_table | 7 | | | |
| breakfast_bar | 6 | | | |
| office_desk | 5 | | | |
| reception_desk / tea_station | 4 / 4 | | | |

The ID list is in [`splits/organizeit_v1.txt`](splits/organizeit_v1.txt), and the metadata is in `splits/organizeit_v1.csv`. If the oracle run finds scenes the Panda cannot reach, they are swapped out with `--exclude` and the split is regenerated.

### More branches

OrganizeIt is the first source. Each module in `src/as_pictured/sources/` supplies a starting layout and a target layout. Possible extensions include the following tasks.

- **Cross-view:** the goal is photographed from a different camera.
- **Generated goal:** the goal comes from an image model, as in the OrganizeIt pipeline.
- **Real robot:** a UR5e subset.

## Run the pilot

Use Linux x86-64 with an NVIDIA GPU, Vulkan, FFmpeg, ffprobe and DejaVu fonts. The sandbox needs a systemd user session, Landlock ABI 4 or later and a system Python at `/usr/bin/python3`. Install `uv` and the Hugging Face CLI (`hf`) first. Allow space for the 10 GB dataset archive, about 14 GB of extracted data and your recordings.

```sh
git clone https://github.com/ctbfl/as-pictured-bench.git
cd as-pictured-bench
scripts/setup_data.sh
scripts/setup_env.sh
source .venv/bin/activate
SIMPLE_RUA_SANDBOX_TESTS=1 python -B -m unittest discover -s external/SimpleRUA/tests -p test_sandbox.py -v
SIMPLE_RUA_GPU_TESTS=1 python -B -m unittest discover -s tests -v
```

Fresh installs use [SimpleRUA 158c013](https://github.com/ctbfl/SimpleRUA/tree/158c013da36b5c52d252c45380495f6b0e91d845). For an existing checkout, update `external/SimpleRUA` to this revision before running `scripts/setup_env.sh`. The setup scripts leave existing checkouts in place. Set `AS_PICTURED_ENV` to an absolute path before setup to use a different environment, then activate it in place of `.venv`.

### Check the simulator without model calls

```sh
as-pictured --task oi_0610 --agent scripted
```

The scripted agent checks the camera, arm and gripper. Its recording is excluded from the leaderboard.

### Run a model

Install and authenticate the [chosen CLI](#harnesses). Live runs send observations to the selected provider and may incur charges. Keep raw traces private. For example, to run the three scenes serially with Codex, use the following commands.

```sh
suite="$PWD/output/$(date +%y%m%d-%H%M%S)-pilot3-codex"
scripts/run_suite.sh "$suite" codex gpt-6.3-astra high
```

The optional suite arguments are `OUTPUT_DIR AGENT MODEL [EFFORT]`. Codex and Claude Code accept an explicit effort. Claude Code keeps its native setting when effort is omitted. Reusing an existing directory audits complete attempts and stops on incomplete runs or a mismatched entry. A suite contains `episodes.csv`, `objects.csv`, `scoring.json` and `summary.json`. Each attempt keeps camera views, original footage, a 2× replay, the launch configuration, the original final report and private evaluator traces.

The standard 2× video shows the goal and feedback images above agent updates and tool calls. The full task instruction and evaluation timeline remain in `video/replay/index.json`.

For [host timing and request audits](docs/host_logging.md), inspect `trace/host_events.parquet`, `trace/model_requests.jsonl` and `trace/model_usage.json`. Codex records each identifiable request and reconciles its token counts against native turn receipts. Missing evidence stays unknown. Run `python -m simple_rua.recording.requests RUN NEW_DIRECTORY` to audit a saved episode without modifying it.

For [frame-by-frame analysis](docs/protocol.md#private-frame-data), open `trace/trajectory.parquet`. Each row combines the original camera frame number, object poses, seven arm joints, both finger positions, gripper gap, contact flags, TCP pose and evaluation. Replay and audit also accept earlier JSONL recordings.

## Audit a completed suite without model calls

Use the output directory from your own three-scene run. The pilot recordings and private session logs are excluded from this repository.

```sh
python -B -m as_pictured.leaderboard "$suite"
```

The auditor checks the original score at every recorded frame before evaluating with current asset metadata. It writes rescored results separately. To regenerate a corrected 2× overlay, run `python -B scripts/export_rescore.py RUN_DIR` for an affected attempt. The original recording and scoring record stay intact.

## Harnesses

| Model | CLI tested | Status | Live credentials or settings |
|---|---|---|---|
| GPT-6.3-Astra | Codex 0.178.0 | Three scenes with earlier contact settings | Local Codex login |
| Claude Opus 5.5 | Claude Code 2.1.352 | Three scenes with repaired object bases | Existing Claude Code login or ANTHROPIC_API_KEY |
| Claude Fable 5.2 | Claude Code 2.1.352 | Three scenes with repaired object bases | Existing Claude Code login or ANTHROPIC_API_KEY |
| DeepSeek V4.1 Flash 1214 | DeepSeek Harness 0.3.0-rc.3 | Three scenes with repaired object bases | DEEPSEEK_API_KEY |
| Gemini 4 Hydrogen High | Antigravity CLI 1.6.0 | Three scenes with repaired object bases | Local Antigravity login and AGY_USE_LOGIN=1 |
| Gemini 4 Neon High | Antigravity CLI 1.6.0 | Three scenes with repaired object bases | Local Antigravity login and AGY_USE_LOGIN=1 |
| Qwen3.8-Flash-Next Q8_0 | Qwen Code 0.30.6 | Three scenes with repaired object bases | Local llama.cpp b13435, QWEN_BASE_URL and a local bearer token |

Compare entries only when their contact settings and asset geometry match. Changing a collision shape changes the trajectory and requires a fresh run.

Each CLI has a registered harness adapter. The shared supervisor supplies the task, robot specification, first observation, opening image paths and allowed tools. The adapter handles native image delivery, session configuration and event parsing. The Fable and Neon runs use this interface. The original 15 runs predate it. See the [harness integration guide](docs/harnesses.md).

Run Fable and Neon with separate output directories. The Neon model ID selects high effort.

```sh
bash scripts/run_suite.sh "$PWD/output/$(date +%y%m%d-%H%M%S)-fable" claude claude-fable-5-2 high
AGY_USE_LOGIN=1 bash scripts/run_suite.sh "$PWD/output/$(date +%y%m%d-%H%M%S)-neon" agy gemini-4-neon-high
```

The Claude suite defaults to `claude-opus-5-5`. Each episode starts a single `claude -p` process with its own UUID. Tool calls, images and follow-up requests share that conversation. The next episode starts a new process with a fresh workspace and MCP server. Sessions end with the episode. Only the benchmark keeps the event log. The CLI uses the existing login in restricted mode when no API key is supplied. Setting ANTHROPIC_API_KEY selects API billing in bare mode. Offline tests use an isolated local endpoint.

For the remaining examples, set `out` to a new directory for each entry. To use an Antigravity account over SSH, sign in with `agy login` and run
`AGY_USE_LOGIN=1 bash scripts/run_suite.sh "$out" agy gemini-4-hydrogen-high`
from a session with `SSH_TTY` set. The adapter creates a separate home and
conversation per scene. It temporarily links the CLI login file during the
episode. Antigravity saves MCP images as files. A PreToolUse hook allows the
robot tools and restricts `read_file` to this episode's two opening PNGs and
generated PNGs in that conversation.
Review decisions in `trace/permissions.jsonl`. Without `AGY_USE_LOGIN=1`,
the live API relay requires `GEMINI_API_KEY`. The offline fixture uses the relay.

For the official DeepSeek API, set `DEEPSEEK_API_KEY` in the launch environment and run `bash scripts/run_suite.sh "$out" dsh deepseek-flash` with a new output directory. Each episode has a separate DSH home and session. Save the model catalog entry with the results because the API alias can refer to newer releases over time.

For the local Qwen entry, serve the ggml-org Q8_0 model and its matching vision projector with a 262144-token context and a single slot. Set `QWEN_BASE_URL` to the loopback endpoint ending in `/v1` and supply the local server's bearer token through `DASHSCOPE_API_KEY`. Run `bash scripts/run_suite.sh "$out" qwen Qwen3.8-Flash-Next-Q8_0`. Qwen Code starts a fresh session per scene and receives both images through robot tools after the clock starts. Report the quantization, serving hardware and measured throughput with the score because local decoding consumes task time.

The runner searches `external/agent-cli/bin`, the local Node packages and your `PATH`. To install the tested DeepSeek Harness and Qwen Code versions, run the following command.

```sh
npm install --prefix "$PWD/external/agent-cli" --ignore-scripts --save-exact --no-audit --no-fund node-linux-x64@24.24.0 @deepseek-ai/dsh@0.3.0-rc.3 @qwen-code/qwen-code@0.30.6
```

### Test a CLI without a live model

With OpenCode 2.6.3 on your `PATH`, run the following check. The real CLI talks to a scripted provider on the loopback interface. The test checks the PNG bytes, tool list, session ID and motion feedback in the simulator. It does not measure model performance.

```sh
dest="$PWD/output/$(date +%y%m%d-%H%M%S)-opencode-test"
python -B scripts/check_adapters.py --simulate opencode "$dest"
```

The same check also supports `claude`, `dsh`, `qwen` and `agy` with their respective CLIs installed. Use a new output directory for each run. The [pilot notes](docs/launch_plan.md) describe the recorded experiments and the [protocol](docs/protocol.md) covers scoring and comparability.

## Related work

See the [benchmark comparison](docs/competitors.md) for other task definitions, observation formats and timing conventions.

## Credits and licenses

- Model icons from [Lobe Icons](https://github.com/lobehub/lobe-icons) ([MIT license](docs/media/LOBE-ICONS-LICENSE)).
- Harness: [SimpleRUA](https://github.com/ctbfl/SimpleRUA) (Apache-2.0).
- Scenes: [OrganizeIt-Dataset](https://huggingface.co/datasets/JunshanHuang/OrganizeIt-Dataset), whose annotations and layouts are CC BY 4.0. Models and textures keep their upstream licenses.

Please cite OrganizeIt if you use these scenes:

```bibtex
@inproceedings{huang2027organizeit,
  title     = {{OrganizeIt}: Compiling Generated Images into Tidy Tabletop Arrangements},
  author    = {Huang, Junshan and Ke, Xiyu and Li, Jintong and Liu, Litao and
               Zhang, Duo and Yu, Jingjin},
  booktitle = {Proceedings of the AAAI Conference on Artificial Intelligence},
  year      = {2027},
  eprint    = {2612.04581},
  archivePrefix = {arXiv},
  primaryClass  = {cs.RO}
}
```
