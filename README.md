<h1 align="center">As Pictured: A Real-Time Benchmark for<br> Goal-Image-Conditioned Robotic Manipulation</h1>

<p align="center">
  <b>Can a robot rearrange a table to match a single goal image?</b><br>
  Designed to evaluate VLMs, WAMs, and VLAs in real time. Powered by <a href="https://github.com/junshan-huang/SimpleRUA">SimpleRUA</a>.
</p>

<p align="center">
  <picture>
    <source media="(max-width: 620px)" srcset="docs/media/organizeit-mobile.png">
    <img src="docs/media/organizeit.png" width="100%" alt="As Pictured Score across eight OrganizeIt scenes. The chart shows Final Match, Efficiency and Total Time for each model and harness.">
  </picture>
</p>

## OrganizeIt results · 8 scenes · 9 entries

<!-- leaderboard:start -->

| Model + Harness | APS | Final<br>Match | Efficiency<br>Score | Task<br>Progress | Total<br>Time | Position<br>Error | Rotation<br>Error | Input<br>Tokens | Output<br>Tokens |
|:---|---:|---:|---:|---:|---:|---:|---:|---:|---:|
| **GPT-6.3&nbsp;Astra**&nbsp;<sub>(high)</sub><br><sub>+ Codex</sub> | **89.40** | 97.77 | 81.04 | 96.88% | 0:45:03 | 2.35&nbsp;mm | 7.16° | 23,752,165 | 46,812 |
| **Claude&nbsp;Opus&nbsp;5.6**&nbsp;<sub>(high)</sub><br><sub>+ Claude Code</sub> | **83.97** | 99.81 | 68.13 | 100.00% | 1:08:54 | 1.66&nbsp;mm | 0.85° | 27,872,521 | 357,441 |
| **GPT-6.2&nbsp;Sol**&nbsp;<sub>(high)</sub><br><sub>+ Codex</sub> | **81.26** | 93.13 | 69.40 | 90.18% | 1:13:09 | 5.88&nbsp;mm | 15.03° | 45,491,284 | 120,210 |
| **Claude&nbsp;Sonnet&nbsp;5.6**&nbsp;<sub>(high)</sub><br><sub>+ Claude Code</sub> | **71.86** | 93.75 | 49.96 | 92.59% | 1:38:27 | 15.01&nbsp;mm | 8.86° | 55,347,312 | 617,273 |
| **Claude&nbsp;Opus&nbsp;5.5**&nbsp;<sub>(high)</sub><br><sub>+ Claude Code</sub> | **68.55** | 77.85 | 59.25 | 69.73% | 1:00:29 | 40.14&nbsp;mm | 24.83° | 30,882,430 | 288,308† |
| **Gemini&nbsp;4&nbsp;Neon**&nbsp;<sub>(high)</sub><br><sub>+ Antigravity</sub> | **63.47** | 89.61 | 37.33 | 88.21% | 1:50:17 | 33.99&nbsp;mm | 7.04° | 39,458,539 | 522,623 |
| **Claude&nbsp;Fable&nbsp;5.2**&nbsp;<sub>(high)</sub><br><sub>+ Claude Code</sub> | **58.74** | 77.14 | 40.35 | 76.03% | 1:49:33 | 67.61&nbsp;mm | 17.08° | 34,675,506 | 524,844† |
| **Gemini&nbsp;Helium**&nbsp;<sub>(high)</sub><br><sub>+ Antigravity</sub> | **58.55** | 75.96 | 41.13 | 72.50% | 1:47:17 | 59.08&nbsp;mm | 16.24° | 95,292,655 | 642,947 |
| **DeepSeek&nbsp;V4.1&nbsp;Flash**&nbsp;<sub>(high)</sub><br><sub>+ OpenCode</sub> | **29.12** | 40.34 | 17.91 | 35.30% | 2:00:00 | 172.46&nbsp;mm | 44.56° | 107,065,563 | 963,391 |

<!-- leaderboard:end -->

**APS is the average of Final Match and Efficiency Score.** Each of the [eight scenes](splits/organizeit_candidate8.txt) has a 900-second budget. Scores, pose errors and Task Progress are scene averages. Total Time (h:mm:ss) and token counts cover all eight scenes. [View per-scene results](docs/organizeit-8.csv).

† Output totals include estimates for one Opus 5.5 scene and six Fable 5.2 scenes. [Measurement notes](docs/protocol.md#eight-scene-results)

## Why goal images, and why real time

**As Pictured** gives the agent a robot arm, a messy table and one **goal image**. The image alone specifies where each object belongs. The agent sees the current camera view and measured robot state. Only the evaluator has access to object poses.

The leaderboard compares nine model and harness combinations on [OrganizeIt](https://ru-arcl.github.io/OrganizeIt/). WAM and VLA evaluations are planned.

- **A picture is the natural spec for "put it back like this".** Small features can make a half turn difficult to distinguish. The task tests visual grounding, correspondence and spatial planning together.
- **Real time makes the number meaningful.** Two agents can reach the same final layout in 30 seconds and 10 minutes. Efficiency Score rewards the agent that gets there sooner. Inference, tool calls and motion all count.
- **One row per base model × agent harness.** Each agent keeps its own planning and context management. SimpleRUA supplies the same robot tools, workspace permissions and clock to every entry.

The [development roadmap](docs/roadmap.md) describes how we plan to expand goal-image tasks and measure deployment time across parallel evaluations.

## Task

| | |
|---|---|
| **Start** | `messy.json`: a SAPIEN tabletop scene with a Franka Panda and a fixed scene camera |
| **Goal** | The `tidy.json` layout rendered from the same camera, shown to the agent as an image |
| **Agent sees** | Task text, goal and initial images, [camera and robot calibration](docs/calibration.md), live RGB and measured robot state |
| **Agent controls** | `move_j`, `move_l`, `move_xyzyaw`, `gripper`, plus `execute`, `observe`, `observe_goal`, `view_image`, `get_robot_spec` and `solve_ik`. No grasp macros, no planner, no privileged poses |
| **Workspace** | Writable per-episode `work/`, read-only images in `obs/`, sandboxed Python and Bash via `run` |
| **Ends** | The agent finishes or the task clock reaches 900 s, whichever comes first |
| **Scored** | Automatically, against `tidy.json` (see [protocol](docs/protocol.md)) |

### Metrics

| Metric | |
|---|---|
| **APS ↑** | Overall score on a 0–100 scale, with equal weight on Final Match and Efficiency Score |
| **Final Match ↑** | Percentage of the initial gap to the goal closed at submission or timeout |
| **Efficiency Score ↑** | Average match over the full time budget, with the final layout held after an early finish |
| **Mean position error ↓** | Mean Euclidean distance between matched 3D centres in mm |
| **Mean rotation error ↓** | Mean shortest 3D rotation to an equivalent target orientation in degrees |
| **Success rate** | Fraction of scenes satisfying the one-second stability check at the final frame |
| **Task Progress** | Fraction of objects placed at the end of the episode (partial credit) |
| **Total Time ↓** | Sum of task times to agent exit or timeout, excluding logged renderer pauses |
| **Position accuracy** | Separately matched using only planar and height errors |

The evaluator computes **Goal Match** from the saved object poses at every frame. It finds the best one-to-one assignment of identical assets and uses the shortest 3D rotation to an equivalent goal. A horizontal or inverted goal can earn full credit. If an object slips, Goal Match can fall again. See the [APS formula and worked example](docs/protocol.md#as-pictured-score-aps).

For **Task Progress**, a placement must be within 30 mm in the plane, 20 mm in height, 15° in tilt and 20° in yaw after accounting for [asset symmetry](docs/protocol.md#asset-orientation). The brush pen can roll about its long axis. The notebook on the study desk must face the correct way. The [asset settings](configs/organizeit_assets.toml) apply to every entry.

## Data

The [eight-scene split](splits/organizeit_candidate8.txt) covers **55 objects and 44 distinct assets**. Each entry ran once per scene at high effort. The [scene guide](docs/serial_status.md) lists the tasks in order and describes the asset checks. Runs used two machines. The reported task times retain host differences. [Target-clock experiments](docs/target_clock.md) are tracked separately.

The [three-scene pilot](docs/protocol.md#pilot-results) used earlier physics, inputs and orientation rules. Its [results](docs/organizeit-pilot.csv) are archived separately.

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

Browse the [full pool](splits/organizeit_v1.txt) and its [metadata](splits/organizeit_v1.csv). The [roadmap](docs/roadmap.md) describes future tasks involving two arms, object reorientation and articulated objects.

## Run the eight scenes

Use Linux x86-64 with an NVIDIA GPU, Vulkan, FFmpeg, ffprobe and DejaVu fonts. The sandbox needs a systemd user session, Landlock ABI 4 or later and a system Python at `/usr/bin/python3`. Install `uv` and the Hugging Face CLI (`hf`) first. Allow space for the 10 GB dataset archive, about 14 GB of extracted data and your recordings.

```sh
git clone https://github.com/junshan-huang/as-pictured-bench.git
cd as-pictured-bench
scripts/setup_data.sh
scripts/setup_env.sh
source .venv/bin/activate
SIMPLE_RUA_SANDBOX_TESTS=1 python -B -m unittest discover -s external/SimpleRUA/tests -p test_sandbox.py -v
SIMPLE_RUA_GPU_TESTS=1 python -B -m unittest discover -s tests -v
```

Fresh installs use [SimpleRUA 158c013](https://github.com/junshan-huang/SimpleRUA/tree/158c013da36b5c52d252c45380495f6b0e91d845). For an existing checkout, update `external/SimpleRUA` to this revision before running `scripts/setup_env.sh`. The setup scripts leave existing checkouts in place. Set `AS_PICTURED_ENV` to an absolute path before setup to use a different environment, then activate it in place of `.venv`.

### Check the simulator without model calls

```sh
as-pictured --task oi_0610 --agent scripted
```

The scripted agent checks the camera, arm and gripper. Its recording is excluded from the leaderboard.

### Run a model

Install and authenticate the [chosen CLI](#harnesses). Preview the eight commands first. The dry run checks the split and prints the commands without calling the model.

```sh
suite="$PWD/output/$(date +%y%m%d-%H%M%S)-oi8-astra"
bash scripts/run_suite.sh "$suite" codex gpt-6.3-astra high organizeit_candidate8 --dry-run
```

To start the live run, use the same command without `--dry-run`. It sends observations to the selected provider and may incur charges.

```sh
bash scripts/run_suite.sh "$suite" codex gpt-6.3-astra high organizeit_candidate8
```

The argument order is `OUTPUT_DIR AGENT MODEL EFFORT SPLIT`. Omitting the split runs the shorter `organizeit_pilot3` by default. Use a new directory for each entry. On resume the runner audits completed attempts and stops on an incomplete or mismatched entry. It writes `episodes.csv`, `objects.csv`, `scoring.json` and `summary.json`. Keep raw recordings and session logs private.

The standard 2× video shows the goal and feedback images above agent updates and tool calls. The full task instruction and evaluation timeline remain in `video/replay/index.json`.

For [host timing and request audits](docs/host_logging.md), inspect `trace/host_events.parquet`, `trace/model_requests.jsonl` and `trace/model_usage.json`. Codex records each identifiable request and reconciles its token counts against native turn receipts. Missing evidence stays unknown. Run `python -m simple_rua.recording.requests RUN NEW_DIRECTORY` to audit a saved episode without modifying it.

For [frame-by-frame analysis](docs/protocol.md#private-frame-data), open `trace/trajectory.parquet`. Each row combines the original camera frame number, object poses, seven arm joints, both finger positions, gripper gap, contact flags, TCP pose and evaluation. Replay and audit also accept earlier JSONL recordings.

## Audit a completed suite without model calls

To audit your own eight-scene run, use the same output directory and split. To rebuild the [published table and charts](docs/protocol.md#regenerate-the-leaderboard), only the public results CSV and split are needed as data inputs.

```sh
python -B -m as_pictured.leaderboard "$suite" --split organizeit_candidate8
```

The auditor checks the original score at every recorded frame before evaluating with current asset metadata. It writes rescored results separately. To regenerate a corrected 2× overlay, run `python -B scripts/export_rescore.py RUN_DIR` for an affected attempt. The original recording and scoring record stay intact.

## Harnesses

Each scene starts a fresh session. The adapter supplies the same two opening images through the CLI's native interface. These are the model IDs and CLI versions used in the eight-scene evaluation.

| Harness | Model IDs | High effort |
|---|---|---|
| Codex 0.179.0 | `gpt-6.3-astra`, `gpt-6.2-sol` | Pass `high` |
| Claude Code 2.1.354 | `claude-opus-5-6`, `claude-sonnet-5-6` | Pass `high` |
| Claude Code 2.1.352 | `claude-opus-5-5`, `claude-fable-5-2` | Pass `high` |
| Antigravity 1.6.1 | `gemini-4-neon-high`, `gemini-helium-high` | Encoded in the model ID |
| OpenCode 2.6.3 | `deepseek/deepseek-flash` (V4.1 Flash 1214) | Set by the evaluation's provider bridge |

Claude Code uses the existing CLI login or `ANTHROPIC_API_KEY`. For Antigravity, run `agy login` first and use an interactive SSH session with `SSH_TTY` set. Pass an empty effort argument to preserve the split position.

```sh
bash scripts/run_suite.sh "$PWD/output/$(date +%y%m%d-%H%M%S)-oi8-opus" claude claude-opus-5-6 high organizeit_candidate8 --dry-run
AGY_USE_LOGIN=1 bash scripts/run_suite.sh "$PWD/output/$(date +%y%m%d-%H%M%S)-oi8-neon" agy gemini-4-neon-high "" organizeit_candidate8 --dry-run
```

We use OpenCode for providers outside OpenAI, Anthropic and Google. The DeepSeek run used a separate provider bridge. The pinned adapter ships with the offline check below. See [harness integration and telemetry](docs/harnesses.md) for the differences between the evaluation setup and a fresh install.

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
- Harness: [SimpleRUA](https://github.com/junshan-huang/SimpleRUA) (Apache-2.0).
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
