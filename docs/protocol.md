# As Pictured evaluation protocol

The [OrganizeIt leaderboard](../README.md) uses [eight scenes](../splits/organizeit_candidate8.txt), one run per scene and a 900-second budget per run. See [measurement notes](#eight-scene-results) for the 72 published runs and [pilot results](#pilot-results) for the earlier three-scene experiment.

Shared tolerances and timing live in `configs/benchmark.toml`. Orientation
symmetry is a property of an asset. Local OrganizeIt annotations are keyed by
the dataset asset ID in `configs/organizeit_assets.toml`. The eight Task Set B
IDs in `configs/organizeit_scoring.toml` use two-stage scoring. All other IDs,
including the published leaderboard, use v1. Each new `entry.json` records
the scoring profile, thresholds and applicable container rules under
`scoring_policy`. An archive without this field was recorded under v1.

## Leaderboard entry

Each row identifies a **base model × agent harness** combination running with
SimpleRUA. A different harness for the same model gets a separate row. Record
the model ID, harness version, effort, SimpleRUA revision and benchmark settings.
Keep each harness's decision loop and context management. Give all entries the
same task prompt, observations, robot tools, sandbox permissions and task clock.

## Episode

- **Input to the agent:** the task text, the **goal image** (tidy layout rendered from
  the fixed scene camera), the first live camera frame and the robot spec. The spec
  includes [calibration](calibration.md), projection helpers, the arm base pose
  and the fingertip offset from the TCP. No object
  poses, no masks, no object list. This is SimpleRUA's default OrganizeIt setup.
- **Robot API:** SimpleRUA's Panda primitives `move_j`, `move_l`, `move_xyzyaw`,
  `gripper`, plus `observe`, `observe_goal`, `view_image`, `get_robot_spec`, `solve_ik`
  and `execute` for ordered batches of primitives.
  No grasp macros, no planner.
- **Contact physics.** At 250 Hz, PhysX uses PGS with 255 position iterations
  on the Panda and a 2 mm contact offset per robot or movable object shape.
  AsPictured disables persistent contact manifolds (PCM) at scene creation.
  The recorded `metadata.contact_physics.enable_pcm` applies to both the
  rendered scene and the physics worker. Official episodes predating this
  field used PCM. Keep them separate from current results.
  During an arm move, a gravity-compensated wrist force of 50 N or more
  interrupts motion. The controller retraces the last 100 ms of measured
  arm joint positions once, without checking force during or after retreat.
  The load includes acceleration of the hand. The gripper keeps its command.
  A standalone gripper command does not trigger arm retreat. The original
  waypoint tracking check also detects joint errors above 0.06 rad.
  Either failure yields `stalled` for the interrupted segment and cancels
  later waypoints and pending actions in that batch. Only force triggers retreat.
  `trace/invocation.json` records the solver settings under `metadata.contact_physics`.
  Report runs with different contact settings separately.
- **Rigid URDF assets.** Read visual mesh transforms and units from the URDF.
  Use its collision meshes when the asset record references the same file.
  A separate dataset collision mesh takes precedence and uses the asset scale.
  Reject missing visual or collision geometry before launching the agent.
- **Round bases.** The asset IDs under `base_side_mm` in
  `configs/organizeit_assets.toml` get two 2 mm thick collision boxes,
  rotated 45° apart and flush with the lowest point of the original hull
  in the upright frame. Their corners provide eight support points around the
  foot. The visual mesh, mass, centre of mass, inertia, friction, initial
  and target poses, and scoring rules stay unchanged. Record the support
  geometry and asset mapping in `metadata.contact_physics.base_support`
  for every task so the suite audit can detect mixed configurations.
- **Workspace:** Use the shared SimpleRUA sandbox. Each episode starts with
  a fresh writable `work/` and read-only `obs/` containing the goal and camera
  images. Agents may use `run` for Bash and Python with NumPy 1.26.4, SciPy 1.17.1 and Pillow 13.0.0, save
  derived images or scripts in `work/`, and inspect their results. Disable
  tools that bypass this boundary. Agent code has no network access or access
  to the dataset, private traces, live scores or other episodes.
- **Clock.** The task clock starts at frame zero. Physics continues during inference.
  Tool calls and motion also consume time. Subtract logged rendering pauses from
  elapsed host time, even if the agent made progress during a pause. The
  [experimental target clock](target_clock.md) is separate from this leaderboard.
- **End** — the agent finishes its session or the task clock reaches
  `time_limit_s` (900 s), whichever comes first. The environment requests
  termination only at the deadline. A harness error remains an invalid run.

## Object placement and stable success

Only the evaluator sees the physics worker's `poses` and `tidy.json`. For each
object, compare positions in a common frame and recover the stable orientation
as `R_entity @ R_stable.T` before comparing to the target. SimpleRUA already
applies the asset's stable rotation when placing the mesh. Keep the continuous
errors in the private evaluation record alongside the pass flags.

The following tolerances apply to v1. Task Set B uses the two strict
[pose thresholds](#task-set-b) for placement and stable success.

| check | tolerance |
|---|---|
| planar centre error | ≤ 3 cm |
| height error (catches stacked / in-container / toppled) | ≤ 2 cm |
| tilt of the object's reference axis relative to its target axis | ≤ 15° |
| yaw error (skipped for assets with free local Z rotation) | ≤ 20° |

Identical assets are interchangeable. Use one-to-one Hungarian matching within
each asset ID to maximize the number of poses within tolerance. A frame has
`success=true` when every object has stayed placed for the preceding `settle_s`
(1 s) with measured gripper width at least 90% of maximum, no finger contact
and no active arm motion. The flag can return to false and become true again.
The episode takes its success flag from the final frame. A timeout can coincide
with a successful final layout.

## Asset orientation

Each asset may declare rotation generators under `[symmetries]` in
`configs/organizeit_assets.toml`. Axes are local to its stable frame and
can be `"x"`, `"y"`, `"z"` or a nonzero vector. An angle in degrees gives
a discrete rotation. `"free"` allows any angle about that axis. Native
OrganizeIt yaw insensitivity adds free local Z rotation.

The brush pen can roll about local Y. Its tip must still point the right way.
The study desk notebook (`robotwin:glb:092_notebook:1`) is directional. Both
perfume variants (`objaverse:glb:perfume:0` and `:3`) allow a half turn about
local Z. All 44 distinct assets were checked with the [review tool](../scripts/symmetry/README.md). For an
asset with interchangeable ends, both roll and end reversal can be declared
together, as in this illustrative entry.

```toml
[symmetries]
"example_rod" = [
  { axis = "y", angle_deg = "free" },
  { axis = "z", angle_deg = 180 },
]
```

The equivalent orientations are `G S`, where `G` is the goal orientation and
`S` ranges over the group generated by the asset rules. Include the identity,
inverses and repeated compositions. The origin stays fixed. For every candidate
object and target pair, choose the nearest equivalent orientation by 3D angle
before matching. Compute tilt and yaw on that same residual. Keep the original
angle in the private report. Placement and APS use the same rotational distance.

The scorer computes a finite group once per asset. A discrete rule set that
does not close within 720 rotations raises an error. For continuous roll,
quaternion projection gives the optimum without angular sampling. An extra
flip reversing the free axis makes both axis directions equivalent. Two
independent free axes, or a rotation mapping the free axis to a nonparallel
axis, generate all 3D rotations and remove any orientation constraint.

Store asset metadata separately from the protocol for each run. Check every
recorded frame against the original snapshot before re-evaluating with current
asset metadata. Evaluate the entire recording, including any later adjustments. Use equal weights
per scene and compute position accuracy with a separate matching based on
horizontal and vertical tolerances alone.

## Session boundaries

Each Claude Code episode uses one process and one explicit session UUID.
The process receives a single task prompt and runs the native tool loop
until completion, exit or timeout. No prior episode is resumed. Only the
SimpleRUA tools are enabled. Saving the agent event stream for review is
independent of the CLI's own session persistence.

OpenCode runs in standalone mode with a fresh session and both PNGs attached.
For the eight-scene DeepSeek entry we configured a dedicated provider bridge.
See the [harness guide](harnesses.md) for reproducibility limits.

In the pilot, each DeepSeek Harness episode used a fresh home and one native headless
session. DSH can report a single `flush on a closed handle` error for that
session while exiting after the environment stops it. Count this as a
`shutdown_warnings` entry only when it follows the verified terminal frame,
precedes process exit and the exit code is zero. Preserve the raw error.

Each Antigravity login episode has its own home and conversation. Its
PreToolUse hook allows the configured robot tools and limits native file
reads to the two opening PNGs and the CLI's generated PNGs in that conversation.
Record permission decisions and compare both opening images with the source
PNGs. When the environment terminates the CLI, accept a single same-conversation
`ERROR` result with both error and finish reason equal to `interrupted` as
a shutdown warning only after a verified terminal frame and before exit
with code 1. An interrupted run with no terminal frame cannot be scored.
Other agent errors still require review before aggregation.

Before launching the agent, SimpleRUA saves both PNGs and automatically
includes the robot specification, tick-zero robot state and image paths in
the first prompt. Count later MCP calls to `get_robot_spec` and `observe`
separately from this initialization. Each adapter delivers the same original
images using its native interface. Codex, Claude Code and OpenCode take attachments.
DeepSeek Harness and Qwen Code receive paths for the robot image tools.
Antigravity login sessions can open the two paths directly with `read_file`.
Native conversions and tool calls remain part of the harness being measured.
Report image delivery mode, physics and asset versions with each entry.
In the earlier 15-run pilot only Codex received attachments. The other four
systems were prompted to call `observe_goal` and `view_image` before moving.
In the six additional pilot runs, Fable received both PNGs as attachments.
Neon used Antigravity's `read_file`
on the two opening PNGs. Neither entry received extra camera calibration.

## Scoring frames

Use the last recorded frame on normal agent exit or the first sampled frame
at the deadline. Save its physics tick as `scored_tick`. Include every object,
including missed, dropped and misplaced objects. Use this same frame for all
final layout metrics. Efficiency Score uses the entire trajectory from tick zero.

Every camera frame contributes a private trajectory record with
task time, tick, action step, placed and total counts, object accuracy,
pose errors, current success and the environment stop flag. The history
preserves gains and losses. Re-evaluated runs include a separate
`rescored/progress.jsonl`. Archived episodes that the previous environment
stopped on success are marked `legacy_early_stop`. Their recordings end there,
so they cannot establish what the agent would have submitted later.

## Private frame data

Each completed attempt stores one row per camera frame (30 Hz)
in `trace/trajectory.parquet`. SimpleRUA joins the clock, frame index and
evaluation by tick. As Pictured adds private object and robot measurements.
No archive data is exposed through the agent's observation or tools.

During the episode, `trace/poses.jsonl` and `trace/metrics.jsonl` are live
append-only logs. After normal exit or timeout and successful replay export,
the evaluator writes a temporary Parquet file with Zstd compression.
It reads back all rows, checks every original measurement and report, then
publishes the archive atomically before removing the two live logs.
An interrupted run or failed conversion retains the logs. Earlier episodes
remain readable in their original JSONL format.

Match `frame` (zero-based) and `tick` to `video/frames.jsonl` and the
original `video/scene.mp4`. The 2× replay has its own timeline.
When pixels are reused, `source_frame` identifies the earlier RGB image.
The state and evaluation still describe the current sample.

| Column in `trace/trajectory.parquet` | Meaning |
|---|---|
| `task`, `frame`, `source_frame`, `tick` | Task ID, camera frame, source of the displayed pixels and physics tick. |
| `task_ns`, `paused_ns`, `wall_ns` | Elapsed task time, cumulative excluded time and epoch time, all in nanoseconds. Video PTS in microseconds is `(task_ns + 500) // 1000`. |
| `step`, `moving` | Action number and motion flag. |
| `metrics.placed`, `metrics.total`, `metrics.object_acc` | Current placement counts and fraction placed. |
| `metrics.mean_position_error_mm`, `metrics.mean_rotation_error_deg` | Mean errors across all objects at this frame. |
| `success`, `terminated`, `reason` | Stable success, environment stop flag and optional stop reason. |
| `poses[slot]` | World pose of each movable entity as `[x, y, z, qw, qx, qy, qz]`, position in metres. Match the slot to its asset in `messy.json`. |
| `state.joints` | Seven measured Panda joint angles in radians, in simulator order. |
| `state.finger_joints` | Left and right finger displacements in metres. Together with `joints`, these reproduce the raw simulator `qpos` in `metadata.joint_names` order. |
| `state.width`, `state.left_contact`, `state.right_contact` | Measured gap in metres rounded to five decimals and two contact flags. |
| `state.xyz`, `state.quat_wxyz` | TCP in the table frame, at observation precision (metres to five decimals and quaternion to seven). `state.yaw_deg` is present for top-down poses. |

Read selected columns without loading the poses or replaying the simulation.

```python
import pyarrow.parquet as pq

progress = pq.read_table(run / "trace/trajectory.parquet", columns=[
    "frame", "task_ns", "metrics.placed", "metrics.total", "success", "state.width",
])
```

`metadata.pose_trace_version` in `trace/invocation.json` identifies the pose
fields. Version 2 includes the full joint history in both storage formats.
Earlier recordings without a version keep the object poses, motion flag,
gap and contacts. They lack a continuous joint history. The camera trace
omits intermediate 250 Hz physics steps, velocities and contact forces.

## As Pictured Score (APS)

**APS = 0.5 × Final Match + 0.5 × Efficiency Score**. Both components range
from 0 to 100. Final Match rewards the layout the agent leaves behind.
Efficiency Score rewards making progress early and keeping it. A quick but poor
submission earns little credit. A last-second correction improves Final Match
but has little effect on Efficiency Score.

### Task Set B

The [Set B definition](set_b.md) fixes both layouts for each of the eight
scenes. Verify the 26 reoriented objects and all other poses before a run.
The IDs in the scoring configuration select the scoring policy only.

1. **Correctness.** For each candidate pair of the same asset ID, measure
   the Euclidean distance `d` in 3D (mm, including height) and the shortest
   symmetry-aware 3D rotation `θ` (degrees). Placement requires **both**
   `d < 30` and `θ < 20`. A failed pair scores zero. The position-only
   diagnostic checks just the distance for ordinary objects.
2. **Precision.** For a passing pair, use
   `q = 100 × (1 − (d/30)²) × (1 − (θ/20)²)`. There is no base award.
   Either factor approaches zero at its threshold. For example, a 15 mm
   offset earns 75 with perfect orientation and 56.25 with a 10° error.
3. **Assignment and aggregation.** Within each asset ID, maximize the number
   of placed items and break ties by total precision score. Use that same
   assignment for placement and scoring. The layout quality `Q(t)` is the
   arithmetic mean over **all** objects, including zeros. Eight perfect
   objects and one miss give 88.89. The initial-gap normalization and time
   integral below apply unchanged.

**Container rule.** A declared content target replaces its pose test with
a binary relation. Award 100 if the container is upright (local Z within 15°
of world up) and the content is inside, otherwise 0. Score the container
itself against its own goal pose, even when both objects have moved together.
The rule applies to the inserted item in `oi_0930` and `oi_0757` only.
The second item lying on the desk in `oi_0930` keeps its ordinary pose test.

The cylindrical interior is defined in the container's stable frame, with
the base at height zero. Transform the configured content centreline into
that frame. Its lower end must be above or on the base and at least 30 mm
below the rim. Both ends of the segment clipped to the rim must be within
the configured radial clearance. This rejects objects lying across the
opening or crossing a side wall. The recorded pose errors for the contents
remain diagnostic. The relation also governs their position-only flag.

### Goal Match at a frame

The published v1 profile uses the following per-object formula and matching
steps. Both profiles use the initial-gap normalization in step 3.

For each actual object and candidate target of the same asset, let `d` be
horizontal centre distance in mm, `h` absolute height difference in mm, and
`θ` the shortest symmetry-aware 3D rotation error in degrees, defined below.
The same scales and weights apply to every v1 scene.

```text
P = 1 / (1 + (d / 60)² + (h / 40)²)
R = 1 / (1 + (θ / 40)²)
q = 100 × P × (0.5 + 0.5 × R)
```

The target defines the orientation. A sideways, inverted or oblique object
earns full credit if it matches its target pose. A 30° error around any axis
of an asymmetric object at the correct position earns 82 points. Tilt has no
separate penalty in APS. The tilt and yaw tolerances above apply to the
binary placement and stable-success checks.

1. At each frame independently, use one-to-one Hungarian matching within
   each asset ID to **maximize the sum of q**. Compute this separately
   from the matches used for placement checks and raw errors.
2. Average the matched scores over all objects to get layout quality `Q(t)`.
   Let `B = Q(0)`. Exclude scenes with `B = 100` during split validation.
3. **Goal Match** is the percentage of the initial gap closed at that frame,
   `M(t) = 100 × max(0, Q(t) − B) / (100 − B)`. A scene starting at 20
   and reaching 60 has a Goal Match of 50. If an object slips, the score
   can fall. Use the current value even after the agent reaches full placement.

### Final Match and Efficiency Score

**Final Match (FM)** is `M(t)` at `scored_tick`. Stable success, object
placement counts and elapsed time remain separate diagnostics.

**Efficiency Score** is the time average of Goal Match over the full, predeclared
scene budget `D` (900 task seconds). Think of checking the
table at a uniformly random moment in those 15 minutes. Efficiency Score is the
expected Goal Match you would see.

- Start at task time zero. Use the recorded task timestamps in seconds
  (`task_ns / 1e9` or legacy pose `seconds`). Each frame holds until the next
  timestamp. Weight by duration, including intervals with no motion.
- If the agent finishes early, hold its actual Final Match for the rest of
  the budget, including partial credit. This convention only affects the
  integral. Elapsed time, token counts and simulation stop at the recorded end.
- Clip the last interval at the deadline. A first sample at or just after
  the deadline supplies Final Match and has zero duration in the integral.
  A missing terminal frame invalidates the episode.

For timestamps `t[0] = 0 < … < t[n]`, with terminal frame `n`:

```text
end[i]           = min(t[i+1], D) for i < n, and D for i = n
Efficiency Score = sum_i M(t[i]) × (end[i] − min(t[i], D)) / D
APS              = (Final Match + Efficiency Score) / 2
```

Compute all three metrics per scene, then average each across scenes with
**equal scene weights**. Round only for display. The offline auditor writes
`final_match`, `efficiency_score` and `aps` in `episodes.csv` and `summary.json`.
The earlier single-frame `aps` field alone cannot recover Efficiency Score.

For example, two agents make no progress until they solve the scene in one
step. Both finish perfectly, but the first leaves a perfect table for twice
as long within the budget.

| Time to perfect layout | Final Match | Efficiency Score | APS |
|---|---:|---:|---:|
| 5 min | 100 | 66.67 | 83.33 |
| 10 min | 100 | 33.33 | 66.67 |

## Mean 3D errors

Do not clip errors at the success thresholds. Use the existing one-to-one
placement assignment for both errors.
Identical assets are interchangeable. In v1, among assignments with the same number
of passes, the evaluator minimizes the sum of the hyperbolic tangent of each
pair’s mean tolerance-normalized error.

- **Position error (mm)** is 1,000 times the Euclidean norm of the measured
  centre minus the target centre in metres, including height.
- **Rotation error (degrees)** is the shortest 3D angle from the measured
  orientation to an equivalent target. Express the measured orientation
  `A` and target `G` in the same frame. Minimize the angle of
  `(G S)⁻¹ A` over valid asset-local symmetry rotations `S`. The symmetry
  axis rotates with the object, including when the goal is horizontal. For the
  unit quaternion `(v, w)` of the target-relative rotation, use
  `2 acos(c)` converted to degrees. For discrete groups, `c` is the largest
  absolute dot product with a symmetry quaternion. For free roll about a
  local unit axis `u`, `c = hypot(w, dot(v, u))`. If the axis may also be
  reversed, take the better of the two directions. Clamp `c` to [0, 1]
  before taking the inverse cosine.

Compute arithmetic means over all objects in each scene. Average those scene
means with equal weight for `mean_position_error_mm` and
`mean_rotation_error_deg`. Lower is better for both. The two
`object_weighted_mean_*` fields instead give every individual object equal weight.
Aggregate unrounded values and round only for display.

## Supporting metrics

| Metric | Definition |
|---|---|
| Success rate | Fraction of scenes solved |
| Object accuracy | Mean per-scene fraction placed |
| Time elapsed | Recorded task seconds until exit or timeout |
| Time to first move | Seconds before the arm first moves |
| Cost | API dollars per episode when known, otherwise null |

Suite summaries report mean and median elapsed time including timeouts. The public table shows the total over the split.

## Eight-scene results

The [current leaderboard](../README.md) covers 55 objects across eight scenes. Each model and harness ran once per scene at high effort. We scored each recording with the same manually reviewed orientation rules, including a directional notebook and a pen that can roll about its long axis. Each scene contributes equally to APS, Final Match, Efficiency Score, Task Progress and the two pose errors. Total Time adds the eight recorded task durations before rounding to the nearest second. Times retain the differences between the two evaluation machines.

Inputs include cached tokens. Outputs include reasoning. For timeouts we count completed requests with usage available by the cutoff. Older Claude Code recordings lack final output counts for one Opus 5.5 scene and six Fable 5.2 scenes. We estimated those outputs from changes in context size after accounting for tool responses. This estimate applies only to the missing usage for returned responses. The [CSV](organizeit-8.csv) marks those rows with `output_estimated=1`.

### Regenerate the leaderboard

The [generator](../scripts/leaderboard/build.mjs) uses the [eight-scene CSV](organizeit-8.csv) and the [matching split](../splits/organizeit_candidate8.txt). It needs Node.js 22 or newer and npm. Install the locked dependencies and Chromium headless shell once from the repository root.

```sh
npm --prefix scripts/leaderboard ci
npm --prefix scripts/leaderboard run browser
```

Add one CSV row per scene for each combination of model, harness and effort. Copy unrounded `final_match`, `efficiency_score` and `aps` from the same audit. Leave missing token counts blank. For a new model, add its display name and Lobe Icons filename stem in [ranking.mjs](../scripts/leaderboard/ranking.mjs). Unlisted models use their ID and first letter.

```sh
npm --prefix scripts/leaderboard run build
```

This command ranks entries by unrounded mean APS, assigns the crown to the leader, and updates both PNGs and the marked README table. The [chart source](../scripts/leaderboard/chart.mjs) contains the layout, colors and artwork. Run `npm --prefix scripts/leaderboard test` to check aggregation and table updates.

## Pilot results

The archived [pilot chart](media/pilot.png) and [CSV](organizeit-pilot.csv) cover seven entries on [three scenes](../splits/organizeit_pilot3.txt). These 21 runs are separate from the eight-scene leaderboard. Effort labels describe the setting used by each model and harness. Identical labels can have different token budgets across models.

The pilot was rescored from **480,829 frames across 21 archived episodes**.
All 21 original scores reproduce at their published scoring ticks. The table
uses the original asset rules (180° local Z symmetry for the notebook and
perfume, before the brush pen gained free roll) and the recorded task clock.
These clocks have no cross-device correction. The CSV records the end reason
for each scene.

- 14 runs reached the deadline and 3 ended on agent exit. For Astra on
  `oi_0610` and `oi_0777`, the original retrospective scoring stopped at
  stable success. We used the remaining recorded frames through agent exit.
  This changes Astra's mean from 98.47 to 98.62 before adding Efficiency Score.
- Four recordings end at automatic success under the earlier protocol.
  They are Astra on `oi_0238` and Fable, Hydrogen and Opus on `oi_0610`.
  Hold their last recorded match for the remaining budget. There are no
  observations of what those agents would have done given more time.
- The only rank change is **Opus 5.5 moving from fifth to fourth** ahead of
  Neon. Opus trails by 7.49 in Final Match and leads by 11.39 in Efficiency Score,
  for a 1.95-point lead in APS. Keeping the original scoring ticks yields the
  same ranking.

| Entry | Effort | Evidence |
|---|---|---|
| GPT-6.3-Astra | high | Explicit Codex effort |
| Claude Fable 5.2 | high | Claude Code `--effort high` |
| Claude Opus 5.5 | medium | [Claude Code default](https://code.claude.com/docs/en/model-config#adjust-effort-level), confirmed by capturing the request from CLI 2.1.352 against a local test endpoint |
| Gemini 4 Neon and Hydrogen | high | Antigravity model IDs `gemini-4-neon-high` and `gemini-4-hydrogen-high` |
| DeepSeek V4.1 Flash | high | All three DeepSeek Harness sessions recorded `reasoningEffort=high`, matching the [default](https://api-docs.deepseek.com/guides/thinking_mode/). The `deepseek-flash` alias resolved to V4.1 Flash 1214 |
| Qwen3.8-Flash-Next Q8_0 | xhigh | The local GGUF chat template uses [Qwen’s default](https://huggingface.co/Qwen/Qwen3.8-Flash-Next). Neither Qwen Code 0.30.6 nor the llama.cpp launch overrode it |

- **Task Progress** is the fraction of objects meeting the placement criteria at the scoring frame, averaged across scenes and displayed as a percentage. Each scene has equal weight, as it does for APS and both pose errors.
- **Time Elapsed** is the sum of the three recorded task clocks (`task_s`), rounded to the nearest second. This measures the actual duration even when an agent exits early.
- **Input Tokens** include cache reads and writes. Claude Code input counts are deduplicated by message ID. Antigravity input totals include `cache_read_tokens` in addition to `input_tokens`.
- **Output Tokens** use native final usage records. Antigravity already includes thinking in output. Each column sums available counts. Empty CSV cells and a dash for a wholly missing total indicate unavailable usage. Astra reported both counts for two scenes. Opus and Fable reported input for all three scenes. Opus returned final output usage for one scene. All three Fable sessions ended at the environment's success or time limit before Claude Code returned final output usage. The other four entries reported both counts for all three scenes.
- The Codex recordings used earlier contact settings. The other six entries used repaired object bases. All seven share pose scoring and asset symmetries.
