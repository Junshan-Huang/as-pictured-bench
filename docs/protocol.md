# Evaluation protocol for the three-scene pilot

Shared tolerances and timing live in `configs/benchmark.toml`. Orientation
symmetry is a property of an asset. Local OrganizeIt annotations are keyed by
the dataset asset ID in `configs/organizeit_assets.toml`.

## Leaderboard entry

Each row identifies a **base model × agent harness** combination running with
SimpleRUA. A different harness for the same model gets a separate row. Record
the model ID, harness version, effort, SimpleRUA revision and benchmark settings.
Keep each harness's decision loop and context management. Give all entries the
same task prompt, observations, robot tools, sandbox permissions and task clock.

## Episode

- **Input to the agent:** the task text, the **goal image** (tidy layout rendered from
  the fixed scene camera), the robot spec and the first live camera frame. No object
  poses, no masks, no object list. This is SimpleRUA's default OrganizeIt setup.
- **Robot API:** SimpleRUA's Panda primitives `move_j`, `move_l`, `move_xyzyaw`,
  `gripper`, plus `observe`, `observe_goal`, `view_image`, `get_robot_spec`, `solve_ik`
  and `execute` for ordered batches of primitives.
  No grasp macros, no planner.
- **Contact physics.** At 250 Hz, PhysX uses PGS with 255 position iterations
  on the Panda and a 2 mm contact offset per robot or movable object shape.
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
- **Round bases.** The asset IDs under `base_side_mm` in
  `configs/organizeit_assets.toml` get two 2 mm thick collision boxes,
  rotated 45° apart and flush with the lowest point of the original hull
  in the upright frame. Their corners provide eight support points around the
  foot. The visual mesh, mass, centre of mass, inertia, friction, initial
  and target poses, and scoring rules stay unchanged. Record the support
  geometry and asset mapping in `metadata.contact_physics.base_support`
  for every task so the suite audit can detect mixed configurations.
- **Workspace:** Match the SimpleRUA Codex sandbox. Each episode starts with
  a fresh writable `work/` and read-only `obs/` containing the goal and camera
  images. Agents may use `run` for Bash and Python with NumPy and Pillow, save
  derived images or scripts in `work/`, and inspect their results. Disable
  tools that bypass this boundary. Agent code has no network access or access
  to the dataset, private traces, live scores or other episodes.
- **Clock:** real time. Physics keeps running while the model thinks; inference, tool
  calls and motion all count as task time. Renderer stalls pause the clock (logged).
- **End** — first stable success, agent exit or time limit
  (`time_limit_s`, 900 s), whichever comes first.

## Object placement and stable success

Only the evaluator sees the physics worker's `poses` and `tidy.json`. For each
object, compare positions in a common frame and recover the stable orientation
as `R_entity @ R_stable.T` before comparing to the target. SimpleRUA already
applies the asset's stable rotation when placing the mesh. Keep the continuous
errors in the private evaluation record alongside the pass flags.

| check | pilot tolerance |
|---|---|
| planar centre error | ≤ 3 cm |
| height error (catches stacked / in-container / toppled) | ≤ 2 cm |
| tilt of the object's reference axis relative to its target axis | ≤ 15° |
| yaw error (skipped for rotationally symmetric assets) | ≤ 20° |

Identical assets are interchangeable. Use one-to-one Hungarian matching within
each asset ID to maximize the number of poses within tolerance. A scene
**succeeds** when every object stays placed for `settle_s` (1 s) with measured gripper width at least
90% of the maximum, no finger contact and no active arm motion. Report
the start of this uninterrupted interval plus 1 s.

## Asset orientation

For a 180° yaw period, measure the distance to the closer of the two equivalent
directions. Given an absolute angular difference d from 0° to 180°, the error
is min(d, 180° − d). This leaves the 20° yaw tolerance unchanged. Retain raw
yaw in the private trace. For 360° use the ordinary yaw difference. Skip the
yaw check for assets marked yaw-insensitive.

Store asset metadata separately from the protocol for each run. Check every
recorded frame against the original snapshot before re-evaluating with current
asset metadata. Stop at first stable success or timeout. Use equal weights
per scene and compute position accuracy with a separate matching based on
horizontal and vertical tolerances alone.

## Session boundaries

Each Claude Code episode uses one process and one explicit session UUID.
The process receives a single task prompt and runs the native tool loop
until completion, exit or timeout. No prior episode is resumed. Only the
SimpleRUA tools are enabled. Saving the agent event stream for review is
independent of the CLI's own session persistence.

Each DeepSeek Harness episode uses a fresh home and one native headless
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
images using its native interface. Codex and Claude Code take attachments.
DeepSeek Harness and Qwen Code receive paths for the robot image tools.
Antigravity login sessions can open the two paths directly with `read_file`.
Native conversions and tool calls remain part of the harness being measured.
Report image delivery mode, physics and asset versions with each entry.
In the earlier 15-run pilot only Codex received attachments. The other four
systems were prompted to call `observe_goal` and `view_image` before moving.
Fable received both PNGs as attachments. Neon used Antigravity's `read_file`
on the two opening PNGs. Neither entry received extra camera calibration.

## Scoring frames

Use the first frame confirming stable success, or the last recorded frame on
timeout or exit. Save its physics tick as `scored_tick`. Include every object,
including missed, dropped and misplaced objects. Use this same frame for all
final layout metrics. APS also uses the initial frame at tick zero.

## As Pictured Score (APS)

APS measures how much of the gap between the initial layout and the goal the
agent closes. It ranges from 0 to 100. Report it alongside the mean 3D position
and rotation errors. Success, elapsed time and API cost are separate measures.
The 900-second task clock still determines when the episode ends.

For each actual object and candidate target of the same asset, let `d` be
horizontal centre distance in mm, `h` absolute height difference in mm, and
`θ` the shortest symmetry-aware 3D rotation error in degrees, defined below.
Use these fixed scales and weights for the pilot.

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
2. Take the arithmetic mean of the matched scores over all objects. Call the
   initial mean `B` and the mean at `scored_tick` `F`. Retain both for review.
3. Compute `scene_APS = 100 × max(0, F − B) / (100 − B)`. Reject a scene
   with `B = 100` during split validation because it has no gap to close.
   Unchanged and worsened layouts score zero. An exact goal layout scores 100.
4. Report the arithmetic mean of scene APS with **equal scene weights**.
   Keep full precision through aggregation and round only for display.

For example, a scene that starts at 20 and ends at 60 earns 50 APS.
APS measures the layout. Stable success also requires the robot to release
the objects and stop moving for the specified settling interval.

## Mean 3D errors

Do not clip errors at the success thresholds. Use the existing one-to-one
placement assignment for both errors.
Identical assets are interchangeable. Among assignments with the same number
of passes, the evaluator minimizes the sum of the hyperbolic tangent of each
pair’s mean tolerance-normalized error.

- **Position error (mm)** is 1,000 times the Euclidean norm of the measured
  centre minus the target centre in metres, including height.
- **Rotation error (degrees)** is the shortest 3D angle from the measured
  orientation to an equivalent target. Express the measured orientation
  `A` and target `G` in the same frame. Minimize the angle of
  `(G S)⁻¹ A` over valid asset-local symmetry rotations `S`. The symmetry
  axis rotates with the object, including when the goal is horizontal. For the
  unit quaternion (x, y, z, w) of the target-relative rotation, use
  `2 acos(c)` converted to degrees. For ordinary assets c = |w|, for half-turn
  symmetry c = max(|w|, |z|), and for free yaw c = hypot(w, z). The last case
  retains misalignment between the two local axes. Clamp `c` to [0, 1]
  before taking the inverse cosine. Raw yaw and the unadjusted 3D angle
  are diagnostic fields.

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
| Time to success | Seconds to first stable success, with failures charged the time limit |
| Time to first move | Seconds before the arm first moves |
| Cost | API dollars per episode when known, otherwise null |

Report the mean completion time including timeouts and the median for successful
episodes with their count.

## Pilot results

The [pilot CSV](organizeit-pilot.csv) records one row per model, harness and scene. The README ranks entries by mean APS. Effort labels describe the setting used by each model and harness. Identical labels can have different token budgets across models.

| Entry | Effort | Evidence |
|---|---|---|
| GPT-6.3-Astra | high | Explicit Codex effort |
| Claude Fable 5.2 | high | Claude Code `--effort high` |
| Claude Opus 5.5 | medium | [Claude Code default](https://code.claude.com/docs/en/model-config#adjust-effort-level), confirmed by capturing the request from CLI 2.1.352 against a local test endpoint |
| Gemini 4 Neon and Hydrogen | high | Antigravity model IDs `gemini-4-neon-high` and `gemini-4-hydrogen-high` |
| DeepSeek V4.1 Flash | high | All three DeepSeek Harness sessions recorded `reasoningEffort=high`, matching the [default](https://api-docs.deepseek.com/guides/thinking_mode/). The `deepseek-flash` alias resolved to V4.1 Flash 1214 |
| Qwen3.8-Flash-Next Q8_0 | xhigh | The local GGUF chat template uses [Qwen’s default](https://huggingface.co/Qwen/Qwen3.8-Flash-Next). Neither Qwen Code 0.30.6 nor the llama.cpp launch overrode it |

- **Task Progress** is the fraction of objects meeting the placement criteria at the scoring frame, averaged across scenes and displayed as a percentage. Each scene has equal weight, as it does for APS and both pose errors.
- **Time Elapsed** is the sum of the three recorded task clocks (`task_s`), rounded to the nearest second. This measures the actual duration even when an agent exits early. Time to success uses the separate timeout rule above.
- **Input Tokens** include cache reads and writes. Claude Code input counts are deduplicated by message ID. Antigravity input totals include `cache_read_tokens` in addition to `input_tokens`.
- **Output Tokens** use native final usage records. Antigravity already includes thinking in output. Each column sums available counts. Empty CSV cells and a dash for a wholly missing total indicate unavailable usage. Astra reported both counts for two scenes. Opus and Fable reported input for all three scenes. Opus returned final output usage for one scene. All three Fable sessions ended at the environment's success or time limit before Claude Code returned final output usage. The other four entries reported both counts for all three scenes.
- The Codex recordings used earlier contact settings. The other six entries used repaired object bases. All seven share pose scoring and asset symmetries.

### Regenerate the leaderboard

The [generator](../scripts/leaderboard/build.mjs) uses the published CSV and the [pilot split](../splits/organizeit_pilot3.txt). It needs Node.js 22 or newer and npm. Install the locked dependencies and Chromium headless shell once from the repository root.

```sh
npm --prefix scripts/leaderboard ci
npm --prefix scripts/leaderboard run browser
```

Add one CSV row per scene for each combination of model, harness and effort. Leave missing token counts blank. For a new model, add its display name and Lobe Icons filename stem in [ranking.mjs](../scripts/leaderboard/ranking.mjs). Unlisted models use their ID and first letter.

```sh
npm --prefix scripts/leaderboard run build
```

This command ranks entries by unrounded mean APS, assigns the crown to the leader, and updates both PNGs and the marked README table. The [chart source](../scripts/leaderboard/chart.mjs) contains the layout, colors and artwork. Run `npm --prefix scripts/leaderboard test` to check aggregation and table updates.
