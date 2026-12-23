# OrganizeIt in Newton

> Commands without `--set-b` use the original OrganizeIt layouts. For Task Set B, follow the [approved layout and preflight checks](../../docs/set_b.md) before calling a model. Matching scene IDs alone cannot establish the initial or goal poses.

The CLI opts into standalone Newton 1.9.0 with `--newton-assets`. Choose the default Panda with Linear140 fingers or pass `--robot yam` for two I2RT YAM arms. Both use the OrganizeIt table and free rigid objects. The default SAPIEN backend and its leaderboard stay unchanged.

## Dual YAM quick start

Use the standard AsPictured data and sandbox setup and the companion SimpleRUA checkout at `390a7d7` or a descendant. The original data setup script pins an older SimpleRUA for new installations. Verify the companion checkout before running. From the AsPictured root, use a fresh output directory and the same station revision as RoboCurve on hjs-alienware. This only imports the NumPy modules and meshes from that project. Isaac Sim and a running robot are unnecessary.

```bash
set -euo pipefail
git -C external/SimpleRUA merge-base --is-ancestor 390a7d7 HEAD
station="$PWD/external/yam-isaac-lab-arena"
if [ ! -d "$station" ]; then
    mkdir "$station"
    ssh hjs-alienware 'cd /data/robocurve/yam-isaac-lab-arena && git archive bd62771e60320433893bd1d2df0fc79b5ddcd6d1 yam_arena README.md' | tar -x -C "$station"
fi
out="$PWD/output/$(date +%y%m%d-%H%M%S)-newton-yam"
mkdir -p "$out/tmp"
export TMPDIR="$out/tmp" UV_CACHE_DIR="$out/tmp/uv"
export PYTHONPATH="$PWD/src:$PWD/external/SimpleRUA/src:$station:$PWD/scripts/newton"
export PYGLET_HEADLESS=1 OMP_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1
uv venv --python 3.12 "$out/env"
py="$out/env/bin/python"
uv pip install --python "$py" -r scripts/newton/requirements.txt -e 'external/SimpleRUA[sim,trajectory]' -e . 'setuptools<81'
ln -s "$PWD/.venv/agent-site" "$out/env/agent-site"
.venv/bin/python scripts/newton/export.py "$out/assets" --task oi_0401
ASP_NEWTON_YAM="$out/assets/oi_0401" "$py" -B -m unittest discover -s tests -p test_newton_yam.py
"$py" -Bu -m as_pictured.cli --newton-assets "$out/assets" --robot yam --task oi_0401 \
    --agent scripted --policy yam_pick:pick --output "$out/runs"
```

The policy targets the water bottle and the yellow supplement bottle in the original `oi_0401` layout. It pushes the notebook aside, grasps both bottles, turns the wrists in opposite directions, releases and returns to ready. The expected result is two placed objects out of seven. The scene success flag requires all seven. The policy sends fixed waypoints through MCP and never edits the object poses. Omit `--policy yam_pick:pick` to run a short joint and gripper check on another exported scene. To continue a saved run, use the same robot, task and assets with `--resume-from "$run/trace/endpoint.npz" --extra-seconds 30` and omit the pick policy.

The calibrated station has 610 mm base spacing. The mount axes sit 50 mm inside the near table edge and 2.5 mm above the surface. Station forward maps to table +y, left to −x. The top view uses the calibrated intrinsics at twice the original resolution. Newton SensorCamera packs it above the two wrist views in one 1280 × 1080 frame. The sandbox's `camera.py` projects points into the top 1280 × 720 region. Each wrist view is 640 × 360. The left arm is on the left in all command and observation layouts.

Each `move_j` waypoint is `[left q1..6, left opening, right q1..6, right opening]`. Use radians and openings from 0 (closed) to 1 (93.9 mm). Pass `arm="left"` or `arm="right"` to `solve_ik`. The two arms share a synchronized 250 Hz trajectory with two 2 ms Newton steps per tick. Drives use the RoboCurve gains and effort limits with gravity compensation. Commanded angular speed is capped at 1.5 rad/s. Collision checks include the other arm, table and free objects. Same-arm collisions are disabled. YAM has no automatic collision avoidance or Panda wrist-force retreat. A final arm tracking error above 0.06 rad after 0.5 s reports a stall.

Trajectory version 3 stores all 16 physical joints, both TCP poses, the measured 14 values and contact on either finger of each arm. Scoring uses the smaller gripper gap and requires both hands clear. Inspect `video/scene.mp4`, `video/replay/2x.mp4`, `trace/trajectory.parquet` and `scores.json` in the run directory. These are experimental runs.

## Reviewed Set B

Pass `--set-b` both when exporting into a fresh folder and when launching. This checks the definition digest, all asset IDs and both layouts. The first worker sample is checked before the harness starts. The scorer and offline audit read the reviewed goal, including the shifted lamp. Historical unmarked runs retain their original scoring inputs.

After the environment setup below, prepare and inspect all eight tasks with no model calls.

```bash
while read -r task; do
    .venv/bin/python scripts/newton/export.py "$out/set-b" --set-b --task "$task" </dev/null
    "$py" scripts/newton/physics.py "$out/set-b/$task" "$out/rest" --seconds 8 </dev/null
    "$py" -m as_pictured.newton.startup --set-b --newton-assets "$out/set-b" --task "$task" --output "$out/review/$task" </dev/null
done < configs/organizeit_set_b/selected.txt
```

For a full pipeline probe, add `--set-b` to the scripted CLI run and use `--newton-assets "$out/set-b"`. Use the same flags when continuing a Set B snapshot.

## Live Newton + RTX run

Use the matching SimpleRUA checkout at `ce6e868` (dev/newton). Its Panda controller and camera hooks keep MCP, planning, wrist protection, timing and recording shared between backends. The Claude adapter records completed stream usage even when the episode times out. Run the standard environment setup first for the exporter and the isolated agent libraries. The commands below assume that the benchmark checkout is on one filesystem so the sandbox can hard-link the agent packages.

```bash
set -euo pipefail
out=output/$(date +%y%m%d-%H%M%S)-newton-eval
mkdir -p "$out/tmp"
export TMPDIR="$PWD/$out/tmp"
export UV_CACHE_DIR="$PWD/$out/tmp/uv" PYTHONPATH="$PWD/src:$PWD/external/SimpleRUA/src"
export PYGLET_HEADLESS=1 OMP_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1
uv venv --python 3.12 "$out/env"
py="$out/env/bin/python"
uv pip install --python "$py" -r scripts/newton/requirements.txt -e 'external/SimpleRUA[sim,trajectory]' 'setuptools<81'
ln -s "$PWD/.venv/agent-site" "$out/env/agent-site"
task=oi_0930
.venv/bin/python scripts/newton/export.py "$out/live" --task "$task"
"$py" scripts/newton/physics.py "$out/live/$task" "$out/rest"
ASP_NEWTON_ASSETS="$out/live" "$py" -m unittest discover -s tests -p test_newton.py
PYTHONPATH="$PYTHONPATH:$PWD/scripts/newton" "$py" -Bu -m as_pictured.cli --newton-assets "$out/live" --task "$task" --agent scripted --policy probe:pick --output "$out/scripted"
"$py" -Bu -m as_pictured.cli --newton-assets "$out/live" --task "$task" --agent claude --model claude-opus-5-6 --effort high --output "$out/opus"
```

Export the other OrganizeIt scenes with the same command and their own task IDs. Use fresh exports without `--recordings` for live evaluations. Each folder includes the calibrated robot spec, planner URDF, physical and visual geometry and material maps. The offline exporter reads SAPIEN once. At runtime the SAPIEN package supplies the pose type and Pinocchio bindings for the existing SimpleRUA motion planner. Newton SolverMuJoCo advances free rigid bodies and the articulated arm on CPU. No PhysX scene is stepped. The 250 Hz clock logs one controller tick per two 2 ms solver steps. Joint targets are interpolated between controller ticks. During arm motion a 50 N gravity-compensated wrist reading cancels further forward commands immediately, including a pending second substep. The simulator finishes integrating the tick. It then issues one retreat to the measured arm configuration from 100 ms earlier. The event `motion.wrist_limit` gives the first crossing, preceding sample and exact simulation time. The `motion.backtrack` force records the tick peak. Contact impulses may exceed the threshold within a single physics step.

ViewerRTX renders the same 960 × 720 camera with restored material maps, side lights, neutral tone mapping and frame generation disabled. The goal and start settle for 40 renders each before the clock starts. Keep the cache for later runs. The live feed shares the 30 Hz recorder and static frame reuse policy. The actual solver state supplies the opening image and every scored sample. The goal layout is only used for rendering and scoring.

The live run exports raw pose and metric JSONL, a checked trajectory, host events, scene video, replay and audited `scores.json`. Model requests and token counters remain in `trace/`. Use `as_pictured.leaderboard.audit(run, newton=True)` to check a Newton run. The default leaderboard rejects these experiments. The virtual target clock is separate and cannot be selected with this backend.

## RTX startup and caches

Reuse the same persistent cache directories for all runs on a host. The commands above keep your existing environment. On Linux, [OVRTX 0.7 stores writable caches](https://nvidia-omniverse.github.io/ovrtx/0.7.0/core/renderer_configuration.html#cache-locations) under `$XDG_CACHE_HOME/ovrtx/0.7.0` when the base is absolute, otherwise under `$HOME/.cache/ovrtx/0.7.0`. Warp handles its own versioned kernel cache and respects `WARP_CACHE_PATH`. If a previous launch used a custom cache, export the same absolute paths before starting Python. Keep caches on a host-local disk. Changing these paths for every output folder forces repeated compilation.

The first [ViewerRTX frame](https://newton-physics.github.io/newton/latest/guide/visualization.html#rtx-viewer) can spend several minutes compiling shaders. To prepare a machine before starting a batch, run the optional command below after exporting one scene. It uses the live camera, original materials and both full 40-frame settling periods. It does not start a model, enter the sandbox, advance the episode clock or score an episode.

```bash
"$py" -Bu -m as_pictured.newton.startup --newton-assets "$out/live" --task "$task" --output "$out/warmup"
```

The output directory must be new. Check `goal.png`, `start.png` and `newton_startup.jsonl`. Live runs also write this trace under `trace/`. Each row marks the start of a phase on the host monotonic and UTC clocks. Subtract consecutive `mono_ns` values for durations. The interval from `ovrtx_init` to `first_render` includes renderer creation and USD loading. `ready` marks completion of the camera and task specification. Sandbox setup, the physics worker and agent startup follow separately. The viewer still renders each live observation from the episode state.

After capture, the live episode clears [OVRTX's default graphics retention](https://nvidia-omniverse.github.io/ovrtx/0.7.0/core/renderer_configuration.html#startup-render-mode-availability) before video encoding. This releases the driver shader cache for the next episode. Overlapping two **active** RTX renderers can still cause a second shader compilation. Warm each intended concurrency level before measuring throughput.

## Panda motion and actuator model

The controller accepts waypoints at the same API and plans at 250 Hz. Within each segment a natural cubic spline connects the Cartesian IK samples in joint space. A five-sample moving average of the time parameter eases acceleration at the ends. Each commanded waypoint is a stop. Cubic Hermite interpolation provides the intermediate samples for two 2 ms physics steps. The planner checks position, speed, acceleration and jerk on that grid and lengthens the segment as needed. The reverse path uses the same planner on the last 100 ms of measured joint positions.

The arm uses the Panda joint limits from [libfranka 0.9.2](https://github.com/frankarobotics/libfranka/blob/0.9.2/include/franka/rate_limiting.h#L40-L61). We retain the benchmark's 10 rad/s² planning cap where it is more conservative, so joint 2 uses 7.5 rad/s². Planning reserves 1% of speed and 5% of acceleration for tracking error. These are reference limits. Contact impulses can produce larger measured accelerations. Measure those from successive joint velocities at 2 ms intervals. MuJoCo's internal acceleration field can differ from that finite difference under [implicit integration](https://mujoco.readthedocs.io/en/stable/computation/index.html#numerical-integration).

Each rotary joint uses 0.1 kg·m² of reflected motor inertia, following [MuJoCo Menagerie's Panda](https://github.com/google-deepmind/mujoco_menagerie/blob/main/franka_emika_panda/panda.xml#L9). This is a simulation assumption. The two linear fingers have their own drives. Pinocchio computes inverse dynamics with zero gravity because the solver already compensates gravity. Each substep gets its own velocity target with feedforward for link dynamics, rotor inertia, joint damping and the position drive's lead. Torque limits, the 50 N wrist trigger and one retreat per interruption remain in force. Run metadata identifies this controller as `cubic_hermite_500hz_v2` in `contact_physics.path`.

A downward approach to the table has a separate duration estimate. The planner samples 65 poses on the normalized curve before solving the joint limits. Below 120 mm, the TCP descent speed target is 120 mm/s. The rigid camera and sixth link use a 30 mm/s target at zero clearance. For extra height h the allowable approach speed grows as sqrt(v² + 2ah) with a = 1 m/s². The estimate uses the robot model and table plane only. It never queries movable object poses. A lateral push and a retreat remain possible. This changes nominal motion times and is part of the experimental protocol.

The Linear140 finger drive uses 1,000 N/m per side with unchanged damping of 20 N·s/m and limit of 10 N per finger. At zero commanded gap a centered 12 mm object gives about 6 N per side before contact compliance. These are simulation parameters, without hardware identification. The change preserves the requested gap and actual contact dynamics. No grasp is attached or locked. See [MuJoCo's slip guidance](https://mujoco.readthedocs.io/en/stable/modeling.html#preventing-slip). Link 5 now uses three separate convex hulls to preserve the hand recess while keeping real self-contacts enabled.

### Sliding contact and force balance

The same solver rules apply to every collision geometry. [MuJoCo's contact impedance](https://mujoco.readthedocs.io/en/stable/modeling.html#impedance) starts at zero. The transition bends at 10% of the 1 mm contact width so resistance builds early in an impact. [Friction mixing](https://mujoco.readthedocs.io/en/stable/modeling.html#contact-parameters) uses the geometric mean. For example, a 0.3 surface and a 1.2 surface give 0.6 at their interface. The impedance ratio stays at 100. Up to ten [NoSlip iterations](https://mujoco.readthedocs.io/en/stable/modeling.html#preventing-slip) with tolerance 1e-11 reduce static drift under tangential load. The tighter stopping criterion keeps stacked objects from drifting after early termination of the friction solve. This extra friction solve costs CPU time and can sustain vertical shear at a rough side contact. Episode metadata records these choices. They are simulation assumptions and lack physical calibration for this custom gripper.

A finite-mass carriage pushes a free block on a horizontal surface in `test_newton_friction.py`. After settling, a level push with negligible vertical load should approach the kinetic friction force, μmg. The test checks every steady sample of force and velocity to catch peaks that averaging would hide. Both a smooth fixed-height pusher and a rough, gravity-compensated carriage free to move vertically recover 1.962 N for 400 g at μ = 0.5.

With a rough fixed-height pusher the vertical contact force can persist even after acceleration ends. Measure the support force N and compare with μN. During acceleration or impact, include the change in momentum as well. A separate test applies a known force directly through the center of mass and checks sticking below the friction limit and acceleration above it. The model has a single sliding coefficient per contact. Breakaway peaks include inertia and contact dynamics.

Run the tests in the Newton environment. The force balance test needs no assets.

```bash
"$py" -m unittest discover -s tests -p test_newton_friction.py
```

The regression in `tests/test_newton.py` starts from the recorded joint state of the oi_0930 phone approach, checks both planned and measured motion at 500 Hz and verifies a 12.5 mm descent target. The separate pen holder test checks that a real obstruction still triggers a retreat. Keep scores from different controller versions separate.

## Reproduce the offline comparison

Run from the repository root with the original OrganizeIt dataset and SAPIEN environment installed. Use an independent Python 3.12 environment for Newton. The examples assume a headless Linux NVIDIA host with a working Vulkan driver and FFmpeg. Set `RECORDINGS` to the historical Opus 5.6 directory containing the eight `oi_*.done` files and episode folders.

```bash
set -eu
: "${RECORDINGS:?set the absolute path to the historical OrganizeIt run}"
out=output/$(date +%y%m%d-%H%M%S)-newton-b
mkdir -p "$out/tmp"
export TMPDIR="$PWD/$out/tmp"
export PYTHONPATH=$PWD/src PYGLET_HEADLESS=1 OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1
src=scripts/newton
uv venv --python 3.12 "$out/env"
py=$out/env/bin/python
uv pip install --python "$py" -r "$src/requirements.txt"
for task in $("$py" -c 'import tomllib; print(*tomllib.load(open("configs/organizeit_scoring.toml","rb"))["two_stage"])'); do
    folder=$out/assets/$task
    .venv/bin/python "$src/export.py" "$out/assets" --task "$task" --recordings "$RECORDINGS"
    .venv/bin/python "$src/rest.py" "$folder" "$out/physx"
    "$py" "$src/physics.py" "$folder" "$out/dynamics"
    "$py" "$src/camera.py" "$folder" "$out/newton-rtx" --backend rtx
    "$py" "$src/camera.py" "$folder" "$out/newton-warp" --backend warp --samples 4
done
"$py" "$src/compare.py" "$out"
episode=$RECORDINGS/$(cat "$RECORDINGS/oi_0930.done")
for b in rtx warp; do
    "$py" "$src/pick.py" "$out/assets/oi_0930" "$episode" "$out/live-$b" --backend "$b"
    "$py" "$src/camera.py" "$out/assets/oi_0477" "$out/sustained-$b" --backend "$b" --repeat 12
done
```

For stills and dynamics alone, omit `--recordings` in the export and skip the timing report and pick test. Without a recording the start is the raw messy layout. Use a fresh output directory. The motion tests use the actual episode reset.

## How to interpret the outputs

- The exporter reads SAPIEN once per scene. It transfers meshes, convex collision parts, mass properties, joint frames and RGB base textures. Texture resolution is capped at 2048² for objects and 4096 × 2048 for tables. Material maps, ground, lighting and tone mapping are approximate. Camera geometry stays fixed at 960 × 720 and 0.62 rad vertical FOV.
- The camera test uses 300 evenly indexed moving samples per recording. Each backend gets the same joints and object transforms. Ten motion frames warm the renderer. Timing includes state changes, rendering and synchronous CPU RGB readback. It excludes startup, physics, I/O and encoding. RTX uses ViewerRTX with real-time path tracing, frame generation disabled, a dome and a broad key. Its stills settle for 20 extra frames. Warp uses SensorCamera with 4× SSAA and shadows. The SAPIEN reference uses the project's normal camera. Sampling, lighting and denoising differ. A replay of sparse motion can show more temporal artifacts than continuous motion.
- The rest test advances five seconds of independent dynamics from each initial and target layout. It checks the shared Set B scorer. NPZ files contain every step in simulation order, nine robot coordinates then one xyz + xyzw pose per slot in scene.json start order. The last column of camera.csv counts individual frames above 1000/30 ms. FPS is total frames divided by total time.
- Newton uses SolverMuJoCo on CPU at 2 ms with multiple contact points, friction including rolling and torsion, and zero proximity gap. This is a tuned contact model. PhysX uses the benchmark's 4 ms step. All 63 target instances should still pass after five seconds. No objects are pinned. The test does not establish general superiority or cover deformables.
- The grasp test interpolates seven measured joints as servo references and ramps gripper targets for the first six actions in oi_0930. Long agent pauses are trimmed. All object motion and finger positions are solved. The recorded pick frame costs include 16 or 17 physics steps and one GPU render. Encoding runs afterward. This checks a manipulation primitive. The live CLI above exercises planning, force protection and clock accounting through the regular SimpleRUA tools.

## Standalone OptiX on R580

Newton 1.9 added the experimental OptiX backend for SensorCamera. The upstream bindings require a newer OptiX runtime than driver 580.196.07 provides. For the rigid scene camera, build private SDK 9.0 wheels once on Linux x86_64 with Bash, uv, Python 3.12 development headers, curl and g++. The build downloads pinned NVIDIA sources and CUDA development packages. Keep the same Python ABI and compatible glibc and libstdc++ on the target. No system CUDA toolkit or Isaac Sim installation is needed.

```bash
build=output/$(date +%y%m%d-%H%M%S)-optix90
bash scripts/newton/build_optix90.sh "$build"
```

Copy the two wheels together to each compatible host. Set DIST to their directory and ASSETS to the directory of exported scenes. The install uses uv and downloads the CUDA 12 build of Warp 1.20.1 and the simulator dependencies. Use a fresh Warp cache for this build.

```bash
set -eu
out=output/$(date +%y%m%d-%H%M%S)-optix90-run
bash scripts/newton/install_optix90.sh "$DIST" "$out"
export TMPDIR="$PWD/$out/tmp" WARP_CACHE_PATH="$PWD/$out/tmp/warp" XDG_CACHE_HOME="$PWD/$out/tmp/cache"
for folder in "$ASSETS"/oi_*; do
    "$out/env/bin/python" scripts/newton/camera.py "$folder" "$out/optix" --backend optix --samples 4
done
```

Use `--backend warp` in the same environment for the software BVH reference. Both SensorCamera paths use the same lighting and shadows. The separate ViewerRTX renderer requires the full environment above. The SDK 9.0 adaptation disables cluster builds and cooperative vectors, and forces fresh hit barycentrics per subsample to preserve texture coordinates. Validate start, goal and motion stills against Warp when changing the toolchain. The private wheels cover this camera experiment only.

## Tape collision geometry

The Newton exporter reads `newton_ring_mm` in `configs/organizeit_assets.toml` by dataset asset ID. Tape 003 and 004 use 24 convex wedges with a hollow center and planar ends. The visual mesh, inertia, mass, center of mass, friction and scoring symmetry stay with the source asset. Re-export oi_0477 and oi_0757 after updating the dimensions. With both rolls and oi_0930 exported, run the controller, drop and push checks together.

```bash
ASP_NEWTON_ASSETS="$out/live" ASP_NEWTON_RINGS="$out/live" "$py" -m unittest discover -s tests -p test_newton.py
```

The probe drops a vertical marker through each bore and uses one finger to push each free roll. Short waypoints keep approach speed down. A fast sweep can cross 50 N at the rim and trigger the normal retreat.

## Cutting board handle

The original single convex shape covers the triangular hole visible in the board. For the board listed under `newton_collision`, the exporter merges planar top triangles into convex patches and includes the corresponding lower face and rim vertices. The material, mass, inertia and visual mesh stay unchanged. Re-export oi_0326 and oi_0271 to get the open handle. Previously exported scenes keep their original collision shapes.

```bash
ASP_NEWTON_BOARDS="$out/live" "$py" -m unittest discover -s tests -p test_newton.py
```

The test lowers an open gripper through the handle and then repeats the descent over solid material. Only the second descent should trigger a retreat. A separate regression replays a horizontal edge push with the same 50 N protection active.

### Stacked objects and knife collision geometry

The knife with asset ID `objaverse:obj:knife:7` has separate blade and handle meshes. The previous 32 convex pieces produced 60 simultaneous contacts with the board in the goal pose. The exporter uses one blade hull and five handle sections. The four cuts in `newton_hull_cuts_mm` follow the handle's changing width in its local frame. The convex volumes exceed the closed visual meshes by 1.93% for the blade and 1.02% for the handle. Mass, inertia and rendering are unchanged. Re-export both board scenes when moving from the original Newton version.

Run `TestBoard` against fresh exports to check the clearance of the handle, solid contact, lateral sliding and drift in both goal layouts. For a full idle test, initialize a fresh solver for each start and goal layout, step for 900 simulated seconds and compare each one-second pose sample with the one at 5 seconds. Also check initial settling separately against the supplied poses. Measure the cost with the target layout loaded, as stacked objects can generate many more contacts than the initial layout.

## Continue a Newton episode

The CLI saves `trace/endpoint.npz` at the last evaluated frame on exit or timeout. It also attempts this during Python exception cleanup. Hard kills and loss of power can prevent the write. Keep the matching exported scene directory. The snapshot contains private state and belongs outside the agent sandbox.

```bash
"$py" -m as_pictured.cli --task "$task" --newton-assets "$out/live" \
  --resume-from "$previous/trace/endpoint.npz" --extra-seconds 600 \
  --agent scripted --output "$out/continuations"
```

Use the usual agent, model and effort flags for a live trial. The default extra budget is 600 seconds. The new directory has its own video, timing, scores per frame, agent workspace and endpoint. Its entry records the parent path and tick. The official audit rejects continuations. The original score stays fixed.

The physics worker restores Newton coordinates and velocities, MuJoCo integration state, drive targets, contact flags, wrist history, and any active motion or retreat. The new segment starts at local tick zero. Remaining motion from the parent is logged as `continuation.motion.*`. The agent starts a new session with the restored observation and goal. Conversation, outstanding model requests, scripts and unissued actions are outside the snapshot. Older pose-only archives lack the required state.
