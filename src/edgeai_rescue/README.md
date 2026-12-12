# Part 2: autonomous rescue

Part of the [KTH EdgeAI workspace](../../README.md). Build the workspace once and
use the same environment and arena as Part 1:

```bash
pixi install
pixi run colcon build --symlink-install
./start_part2.sh elapsed_before_part2:=360.0
```

Replace `360.0` with the actual time already used by Part 1 and the transition.
For an independent Part 2 test, omit it. Stop Part 1 before starting Part 2.
All additional terminals use `source setup_workspace.bash`;
`source setup_part2.bash` is a compatibility alias.

This package owns the rescue logic, prepared map and Part 2 Nav2 tuning. It loads
`edgeai_robot_description/worlds/rescue_arena.sdf` and that package's target models,
start poses and target specifications. There are no separate Part 2 arena assets.
The reference map generator uses the same collision geometry.

## Launch options and commands

- `map_yaml:=/path/map.yaml map_image:=/path/map.pgm`: use an aligned team-prepared
  map; the image override is optional.
- `mission_mode:=llm num_robots:=1..4`: LLM planner and task executor instead of the
  hardcoded FSM; see [LLM-guided mission](#llm-guided-mission-task-2b).
- `autostart_mission:=false`: prepare, then call `/rescue/start` (FSM mode).
- `elapsed_before_part2:=360.0`: account for prior task/transition time in the
  780-second budget. There is no automatic timer handoff; keep an external shared
  stopwatch, including any startup or pauses during the transition.
- `evidence_dir:=/path/output`: output root, default `runs/part2`.
- `initial_scan_angle:=0.35`: optional sequential collision-checked localization
  scans, disabled by default and limited to 0.5 rad.
- `enable_rviz:=false gz_args:='-r -s --headless-rendering'`: no GUI.
- `gz_partition:=name`: override the unique per-launch Gazebo partition.

```bash
source setup_workspace.bash
ros2 topic echo /rescue/state
ros2 topic echo /rescue/verification
ros2 topic echo /rescue/progress
ros2 service call /rescue/start std_srvs/srv/Trigger '{}'
ros2 service call /rescue/stop std_srvs/srv/Trigger '{}'
```

## LLM-guided mission (Task 2B)

`mission_mode:=llm` replaces the hardcoded FSM with two nodes (Rulebook 6.6–6.9):

```
/rescue/instruction ─▶ llm_planner ──(LLM on the GPU edge node)──▶ /rescue/mission_plan ─▶ task_executor ─▶ Nav2 per robot
   (std_msgs/String)    prompt + parse + validate                    (JSON task graph)         allocation + coordination
```

```bash
./start_part2.sh mission_mode:=llm num_robots:=2 \
  llm_api_base:=http://127.0.0.1:8000/v1 llm_model:=<served model name>
source setup_workspace.bash
ros2 topic pub --once /rescue/instruction std_msgs/msg/String \
  "{data: 'First rescue S1. After S1 is completed, use two robots to rescue C1.'}"
ros2 topic echo /rescue/llm_status        # interpreting / done / invalid / clarification_required / error
ros2 topic echo /rescue/progress          # task and robot states, estimated makespan
```

**`llm_planner`** sends the instruction, the known targets (name, marker ID, type) and the
selected/configured robot identities to a loopback OpenAI-compatible chat endpoint (for
example, a local vLLM, Ollama, llama.cpp server, or TGI). An empty `model` selects the
first model listed by the server. External endpoints and redirects are rejected. Parameters:
`api_base`, `model`, `api_key` (or `LLM_API_KEY`), `temperature` (0), `max_tokens`,
`timeout`, `overall_timeout`, `max_response_bytes`, `json_mode`, and `max_attempts`.
Malformed JSON may be retried within the bounded attempt count; invalid plans are rejected
as a whole. Clarification-required and unsupported outcomes publish no executable tasks.
The LLM only describes *what* and *in which order*; it cannot assign robots or provide
coordinates or movement commands. The coordinator remains responsible for allocation,
reachability, localization, and rescue verification. Structural validation cannot guarantee
that a model understood arbitrary English correctly.

The ROS-independent terminal client accepts one initial instruction while preserving the
existing structured YAML `--plan` mode:

```bash
PYTHONPATH=src/edgeai_rescue .pixi/envs/default/bin/python -B -m edgeai_rescue.edge_client \
  --map-yaml src/edgeai_rescue/maps/rescue_reference.yaml \
  --mission-config src/edgeai_rescue/config/mission.yaml \
  --arena-share src/edgeai_robot_description \
  --footprint-file src/edgeai_rescue/config/edge_footprint.yaml \
  --endpoint robot2=127.0.0.1:18880 \
  --instruction 'Rescue S1.' --api-base http://127.0.0.1:8000/v1
```

For a fleet profile or multiple bridge endpoints, supply the existing measured
stationarity settings using `--execution-options`. The LLM request is
validated before the client opens any robot bridge connection. For a reproducible
instruction-to-mock-rescue demonstration using a deterministic fake HTTP server and no
ROS or inference model, run:

```bash
PYTHONPATH=src/edgeai_rescue:src/edgeai_aruco PYTHONDONTWRITEBYTECODE=1 OPENBLAS_NUM_THREADS=1 \
  .pixi/envs/default/bin/python -B -m pytest -q -p no:cacheprovider \
  src/edgeai_rescue/test/test_instruction_interpreter.py::test_instruction_executes_normal_then_cooperative_rescue_with_mock_robots
```

### Local Edge fleet

The Edge client accepts one to four enabled robots from a version 1
`simulation_tcp` profile. IDs must match starts in `robots` or `additional_robots`
in the mission configuration. All profile endpoints are on `127.0.0.1` and use
distinct unreserved ports. Entries are enabled unless they set `enabled: false`.
Optional `ros_domain_id` values apply to the entire enabled roster and must be
distinct. The `fleet_profile` launch argument uses these IDs to place each
bridge and its robot stack in a separate ROS domain. Profiles without domain
IDs run in the current shared domain.

Start the existing two-robot Gazebo bridges with their default ports.

```bash
./start_part2.sh mission_mode:=edge_bridge num_robots:=2 enable_rviz:=false 'gz_args:=-r -s'
```

In another terminal, run the checked-in profile and structured development plan.

```bash
PKG=src/edgeai_rescue
PYTHONPATH="$PKG" .pixi/envs/default/bin/python -B -m edgeai_rescue.edge_client \
  --map-yaml "$PKG/maps/rescue_reference.yaml" --mission-config "$PKG/config/mission.yaml" \
  --arena-share src/edgeai_robot_description --footprint-file "$PKG/config/edge_footprint.yaml" \
  --fleet "$PKG/config/edge_fleet_local.yaml" --plan "$PKG/config/edge_fleet_demo.yaml"
```

Authorize each simulation bridge using its `/robotN/rescue/start` service.
Progress begins once all enabled peers are armed with fresh observations.
The existing `--endpoint` and single-robot options remain available separately.
Once armed, an Edge run stops if the shared simulation clock stalls for five
wall-clock seconds. Set `executor.clock_stall_timeout` in the mission
configuration to change that deadline.

#### Four-robot Gazebo demo

Run the following from the workspace root in three WSL terminals. The four ROS
bridges listen on `127.0.0.1:18868` through `127.0.0.1:18871` in one shared ROS
domain. The RViz configuration includes all four robot models and their plans.

1. Start Gazebo and RViz with the optional demo starts.

   ```bash
   export ROS_DOMAIN_ID=87
   export LIBGL_ALWAYS_SOFTWARE=1 GALLIUM_DRIVER=llvmpipe LP_NUM_THREADS=2
   export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1
   ./start_part2.sh mission_mode:=edge_bridge num_robots:=4 enable_rviz:=true \
     config_file:=src/edgeai_rescue/config/edge_four_demo_mission.yaml 'gz_args:=-r -s'
   ```

2. Start the coordinator in a separate terminal.

   ```bash
   PKG=src/edgeai_rescue
   PYTHONPATH="$PKG" .pixi/envs/default/bin/python -B -m edgeai_rescue.edge_client \
     --map-yaml "$PKG/maps/rescue_reference.yaml" \
     --mission-config "$PKG/config/edge_four_demo_mission.yaml" \
     --arena-share src/edgeai_robot_description --footprint-file "$PKG/config/edge_footprint.yaml" \
     --fleet "$PKG/config/edge_fleet_four.yaml" --plan "$PKG/config/edge_four_demo_plan.yaml"
   ```

3. After the coordinator logs all four `connected` events, authorize the four bridges.
   Retry any service that reports `success=False` once localization is ready.

   ```bash
   export ROS_DOMAIN_ID=87
   source ./setup_workspace.bash
   for robot in robot1 robot2 robot3 robot4; do
     ros2 service call "/$robot/rescue/start" std_srvs/srv/Trigger '{}'
   done
   ```

The coordinator prints a `summary` after the mission. Stop the launch in the
first terminal with `Ctrl+C` when done. The demo places robots in separate
parts of the existing arena so S1 and C1 can run concurrently. The scheduler
chooses the assignments, and each target still requires a 10-second measured
stationary hold. This plan needs three robots to move and keeps one available.
The stock `mission.yaml` also starts all four bridges. With its clustered starts
and the two-robot `edge_fleet_demo.yaml` plan, Nav2 encountered blocked paths and
the acceptance run was stopped before either rescue completed.

#### Four robots in independent ROS domains

Run the commands from the workspace root. Stop the shared-domain demo first so
the loopback bridge ports are available. Build the rescue packages first.
[Build command](#traffic-reservations-in-gazebo)

1. Start one Gazebo server and four ROS robot stacks with the domain IDs and
   bridge ports from the fleet profile. The Edge client reads the same robot
   IDs and TCP endpoints from that profile.

   ```bash
   export LIBGL_ALWAYS_SOFTWARE=1 GALLIUM_DRIVER=llvmpipe LP_NUM_THREADS=2
   export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1
   ./start_part2.sh mission_mode:=edge_bridge num_robots:=4 enable_rviz:=false \
     config_file:=src/edgeai_rescue/config/edge_four_demo_mission.yaml \
     fleet_profile:=src/edgeai_rescue/config/edge_fleet_isolated.yaml 'gz_args:=-r -s'
   ```

2. In another terminal, launch the coordinator with the same profile.

   ```bash
   PKG=src/edgeai_rescue
   PYTHONPATH="$PKG" .pixi/envs/default/bin/python -B -m edgeai_rescue.edge_client \
     --map-yaml "$PKG/maps/rescue_reference.yaml" \
     --mission-config "$PKG/config/edge_four_demo_mission.yaml" \
     --arena-share src/edgeai_robot_description --footprint-file "$PKG/config/edge_footprint.yaml" \
     --fleet "$PKG/config/edge_fleet_isolated.yaml" --plan "$PKG/config/edge_four_demo_plan.yaml"
   ```

3. After the four `connected` events, arm each robot in its assigned domain.

   ```bash
   source ./setup_workspace.bash
   for index in 1 2 3 4; do
     ROS_DOMAIN_ID=$((87 + index)) ros2 service call "/robot$index/rescue/start" std_srvs/srv/Trigger '{}'
   done
   ```

   Retry any rejected arm call after localization is ready. Stop the Gazebo
   launch with `Ctrl+C` after the coordinator prints its summary.

Each robot has a local map server, clock bridge, Nav2, AMCL and peer safety
publisher. The simulation monitor reads localization in each domain and relays
the common verification and mission progress snapshots. Navigation actions,
velocity topics and arming services stay in their respective robot domains.
If enabled, RViz displays the first robot's domain. For a smaller test fleet,
disable entries in a copy of the profile, match `num_robots` to the enabled
count and choose a feasible plan. The one-robot arm service is `/rescue/start`.

#### Traffic reservations in Gazebo

Build the behavior-tree plugin and rescue package in the existing workspace.

```bash
source ./setup_workspace.bash
colcon build --symlink-install --packages-select edgeai_traffic_bt edgeai_rescue
```

For standalone Edge, follow either four-robot demo above and add
`enable_traffic:=true` to the launch command. Use the same mission file on
the launch and Edge client. For the close-start traffic fixture, use
`config/traffic_row_mission.yaml` and pass `config/traffic_row_plan.yaml` to the
Edge client. Leave `depart_after_rescue` unset for reserved runs. The separate
Nav2 BackUp action bypasses the reservation tree and is disabled in this mode.
Run the client and bridges from the same build. Both use simulation wire v3.
Arm each bridge once its local navigation and the fleet traffic status are ready.

The shared-domain launch starts one traffic node. The four-domain launch
uses the simulation monitor's per-domain contexts to collect paths, odometry,
and costmaps and send each permission to the owning robot. In both launches
the Edge process submits map-frame goals, and each robot's Nav2 behavior tree
waits for its route permit before driving. Inspect `/rescue/traffic` or enable
the traffic reservation rectangles in RViz. The run directory contains
`traffic_events.jsonl` with route IDs, decisions, ranks, and blockers.

Run the polished standard S1 → C1 plan directly through ROS with
`./start_part2.sh mission_mode:=fleet`. This defaults to four robots in the
close-start layout with traffic enabled and runs the prepared plan through
the ROS task executor.
Set `autostart_mission:=false` to start it using the ROS `/rescue/start`
service. Traffic can also be enabled explicitly for `mission_mode:=llm`.

### Local organizer-protocol diagnostics

Run `python -m edgeai_rescue.organizer_diagnostics emulate atlas rhea` with
`PYTHONPATH=src/edgeai_rescue` and the existing Pixi Python. It prints its ephemeral
loopback command endpoints and a synthetic `/odom` URL. Run
`python -m edgeai_rescue.organizer_diagnostics ping atlas 127.0.0.1:PORT` against
the printed endpoint. The explicit `stop` action records a synthetic zero
Twist in the emulator. The emulator reports receive counts and recorded stops
when interrupted. Its reply fields and odometry payload are test fixtures.
These diagnostics refuse organizer ports and have no mission goal interface.

### Structured mission behavior

The plan is a task graph; `depends_on` edges are prerequisites and tasks without an edge may
run in parallel. `priority` is a soft preference used to break ties:

```json
{"plan_id": "...", "valid": true, "model": "...", "instruction": "...",
 "tasks": [{"id": "s1", "target": "S1", "marker_id": 1, "type": "normal", "depends_on": [], "priority": 0},
           {"id": "c1", "target": "C1", "marker_id": 2, "type": "cooperative", "depends_on": ["s1"], "priority": 0}],
 "rejected": [{"id": "x", "target": null, "reason": "unknown target 'T7'"}], "warnings": [], "notes": ""}
```

Validation is deterministic. Targets may be given by name or marker ID, and the target
registry, not the LLM, sets the type. Unknown targets, cooperative targets with a single
robot and every task that depends on them are rejected with a reason. The remaining
tasks still execute. A plan with a dependency cycle or no executable task is published
with `valid: false`. The executor ignores it and the robots stay locked.
`enable_llm:=false` starts only the executor; you can then publish plans on
`/rescue/mission_plan` yourself.

**`task_executor`** controls `num_robots` (1–4) robots. Robots 3 and 4 start from
`additional_robots` in `config/mission.yaml`. On every plan, task completion or failure,
it computes an allocation that minimizes the estimated makespan (`scheduler.py`):

- Travel times come from shortest paths on the inflated occupancy map, at
  `nominal_speed` plus `leg_overhead` per leg.
- A branch-and-bound search runs over the task orders allowed by the dependencies.
  Each task greedily gets the robot, or robot pair and slot permutation, that finishes it
  earliest. The search is exhaustive for typical missions and anytime (`planning_time`)
  otherwise.
- Independent tasks run in parallel. A cooperative target gets two different robots;
  the first to arrive waits inside its slot.
- A robot whose task still has running prerequisites drives to a **staging pose** outside
  the rescue radius (`staging_margin`) and enters as soon as the verifier confirms the
  prerequisites. No zone is held out of order. Staging poses are computed from the target
  centre, radius and slots, then collision-checked on the map. Optional `staging:`
  overrides them.
- Tasks already dispatched keep their robots. After a navigation failure the task is
  reallocated, possibly to another robot. After `max_task_attempts` the task fails and its
  dependants become infeasible. A robot is withdrawn after `max_robot_failures`
  consecutive failures.
- After a rescue, the robots back up `departure_distance` (Nav2 collision-checked)
  before their next task. Completion always comes from the independent verifier, which
  now checks several targets at once, each with its assigned robots.

Executor tuning is under `executor:` in `config/mission.yaml`; ROS parameters with the
same names override it (`time_budget:=` is also a launch argument). Rescue slots come
from `slots:` or, by default, the FSM `goals:` poses. When the mission ends, all robots
are velocity-locked in place. Driving through another zone does not complete it,
because the dwell resets on leaving.

Records (Rulebook 6.4, 6.9) are written to the evidence directory:
- `llm_records.jsonl`: instruction, prompt, bounded raw replies, selected and served model,
  validation results, retries, latency, and accepted normalized plan.
- `instruction_interpretations.jsonl`: standalone instruction and inference evidence.
- `executor_events.jsonl`: every allocation, navigation goal, task transition (with
  robots and times) and activation.
- `executor_summary_<run>.json`: the plan and the final per-task state, participants and
  completion times.

## Mission and verification

`config/mission.yaml` defines assignments, approach goals, timeouts and localization
thresholds. `configuration.py` merges it with shared
`edgeai_robot_description/config/rescue_robots.yaml` and `rescue_targets.yaml`.
A custom mission file may explicitly override those defaults. Such overrides must
still satisfy the midterm arena and rescue requirements.

Robot2 goes to S1 while robot1 goes to its C1 slot. Robot2 holds at S1 until the
verifier confirms 10 consecutive simulation seconds within 0.5 m; it then backs
out 0.4 m using Nav2 collision checks and plans its route to C1. C1 requires both
robots within 0.7 m simultaneously for 10 consecutive simulation seconds.
Peer footprints enter both costmaps and Collision Monitor. Velocity locks stop
robots on invalid localization, during holds, or while idle/failed.

Nav2 tuning is in `config/nav2.yaml`. Footprints include the URDF's caster
clearance. Part 2 adds a wheel-axle `drive_frame` to the shared URDF in memory;
the original `base_footprint` remains the rescue-distance reference. The 8.75 cm
offset is derived from the URDF, not added to the target coordinates.

The verifier uses fresh AMCL/LiDAR/TF and simulation time, independently of Nav2
results. An unfinished hold resets when a required robot leaves the radius or
observations become invalid. Pausing simulation adds no hold time. A backward
clock jump clears verification and aborts the mission. Restart after a clock reset.
RViz uses `map`; `/rescue/markers` shows rescue circles, centers and black target
labels. These are predefined rescue goals, rather than camera detections.

Evidence is written under a new `runs/part2/run_.../` directory:
`verification.jsonl`, `verification_summary.json`, `mission_events.jsonl`,
`mission_summary.json`, resolved mission config and map metadata. Distance and
hold evidence uses AMCL/TF estimates, not Gazebo ground truth. Physical contact
status is not recorded by this verifier.

## Prepared map and checks

The default map is generated offline from the shared arena, with resolution
0.025 m and origin (−0.25, −0.25). Regenerate after changes to collision geometry:

```bash
ros2 run edgeai_rescue generate_reference_map \
  --output src/edgeai_rescue/maps/rescue_reference
pixi run colcon build --symlink-install
python -m pytest -q src/edgeai_rescue/test
```

The package tests cover mission logic, continuous holds, and map and configuration
consistency. The [competition handover](../../EDGE_COMPETITION_HANDOVER.md) records
the Gazebo results and remaining validation.
