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

This package owns the rescue logic, prepared map and Part 2 Nav2 tuning. The
default mission loads the shared [arena and robot assets](../edgeai_robot_description/).
The reference map is generated from that arena's collision geometry.

## Launch options and commands

`./start_part2.sh` runs the S1 then C1 mission with four robots facing north
in the bottom-left start strip. RViz shows all robot models and granted traffic
paths. Gazebo runs in server mode. Use `num_robots:=3` for a smaller fleet or
`num_robots:=2` for the original fixed two-robot FSM.

- `scenario_seed:=301`: generate a repeatable world and matching map, with
  different obstacles, targets and robot starts.
- `map_yaml:=/path/map.yaml map_image:=/path/map.pgm`: use an aligned team-prepared
  map; the image override is optional.
- `mission_mode:=llm num_robots:=1..4`: LLM planner and task executor instead of the
  hardcoded FSM; see [LLM-guided mission](#llm-guided-mission-task-2b).
- `autostart_mission:=false`: prepare the standard mission, then call `/rescue/start`.
- `elapsed_before_part2:=360.0`: account for prior task/transition time in the
  780-second budget. There is no automatic timer handoff; keep an external shared
  stopwatch, including any startup or pauses during the transition.
- `evidence_dir:=/path/output`: output root, default `runs/part2`.
- `initial_scan_angle:=0.35`: optional sequential collision-checked localization
  scans, disabled by default and limited to 0.5 rad.
- `enable_rviz:=false` closes the RViz view. Use `gz_args:=-r` to open Gazebo's viewer.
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
  llm_api_base:=http://<gpu-node>:8000/v1 llm_model:=<served model name>
source setup_workspace.bash
ros2 topic pub --once /rescue/instruction std_msgs/msg/String \
  "{data: 'First rescue S1. After S1 is completed, use two robots to rescue C1.'}"
ros2 topic echo /rescue/llm_status        # interpreting / done / invalid / error
ros2 topic echo /rescue/progress          # task and robot states, estimated makespan
```

**`llm_planner`** sends the instruction, the known targets (name, marker ID, type) and the
robot count to any OpenAI-compatible chat endpoint (vLLM, Ollama `…:11434/v1`, llama.cpp
server, TGI). An empty `model` selects the first model listed by the server. Parameters:
`api_base`, `model`, `api_key` (or `LLM_API_KEY`), `temperature` (0), `max_tokens`,
`timeout`, `json_mode`, `max_attempts`. Replies may contain prose or code fences.
Unparsable replies and dependency cycles are sent back to the LLM for correction.
The LLM only decides *what* and *in which order*; it never selects robots.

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
  the rescue radius (`staging_margin`). It completes that approach before switching to the
  final slot. A failed optional staging leg waits for the prerequisite and then tries the
  final slot, preserving its teammate's route. No zone is held out of order. Staging poses are computed from the target
  centre, radius and slots, then collision-checked on the map. Optional `staging:`
  overrides them.
- Tasks already dispatched keep their robots. After a navigation failure the task is
  reallocated. Among eligible alternatives the scheduler prefers robot/slot pairs with
  fewer failures on that task, then compares travel estimates. Rescue-slot retries wait `retry_wait` seconds
  to give costmap updates time to arrive. After `max_task_attempts` the task fails and its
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
- `llm_records.jsonl`: instruction, prompt, raw replies, model and served model,
  latency, parsed plan.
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

The Nav2 footprint margins are in the `navigation` section of `config/mission.yaml`.
Planner and controller settings are in `config/nav2.yaml`. Footprints include the URDF's caster
clearance. Part 2 adds a wheel-axle `drive_frame` to the shared URDF in memory;
the original `base_footprint` remains the rescue-distance reference. The 8.75 cm
offset is derived from the URDF, not added to the target coordinates.

The verifier uses fresh AMCL/LiDAR/TF and simulation time, independently of Nav2
results. An unfinished hold resets when a required robot leaves the radius or
observations become invalid. Pausing simulation adds no hold time. A backward
clock jump clears verification and aborts the mission. Restart after a clock reset.
RViz uses `map`; `/rescue/markers` shows rescue circles, centers and black target
labels. These are predefined rescue goals, rather than camera detections.

Each run under `runs/part2/` records the resolved mission, map metadata,
verification samples and traffic changes. Fleet runs write
`executor_events.jsonl` and a terminal executor summary; the fixed-pair FSM
writes `mission_events.jsonl` and its own summary. Distance and hold evidence
uses AMCL/TF estimates and does not record physical contact.

See the [multi-agent change notes](../../diego.md) for traffic tuning, the
meaning of RViz labels, and how to replay the same layout.

## Prepared map and checks

The default map is generated offline from the shared arena, with resolution
0.025 m and origin (−0.25, −0.25). Regenerate after changes to collision geometry:

```bash
ros2 run edgeai_rescue generate_reference_map \
  --output src/edgeai_rescue/maps/rescue_reference
pixi run colcon build --symlink-install
python -m pytest -q src/edgeai_rescue/test
```

The default test run checks mission logic, geometry and the reservation policy.
Set `EDGEAI_TRAFFIC_GAZEBO_TEST=1` to also run live Gazebo mission tests.
The [requirements review](../../docs/midterm_requirements_review.md) explains
what evidence to collect for a scored demonstration.
