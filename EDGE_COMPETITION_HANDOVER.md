# EdgeAI competition handover

The [Edge watcher](edge_node/README.md) combines the Part 1 map, targets and
four robot poses, validates the submission and prepares Part 2 assignments.
The [Part 2 console](edge_node/PART2.md) dispatches through the robot agents after an explicit start. Part 3 supports one initial instruction
in development and still needs live updates.

Use the [README](README.md) for setup and [transport runbook](docs/edge_physical_transport.md)
for simulator profiles, evidence and organizer questions. The organizer's
Final Competition Rulebook and Robot Deployment Guide supersede midterm
demo requirements. They are distributed separately from the repository.

## Part 1: Explore, map and detect

**Current:** One explorer maps and localizes with SLAM, drives to live
frontiers and sweeps its camera. After Nav2 aborts a frontier, the explorer
tries other areas before retrying it. ArUco processing starts only when the run
starts. It projects calibrated observations into the map at the image
timestamp and exports one position per target. The target catalog uses
DICT_4X4_50, IDs 1–10 and a 160 mm black square.

On hardware, each parked robot runs its own scan matcher and AMCL. Start
the [three parked workers](docs/part1_edge_setup.md#start-the-parked-robots-first)
before Dopey explores. Each retrieves the verified map over SSH, sends
stationary poses to Edge and waits without enabling navigation. The separate DDS
relay distributes the common map and returns localization observations; it
does not send motion commands. Each robot continues on its last map if the
relay stops and can start independently from a saved map. Finish cancels
exploration, waits for measured standstill and freezes `map.pgm`,
`map.yaml`, `targets.csv` and `robots.csv`.

**Run:** Start Gazebo in one terminal and the control commands in a second,
using the same ROS domain:

```bash
./start_part1.sh enable_rviz:=false 'gz_args:=-r -s' \
  organizer_frame:=world 'map_to_organizer:=[0.70, 0.70, 1.570796326795]'

# Second terminal
./part1_control.sh start
./part1_control.sh status
./part1_control.sh save

run_dir=$(cat runs/part1/latest_run.txt)
PYTHONPATH=src/edgeai_rescue .pixi/envs/default/bin/python \
  -m edgeai_rescue.stage1_handoff "$run_dir/submission" --require-ready
```

With a custom `output_root:=...`, give the control shell the same path
as `PART1_OUTPUT_ROOT`. A one-robot bench run can Save but is not a
competition bundle. The Edge validator requires four robot records and checks
the frame and revision; `--require-ready` also requires four localized poses.
The example transform comes from the default Gazebo explorer start. For the
physical run, replace it with the measured transform to the organizer's frame;
the validator does not require the transform to be present.

For the real test, start the existing drivers and follow the
[hardware setup](README.md#real-robots). Both Part 1 hardware scripts select
Dopey as `robot1` on domain 3. Use the [automatic upload](docs/part1_edge_setup.md#automatic-upload-from-robot-1)
for the single-robot exploration run. For the separate live relay, launch the
[localizer on every parked robot](README.md#run-localization-on-each-robot)
in its assigned domain before starting the explorer. Use measured frames
and assigned domains. Run `./part1_control.sh --hardware preflight` before
Start and `./part1_control.sh --hardware save` before stopping the launch.
[Run RViz on a laptop](README.md#monitor-the-real-test-with-rviz) over the
same DDS network, or opt in on a graphical launch host. Hardware never
starts Gazebo.

**Still needed:**

1. Verify physical TF, clocks, DDS and velocity command ownership. Rehearse
   obstacle avoidance, cancellation and measured stop under supervision.
2. Run all four against a live SLAM map. Check map growth, real ArUco
   estimates and independent localization without moving the parked robots.
   Check that missing or ambiguous observations do not produce ready poses.
3. Save twice and compare the frozen output. Confirm the organizer transform,
   timing and schema, transfer the unchanged bundle to Edge and validate it.
   Preserve the map and robot positions. Record approved recovery separately.

Code: [launch](src/edgeai_robot_description/launch/part1.launch.py),
[robot-local launch](src/edgeai_aruco/launch/part1_localization.launch.py),
[relay](src/edgeai_aruco/edgeai_aruco/part1_relay.py),
[recorder](src/edgeai_aruco/edgeai_aruco/part1_record.py) and
[Edge validator](src/edgeai_rescue/edgeai_rescue/stage1_handoff.py).

## Part 2: Allocate and execute rescues on Edge

On Edge run `./edge_node/start.sh` before exploration. The
[planner](src/edgeai_rescue/edgeai_rescue/stage2_plan.py) uses the frozen
map to prepare goals and queues in `~/edgeai-stage1/runs/<run_id>/plan.json`.
Review skipped tasks and flagged starts before any supervised motion test.

Use the [four-robot hardware runbook](edge_node/PART2.md) for the Edge
console and local agents. At the official start Edge recalculates the plan
from live poses, sends Nav2 goals and grants route-specific reservations
over the robot-initiated SSH sessions. A closed-loop rehearsal with four
local Nav2 stacks, synthetic sensors and local SSH stand-ins completed
S1 and C1. A separate simulated link loss stopped all three moving robots.
Physical acceptance remains open.

The default simulator launcher is the two-robot midterm FSM on a prepared map. Standalone Edge supports up to four simulated robots with Nav2 and AMCL.
Use `mission_mode:=edge_bridge` for Edge-led execution, or `fleet` for
the ROS-only traffic demo. Neither transport profile is a hardware adapter.

**Run:** The [transport runbook](docs/edge_physical_transport.md#run-either-simulator-transport)
has the simulator, Edge client and arming commands. Match the mission and
profile in both terminals. Use `edge_fleet_isolated.yaml` for TCP, or
`edge_fleet_http_sim.yaml` for HTTP telemetry and TCP commands. Compare
them on the spaced fixture, then use `traffic_row_mission.yaml` and
`traffic_row_plan.yaml` with `enable_traffic:=true` for close starts.

A rescue only completes after measured standstill: one robot within 0.5 m
for 10 consecutive seconds, or two robots within 0.7 m for the same
10 seconds. Motion, invalid observations or leaving the radius reset an
unfinished hold. Check `runs/edge_client/` and `runs/part2/`; Nav2 success
alone does not prove rescue. Stop Edge before stopping the simulator.

**Still needed:**

1. Investigate the four-robot traffic checks. The close-start TCP run
   stopped on stale robot 1 TF after completing S1; the spaced-start split
   run did not arm its full roster. Capture goal IDs, route permits,
   collision and costmap records, odometry and holds. Keep freshness and
   motion locks intact. The close-start split C1 stall also remains open.
2. Verify the generated approach poses against measured footprints and
   on-site starts. Check route clearance on a changed practice map,
   especially for robots visible in the frozen scan.
3. Confirm the physical telemetry and motion contract, then validate command
   ownership, the local watchdog, feedback, cancel and stop with one robot,
   two and four. Confirm the draft columns in the generated
   `task_allocation.csv`, `rescue_results.csv` and `robots.csv` with the organizers.

Code: [Edge CLI](src/edgeai_rescue/edgeai_rescue/edge_client.py),
[coordinator](src/edgeai_rescue/edgeai_rescue/edge_coordinator.py),
[scheduler](src/edgeai_rescue/edgeai_rescue/scheduler.py),
[traffic arbitration](src/edgeai_rescue/edgeai_rescue/traffic.py) and
[hold verification](src/edgeai_rescue/edgeai_rescue/verification.py).

## Part 3: Apply instructions without losing rescue history

The [instruction demo](src/edgeai_rescue/README.md#llm-guided-mission-task-2b)
validates one initial English instruction with a loopback model endpoint
before opening robot connections. A fake model exercised S1 then C1. The
ROS-only LLM demo and standalone Edge path are separate; neither is the
competition's live-update workflow.

```bash
source ./setup_workspace.bash
PYTHONPATH=src/edgeai_rescue OPENBLAS_NUM_THREADS=1 \
  python -B -m pytest -q src/edgeai_rescue/test/test_instruction_interpreter.py
```

Agree on the teammate's structured instruction contract. Add atomic updates
to the existing coordinator, preserve completed work by task ID and change
only affected goals. Validate participant/robot constraints and absolute
or relative virtual targets. Test real local inference, ambiguous or
duplicate requests, changes during motion, and a Part 2→3 run without
resetting the roster or completion history. Generate the required
`instructions.json`, `llm_outputs.json`, `task_updates.json`,
`rescue_results.csv` and `robots.csv`.

## Physical interface boundary

The December 8 organizer guide lists these assignments. Reconfirm them for
the test slot:

| Software ID | Robot | ROS domain | Organizer Edge command port |
|---|---|---:|---:|
| robot1 | Dopey | 3 | 8787 |
| robot2 | Grumpy | 5 | 8767 |
| robot3 | Bashful | 0 | 8777 |
| robot4 | Happy | 2 | 8797 |

The organizer's HTTP `POST /odom` feed contains robot-local odometry,
not a shared map pose or ROS relay. The tunnel protocol documents PING and
STOP, not Nav2 goals. Do not send the simulation protocol to those ports.
Confirm [identity, telemetry, clock, goals, stop and deployment](docs/edge_physical_transport.md#questions-for-the-organizer-and-navigation-team)
without changing shared infrastructure or assuming the synthetic schemas
are the live contract.

Confirm competition deadlines and export schemas. Stop in place, keep the
map, poses and completed records across stages, and do not manually edit
frozen evidence.

## Validation checkpoints

| Check | Evidence and limits |
|---|---|
| Robot-local localization | Four DDS domains with distinct synthetic LiDAR/odometry streams localized within 5 cm of fixture truth; all four cold-started from the frozen map and continued pose updates after relay loss. The real recorder's bundle passed `--require-ready`. No physical run. |
| Part 1 exploration | The four-robot Gazebo rehearsal froze at 51.23 simulated seconds with both fixture targets (S1 and C1) and four localized robot poses. The four files passed the Edge readiness check and included a transform to Gazebo `world`. Saving again left all four SHA-256 hashes unchanged. The physical arena transform and hardware run are still unverified. |
| Part 2 midterm FSM | The two-robot test finished S1 and C1 in 57.312 simulated seconds, with 10.026 s and 10.015 s verified holds. |
| Part 2 four-robot baselines | Without traffic reservations, both spaced-start runs finished both rescues: split HTTP/TCP in 14.803 simulated seconds and TCP in 27.719 s (one S1 retry). |
| Part 2 traffic-enabled simulation | Close-start TCP finished S1, then stopped because robot 1 TF was 0.502 s old, beyond the 0.5 s cutoff. Spaced-start split did not arm the full roster. The watchdogs and motion locks were left unchanged. |
| Part 3 | Mock model and standalone validation only. Real inference, live updates and official exports remain pending. |

## Local regression

Use the existing Pixi/ROS overlay. Rebuild when launch resources or entry
points change. Tests use local TCP/HTTP fixtures. The Part 1 rehearsal
regression run passed all 236 tests, including the frontier retry check.

```bash
source ./setup_workspace.bash
export PYTHONPATH="$PWD/src/edgeai_rescue:$PWD/src/edgeai_aruco${PYTHONPATH:+:$PYTHONPATH}"
export PYTHONDONTWRITEBYTECODE=1 OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1
python -m pytest -q -p no:cacheprovider src/edgeai_rescue/test src/edgeai_aruco/test \
  src/edgeai_robot_description/test src/mrtsp_exploration_ros2/test --tb=short
```

**Next:** Rehearse Part 1 on hardware, wire its bundle into Part 2 planning,
reproduce the close-start transport case, then implement a Part 3 update
on retained state. Record exact profiles, commands, results and cleanup.
