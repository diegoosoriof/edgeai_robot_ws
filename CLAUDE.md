# CLAUDE.md

This file provides guidance to Claude Code (claude.ai/code) when working with code in this repository.

## What this is

ROS 2 Jazzy colcon workspace for the KTH EdgeAI Robotics Challenge (Gazebo Harmonic simulation plus real-robot hardware mode). Three competition stages:

- **Part 1**: explore, map (SLAM Toolbox), detect ArUco targets, then freeze a Stage 1 bundle (`map.pgm`, `map.yaml`, `targets.csv`, `robots.csv`).
- **Part 2**: allocate and execute rescues (S1 single-robot, C1 cooperative) with per-robot AMCL/Nav2 on a *prepared* map. It does **not** yet plan from the Part 1 bundle.
- **Part 3**: an LLM turns an English instruction into a structured plan. Only one initial instruction is supported; live mid-mission updates are not implemented.

`EDGE_COMPETITION_HANDOVER.md` is the source of truth for what is verified, what is still open, and the physical robot/port/domain assignments. `docs/edge_physical_transport.md` is the Edge transport runbook. Read these before changing Part 2/3 transport or claiming something works on hardware.

## Environment and build

Pixi supplies ROS 2, Gazebo and every dependency (`pixi.toml`). Don't mix it with a system ROS install.

```bash
git submodule update --init --recursive   # src/mrtsp_exploration_ros2 is a submodule
pixi install
pixi run colcon build --symlink-install
source setup_workspace.bash               # in every additional terminal
```

- Selective rebuild: `colcon build --symlink-install --packages-select edgeai_traffic_bt edgeai_rescue` (after sourcing).
- With `--symlink-install`, Python edits need only a node restart. Rebuild when you add files or change launch files, configs, installed resources or entry points.
- `setup_workspace.bash` forces Cyclone DDS with the loopback config `src/edgeai_robot_description/config/rescue_simulation_dds.xml` and `ROS_DOMAIN_ID=0` by default. `EDGEAI_RUNTIME=hardware` drops the loopback config so the real network can be used. Launches on the same domain share topics, so stop one before starting another.
- `.vscode/settings.json` and `andres.md` are stale personal notes. The launch files `andres.md` names no longer exist.

## Tests

Most logic is ROS-independent, so tests run as plain pytest. Run them from the workspace root:

```bash
source ./setup_workspace.bash
export PYTHONPATH="$PWD/src/edgeai_rescue:$PWD/src/edgeai_aruco${PYTHONPATH:+:$PYTHONPATH}"
export PYTHONDONTWRITEBYTECODE=1 OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1
python -m pytest -q -p no:cacheprovider src/edgeai_rescue/test src/edgeai_aruco/test \
  src/edgeai_robot_description/test src/mrtsp_exploration_ros2/test --tb=short

# Single test
python -m pytest -q -p no:cacheprovider \
  src/edgeai_rescue/test/test_instruction_interpreter.py::test_instruction_executes_normal_then_cooperative_rescue_with_mock_robots
```

- Edge/transport tests use local TCP/HTTP loopback fixtures, not ROS or Gazebo.
- `src/edgeai_robot_description/test/verify_rescue_arena.py --output-dir /tmp/x` is a separate Gazebo sensor smoke test that needs EGL rendering. It is not part of pytest.
- No automated test runs a full Part 2 Gazebo mission.
- Through colcon: `env -u PYTHONPATH pixi run colcon test --packages-select edgeai_aruco --event-handlers console_direct+`.

## Running

| Purpose | Command |
|---|---|
| Part 1 sim (4 robots; robot1 explores, 3 parked) | `./start_part1.sh`, then in a 2nd terminal `./part1_control.sh start`, `status`, `save` |
| Part 1 hardware | `./start_part1.sh --hardware odom_frame:=… base_frame:=… camera_frame:=…`, then `./part1_control.sh --hardware preflight\|start\|status\|save` |
| Hardware SLAM + Nav2 only (RViz 2D Goal Pose) | `EDGEAI_RUNTIME=hardware source ./setup_workspace.bash; ros2 launch edgeai_robot_description navigation.launch.py`, RViz with `rviz/navigation.rviz`. Run it on the robot, not over Wi-Fi. |
| Validate a Stage 1 bundle on Edge | `PYTHONPATH=src/edgeai_rescue python -m edgeai_rescue.stage1_handoff "$(cat runs/part1/latest_run.txt)/submission" --require-ready` |
| Part 2 sim | `./start_part2.sh [mission_mode:=fsm\|fleet\|llm\|edge\|edge_bridge] [num_robots:=1..4] [enable_traffic:=true]` |
| Standalone Edge coordinator | `python -m edgeai_rescue.edge_client --map-yaml … --mission-config … --arena-share src/edgeai_robot_description --footprint-file … --fleet <profile> --plan <plan>`. For the full commands, see `src/edgeai_rescue/README.md`. |
| Headless | add `enable_rviz:=false 'gz_args:=-r -s --headless-rendering'` |

- Part 1: call Start once per launch. Save before you stop the launch. Relaunch for a fresh run.
- Part 2 Edge runs: arm each bridge with `/robotN/rescue/start`. Stop Edge before you stop the simulator.
- Evidence goes to `runs/part1/`, `runs/part2/` and `runs/edge_client/`. Never edit frozen evidence by hand.

## Architecture

### Packages (`src/`)

- **`edgeai_robot_description`** (CMake) is the single source of shared assets for both parts. It holds the arena world `worlds/rescue_arena.sdf`, the target stands `models/rescue_target_{S1,C1}`, the robot URDF/xacro, start poses (`config/rescue_robots.yaml`, `stage1_robots.yaml`) and target specs (`config/rescue_targets.yaml`). It also has the Part 1 launch `launch/part1.launch.py`. Part 2 has no arena copies of its own.
- **`edgeai_aruco`** (Python) handles perception and the Part 1 adapters:
  - `detection.py` does pure OpenCV detection. `node.py` is its ROS transport.
  - `registry.py` remembers markers in a fixed frame and is gated by `/part1/run_enabled`.
  - `part1_explorer.py` handles the start gate and camera sweeps. Frontier goals come from the `mrtsp_exploration_ros2` submodule.
  - `scan_initializer.py` and `global_scan.py` do scan-to-map AMCL init for parked robots.
  - `part1_relay.py` carries the map and pose across ROS domains and never sends motion.
  - `part1_record.py` and `stage1_export.py` record evidence and freeze the bundle.
  - `launch/part1_localization.launch.py` runs on each parked hardware robot.
- **`edgeai_rescue`** (Python) holds Part 2/3 rescue logic, the prepared map (`maps/rescue_reference.*`), the Nav2 tuning and `launch/rescue_part2.launch.py`.
- **`edgeai_traffic_bt`** (C++) is a Nav2 behavior-tree plugin (`ReservedNavigation`). It halts FollowPath while a traffic reservation is denied, and is used with `config/nav2_traffic.yaml` and `reserved_navigation.xml`.
- **`mrtsp_exploration_ros2`** is an upstream git submodule for frontier exploration. Avoid editing it unless the change is intended for the submodule.

### Core design pattern in `edgeai_rescue`

Decision logic is pure Python and ROS-free. ROS nodes are thin adapters.

- `fsm.py`, `executor.py`, `scheduler.py`, `verification.py`, `traffic.py`, `mission_plan.py`, `geometry.py` and `stage1_handoff.py` hold no ROS imports. The FSM and executor emit *effects* instead of making blocking ROS calls.
- `*_node.py`, `navigation.py` and `ros_support.py` wire those effects to ROS/Nav2. Keep new logic on the pure side so it stays testable with plain pytest.
- `edge_coordinator.py` runs the same executor against timestamped robot snapshots without ROS. `edge_client.py` is its CLI and talks to robots over `edge_wire.py` (bounded NDJSON over TCP), optionally with `http_telemetry.py` (HTTP state uplink).
- On the robot side, `gazebo_bridge.py` is the per-robot ROS/Nav2 bridge for `edge_bridge` mode. `gazebo_edge.py` is the same-process `edge` mode.
- Fleet profiles live in `config/edge_fleet_*.yaml` and take `simulation_tcp` or `simulation_http_tcp` transports. Each profile can put robots in separate ROS domains. `simulation_monitor.py` shares verification across those domains.
- The LLM path is `llm_client.py` and `instruction_interpreter.py`. It accepts loopback OpenAI-compatible endpoints only. The LLM describes *what* to do and in *which order*. It never assigns robots or supplies coordinates; the scheduler and executor own allocation.

### Mission modes (`start_part2.sh mission_mode:=`)

- `fsm` is the default: the hardcoded two-robot midterm FSM, which requires exactly robot1 and robot2.
- `fleet` is the ROS-only four-robot demo with traffic reservations.
- `llm` runs `llm_planner` and `task_executor`.
- `edge` is a same-process Edge coordinator with one robot.
- `edge_bridge` runs per-robot TCP bridges for the external `edge_client`.

### Invariants to preserve

- **Rescue completion is decided by `verification.py`, never by Nav2 success.**
  - S1: one robot within 0.5 m for 10 continuous seconds.
  - C1: two robots within 0.7 m simultaneously for 10 continuous seconds.
  - Motion, stale or invalid localization, or leaving the radius resets an unfinished hold.
- **Safety locks fail closed.**
  - Stale TF or telemetry (0.5 s cutoff), a clock stall or a lost lease cancels motion and locks the robot.
  - A new session starts disarmed.
  - Don't loosen freshness checks, watchdogs or motion locks to make a run pass. The handover says so explicitly.
- **Arena consistency is tested.**
  - Target centers and radii in the SDF must match `rescue_targets.yaml`.
  - After changing marker dict, size or IDs, run `ros2 run edgeai_robot_description generate_rescue_targets.py --config src/edgeai_robot_description/config/rescue_targets.yaml --models-dir src/edgeai_robot_description/models`.
  - After any collision-geometry change, run `ros2 run edgeai_rescue generate_reference_map --output src/edgeai_rescue/maps/rescue_reference` and rebuild.
- **Frames.**
  - The arena is 0–5 m in x/y, with +X east and +Y north.
  - The Part 2 prepared map frame equals arena coordinates (resolution 0.025, origin −0.25, −0.25).
  - The Part 1 SLAM map has its own origin and needs `organizer_frame` / `map_to_organizer:=[x,y,yaw]` to align.
  - Rescue distances are measured from `base_footprint`.
- **Hardware boundary.** The simulation NDJSON/HTTP protocols are team-defined. Never send them to the organizer's ports. Those ports document only PING/STOP and `POST /odom`.
