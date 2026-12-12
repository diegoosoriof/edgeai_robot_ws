# Edge Node — competition handover and coding-agent instructions

**Checkpoint** 12 December 2026 | Branch `edge-four-robot-sim` with the polished Part 2 traffic integration

**Purpose** Build on the verified four-robot local simulation and work toward a competition-compatible Edge system. Prioritize communication and safe execution.

## 1. Agent instructions and ownership

Reuse working components, make small measurable changes, and distinguish verified behavior from assumptions. Section 8 retains the original assessment checklist. Use the roadmap in section 7 for work approved by the user.

The user owns Edge coordination, fleet communication, configuration, task execution integration, safety and deployment readiness. Teammates own LLM inference/natural-language interpretation and Stage 1 exploration, SLAM/map fusion and target detection. Coordinate with the navigation/localization owners for robot-local navigation and shared-frame poses. Do not develop models, prompts, mapping or detection. Consume teammate outputs through documented interfaces; do not assume those interfaces already exist.

**Minimum checkpoint:** one standalone Edge process can identify, monitor and safely command any configured subset of one to four robots, with separate ROS domains, no robot/arena-specific logic in production algorithms, and a transport compatible with approved competition infrastructure. Official competition still requires all four robots available; smaller fleets are development tests, not a substitute for official acceptance.

## 2. Source of truth and evidence

Use the following project resources in order of relevance. Ask the user for local paths if these files are not accessible to the coding agent; do not invent missing server source or infer support from a filename.

- `KTH_EdgeAI_Final_Competition_Rulebook.docx` — final competition draft, especially Stage 1 sections 3–4, Stage 2 sections 2–9, Stage 3 sections 3–8. Provisional details remain subject to organizer confirmation.
- `Robot_Deployment_Guide.docx` — revised English Real-Robot Startup, Deployment and Team Handover Guide, 8 December 2026, pp. 1–11; authoritative operational baseline over historical kickoff communication suggestions.
- `codebase_analysis.md` — original static analysis, before local changes; not an audit of current code.
- `Edge_AI_Robotics_Challenge_Kickoff.pptx`, `Edge_AI_Robotics_Challenge_Rulebook_V0.docx`, `KTH_EdgeAI_Midterm_Check_Task_Description.docx` — historical context only where not superseded.
- Local Git checkpoint, implementation reports and current Gazebo evidence. Verify current source and reproduce relevant tests before relying on historical line numbers.

## 3. Current system state

### Git and validation

- Development and acceptance used the native WSL workspace `~/edgeai_robot_ws` on the former `llm_api-local` branch.
- The standalone Edge checkpoint is `0fe9d77` (`Implement standalone Edge coordination and distributed robot execution`), based on `6b9a373e1df4a39bad3793e810b6d31c9e001741`. The configurable fleet and four-robot simulation build on that checkpoint.
- **193 regression tests passed** after the four-robot shared-domain changes. **194 passed** after adding independent domains. See section 10 for the regression command.
- Standalone deterministic mock mission: completed S1 then C1 in 20.6 mock seconds.
- User manually observed successful two-robot distributed Gazebo rescue in **64.822 simulated seconds**. Earlier automated acceptance verified normal and cooperative continuous holds and measured stationarity. No controlled evidence of improved rescue speed versus original FSM.
- Four real Gazebo bridges connected, localized and armed in a single ROS domain. The opt-in spaced-start demo completed in **13.877 simulation seconds**. Robot 2 completed S1 with a **10.012 s** stationary hold. Robots 3 and 4 completed C1 with a **10.028 s** overlapping hold. Robot 1 was available throughout. All four were motion-locked after completion, and the test verified shutdown of the launch, Edge client and Gazebo descendants.
- The first four-robot startup exhausted the local CycloneDDS participant index range. Raising the simulation limit to 63 resolved discovery. A subsequent stock-start test connected all four, but Robot 1 could not plan to its staging goal and Nav2 repeatedly predicted a collision on Robot 4's approach to S1. The operator stopped the run and all four locked. The passing fixture uses separated starts and independent tasks with the existing arena geometry, targets and safety thresholds.
- Local fault tests demonstrated cancellation and stopping on stale observations/link loss and disarmed reconnection; proven disconnected target rejected without motion. Alternative maps/IDs/starts had some successful runs, but others stopped on AMCL XY covariance above 0.02. Localization instability remains unresolved; never weaken thresholds to pass tests.
- Fake HTTP LLM server demonstrated one initial English instruction through the interpreter; predefined response, not real inference. No real LLM validation, live mission updates or virtual targets in standalone path.
- No team application deployment to physical robots or actual Edge has been demonstrated. Latest user inspection showed Python listener on Edge 8765, no listeners on the four control ports in that environment. This is not proof of receiver health or robot power state.

### Shared-domain simulation baseline

```text
Prepared map + targets + structured initial plan
                     |
        edge_client.py (standalone Python)
                     |
        edge_coordinator.py / RobotAdapter
                     |
        scheduler / executor / verification
                     |
        custom TCP newline JSON (edge_wire.py)
           one gazebo_bridge per enabled robot
             one Nav2 / AMCL stack per robot
          shared ROS domain + Gazebo world
```

The coordinator is ROS-independent, not a replacement for existing scheduling/navigation algorithms. Robot-side adapters translate ROS observations and high-level Nav2 goals. The current network protocol is **not** the organizer protocol. Preserve the existing simulation backend and isolate transport changes under the adapter interface.

The independent-domain launch reuses the same coordinator and robot bridge protocol. See [M6B](#m6b--independent-ros-domains-in-simulation) for the monitoring and safety topology.

### Key files (under `src/edgeai_rescue/`)

| File | Current role |
|---|---|
| `edgeai_rescue/edge_coordinator.py` | `submit_plan`, `tick`, `stop`; `RobotAdapter.observe/dispatch/cancel/stop`; timestamped observations, goal-correlated feedback, fleet safety |
| `edgeai_rescue/edge_client.py` | Standalone CLI, map/plan input, endpoints, TCP sessions, coordinator loop |
| `edgeai_rescue/edge_fleet.py` | Checks one to four enabled robots, unique IDs, loopback endpoints, and optional domain IDs |
| `edgeai_rescue/edge_wire.py` | Versioned team newline JSON, identity/session/sequence/map validation and bounded socket workers |
| `edgeai_rescue/http_telemetry.py` | Local simulation HTTP telemetry publisher and session-bound receiver |
| `edgeai_rescue/organizer_diagnostics.py` | Local emulator for documented PING/STOP and synthetic odometry; no navigation interface |
| `edgeai_rescue/gazebo_bridge.py` | Per-robot network bridge, start authorization, monotonic communication lease, cancellation, disarmed reconnect |
| `edgeai_rescue/simulation_monitor.py` | Runs the existing pose monitors across local ROS contexts and shares fleet verification and progress |
| `edgeai_rescue/traffic.py`, `traffic_node.py` | Central route arbitration, odometry standstill and costmap checks for priority changes, plus traffic evidence and RViz markers |
| `edgeai_rescue/peer_node.py`, `edgeai_rescue/verifier_node.py` | Reuse fleet verification and peer safety logic, with each isolated robot publishing peer obstacles and locks in its own domain |
| `edgeai_rescue/gazebo_edge.py` | ROS adapter, Nav2 action jobs/feedback, localization and measured odometry, same-process demo support |
| `edgeai_rescue/edge_demo.py` | Deterministic mock adapters and fixture loader; no ROS |
| `edgeai_rescue/llm_client.py`, `instruction_interpreter.py` | ROS-independent inference client and strict initial instruction validation; preserve for teammate |
| `edgeai_rescue/executor.py`, `scheduler.py`, `verification.py`, `geometry.py`, `mission_plan.py` | Shared mission lifecycle, allocation, travel model, geometry, continuous rescue holds and plan validation; reuse |
| `edgeai_rescue/configuration.py`, `launch_support.py`, `navigation.py`, `verifier_node.py`, `executor_node.py` | Existing configuration and ROS integrations, modified in local work |
| `launch/rescue_part2.launch.py`, `setup.py` | Opt-in `edge` / `edge_bridge` modes; original default FSM retained |
| `config/edge_fleet_local.yaml`, `config/edge_fleet_four.yaml` | Two- and four-robot loopback TCP profiles |
| `config/edge_fleet_isolated.yaml` | Four-robot loopback TCP profile with separate simulation domains 88–91 |
| `config/edge_fleet_http_sim.yaml` | Same simulated robots, domains and command ports with the team HTTP uplink enabled |
| `config/edge_fleet_demo.yaml` | Development mission, stationarity limits and arena-specific staging; NOT a complete fleet registry |
| `config/edge_four_demo_mission.yaml`, `config/edge_four_demo_plan.yaml` | Four-robot acceptance starts and independent S1/C1 tasks |
| `config/traffic_row_mission.yaml`, `config/traffic_row_plan.yaml` | Close-start traffic acceptance fixture with C1 dependent on S1 |
| `config/nav2_traffic.yaml`, `config/reserved_navigation.xml`, `../edgeai_traffic_bt/` | Opt-in planner and controller tuning, behavior tree, and compiled Nav2 route gate |
| `config/edge_footprint.yaml` | Simulation footprint, not physically calibrated |
| `test/test_edge_coordinator.py`, `test_edge_network.py`, `test_gazebo_edge.py`, `test_instruction_interpreter.py` | New tests; also preserve existing tests |

The shared-domain baseline accepts one to four robots and uses prepared trinary PGM map and target files, supplied rescue slots and an initial plan. Fleet-wide stop remains the failure policy. Physical transport, arbitrary arena acceptance, live mission updates and competition exports remain open.

## 4. Competition requirements

- Stage 1: unknown arena (~5 x 5 m); one or two explorers, other robots stationary and connected. Edge receives unified occupancy map, detected target IDs/types/global positions, and all four robot poses/orientations/status. All robots must localize in shared map before Stage 2, subject to approved recovery. No preliminary mapping or manual environmental corrections. User consumes outputs, not generates them.
- Stage 2: all four robots available; automatic plan generation from map, target catalog, live state and requirements; Edge performs high-level planning, allocation, commands and monitoring. Local navigation/obstacle avoidance permitted. Normal rescue: one stationary robot within 0.5 m for 10 consecutive seconds. Cooperative: two distinct robots within same 0.7 m radius, stationary for 10 overlapping seconds. Motion/exit resets hold. Physical stationarity tolerance TBD. Goal success alone is not rescue completion. Robot reuse and automatic reassignment permitted. No manual goals, task assignments or mission edits during official execution.
- Stage 3: retain Stage 2 records/map/final poses; consume structured requirements automatically produced by teammate's local Edge LLM. Support new/updated tasks, explicit robot constraints, extra participants and virtual targets at absolute/relative positions. Preserve previous completion credit, even when adding another task at the same target. No external inference or hardcoded English responses. Organizer specifies modified completion criteria where applicable.
- Stage termination: stop in place, freeze data, preserve live state for next stage; no return to start. Configurable deadlines: overview lists 6/8/8 minutes but summary tables have inconsistencies; verify official timing and test conservative 6-minute budgets until confirmed. Do not hardcode a disputed duration.
- Exports: Stage 1 map.pgm/yaml, targets.csv, robots.csv (coordinate with teammate); Stage 2 task_allocation.csv, rescue_results.csv, robots.csv; Stage 3 instructions.json, llm_outputs.json (LLM teammate), task_updates.json, rescue_results.csv, robots.csv. Stage-relative seconds, global meters/radians, all four robots, no manual edits. Detailed schemas provisional. Trace task/goal/instruction IDs.

## 5. Physical deployment baseline (December 8 guide)

| Robot | ROS_DOMAIN_ID | Edge loopback command port |
|---|---:|---:|
| Grumpy | 5 | 8767 |
| Bashful | 0 | 8777 |
| Dopey | 3 | 8787 |
| Happy | 2 | 8797 |

- Uplink: robot-local bridge sends selected `/odom` fields using HTTP POST to Edge port 8765, path `/odom`. Organizer operates shared receiver. Configured 10 Hz is not guaranteed. Do not bind a competing receiver or assume a data retrieval API. Prior read-only inspection suggested counters/logging only; verify authorized source before relying on this.
- Downlink: newline-delimited JSON through organizer-managed SSH reverse tunnels, Edge loopback ports above forwarded to each robot's `127.0.0.1:8768`. Documented commands `{"command":"PING"}` and `{"command":"STOP"}`, newline terminated. PING expects correct identity, OK/PONG; STOP publishes zero Twist (not physical emergency stop). Exact identity casing/schema must be verified. No high-level GOAL/CANCEL/feedback protocol established. Do not invent commands or send our edge_wire messages to public servers.
- ROS 2 Cyclone DDS remains local to each robot. Edge does not need ROS for documented transport. Robot IPs dynamic; preserve organizer domains, identities, ports, keys and shared Pixi. No duplicate tunnels or historical SSH `-L 8000` workaround. Domain isolation is not authentication.
- Hardware launcher supplies Phidgets, RealSense, LiDAR, odometry, static TF and velocity adapter. Physical `/lidar/scan`, `/odom`, `/realsense/color/image_raw`; verify frame IDs, QoS, timestamps and actual motion command ownership. `use_sim_time=false` on hardware; no simulated sensors or duplicate odometry.
- Public baseline `/cmd_vel` publisher robot_command_server; `/phidgets/motor/duty_cycles` publisher velocity_adapter. Need approved arbitration/ownership before Nav2 or team motion publishers; zero STOP alone cannot guarantee cancellation of active local controller.
- Approved `deploy_student.sh` demonstrated one read-only ordinary ament_python package using existing Pixi Python, isolated `student_ws`, setup.py install, no pip/colcon. Fresh `env.sh` shell; validate actual team dependencies, launch/resources and navigation packages separately. Source outside student_ws. Archive outputs before approved cleanup, verify graph/process ownership/public services and standstill. No organizer root credentials on robots.
- Known issues: Happy temporary per-shell `CONDA_OVERRIDE_CUDA=12.4` only if needed (not other robots); stale tunnels; residual command servers after TERM; intermittent Happy/Grumpy connectivity; uncalibrated open-loop motor mapping; no validated sustained nonzero motion, full Nav2 deployment or long-term recovery. Organizer handles public infrastructure defects; team must detect and stop safely. No broad kills.
- Actual Edge previously observed Ubuntu 26.04.1, Python 3.14.4, NVIDIA L4, no ROS/Pixi in PATH. Local tested CPython 3.12.16, NumPy 2.5.4, PyYAML 6.0.3. Reconfirm runtime and use isolated approved team environment; never change shared system packages. No passwords, keys or tokens in code/config/logs.

## 6. Target architecture and interfaces

Keep the ROS-independent `EdgeCoordinator` and the adapter boundary. The executable profile types are `simulation_tcp` and `simulation_http_tcp`. They select one to four enabled simulation robots on unreserved loopback ports. Section 5 records the organizer's physical assignments. A physical fleet profile requires the approved telemetry and navigation interfaces and confirmation of the wire identities and their case.

Required robot observation contract: identity, session/sequence, source and receive time, global map pose x/y/yaw, map/frame revision, localization validity/covariance and freshness, measured linear/angular velocity, availability/readiness, goal ID and navigation status/result. Local `/odom` is NOT a global pose. Required command semantics: high-level map goal, acknowledgement, correlated feedback/result, cancel, stop, lease/heartbeat and explicit authorization; safe peer state exchange. These are desired semantic interfaces, NOT documented organizer wire commands.

**Transport decision gate** Confirm the approved way to read telemetry and send high-level goals to local navigation. Use documented PING/STOP only where authorized. Keep public services and the existing simulation TCP mode. An approved teammate interface may use ROS 2 on Edge if it needs it. The standalone coordinator can stay behind its current adapter boundary.

Teammate contracts: Stage 1 map metadata/image, global frame/revision, target catalog (ID, marker ID, x/y, type, participant count), retained poses with timestamps/validity. LLM structured task requirements with unique instruction/task IDs, operation, existing/virtual target, global coordinates or agreed relative representation, participant count, robot constraints, dependencies. Define versioning, errors, atomic updates, and preserve completed tasks. Structured fixtures allowed only in development; official inputs must be automatic.

## 7. Prioritized implementation roadmap

### M6A — Configurable fleet and basic communication (first code milestone)

Implemented and regression-tested locally. Configurable one-to-four robot simulation profiles, mock transport fault tests and local PING/STOP emulation are available. Four live bridges also passed the shared-domain Gazebo rescue fixture described in section 3.

### M6B — Independent ROS domains in simulation

The opt-in `fleet_profile` launch uses one Gazebo server and partition, with a copy of the map and clock in each robot domain. Each robot retains its own Nav2, AMCL, Gazebo bridges, motion locks, operator services and Edge TCP session. The first enabled robot hosts the verifier and mission progress publisher. The simulation monitor gives each robot's existing `PoseMonitor` a local ROS context for its scan, TF and AMCL. The verifier combines those observations into one timestamped snapshot. The baseline relays `/rescue/verification` and `/rescue/progress`. With traffic enabled, the monitor also routes traffic inputs, grants and status across its local contexts. Each `PeerNode` consumes fleet data and publishes obstacles and safety locks for its robot in that robot's domain. The Edge process and its protocol remain ROS-independent. Optional RViz shows the first enabled robot's domain and the fleet traffic overlay.

| Headless Gazebo test | Result | Measured stationary hold |
| --- | --- | --- |
| Robot 2 in domain 89 | S1 completed in 14.459 simulation seconds | S1 10.036 s |
| Robots 3/4 in domains 90/91 | C1 completed in 14.387 simulation seconds | C1 10.029 s |
| Four robots in domains 88–91 | Both rescues completed in 14.546 simulation seconds | S1 10.029 s, C1 10.007 s |
| Four-domain repeat | Both rescues completed in 14.148 simulation seconds | S1 10.006 s, C1 10.006 s |
| Verifier/relay stopped during two active C1 goals | Both goals canceled, both bridges disarmed and motion-locked, measured odometry settled to zero | No rescue completed |

All four bridges used the same map revision. The four-domain probe checked all 12 directed robot-domain pairs. Each graph exposed its own navigation actions and motion and arming endpoints, and the graph contained no other robot's namespaced topics, services or actions. Robot 2 traveled 1.314 m for S1 on the first four-domain run. Robots 3 and 4 traveled 0.823 m and 0.777 m for C1. Robot 1 stayed available. Both relay-loss runs ended with the two active goals canceled and stationary, locked robots. All cases ran sequentially. A host process check found no live processes in the 12 acceptance launch and coordinator sessions and no remaining Gazebo server. The local test harness and evidence are under `/tmp/edgeai-domains.9m7m9s`. The demo files in the workspace reproduce the configuration independently of that temporary directory.

The monitor remains a shared dependency for verification. A relay outage makes the fleet stop and requires a fresh session and operator authorization. The existing peer-obstacle, collision, stationarity and localization checks remain in use. The Gazebo tests use the opt-in prepared arena fixture. Physical communications, safety validation and competition workflows remain open.

### Polished traffic integration in simulation

- Launch `mission_mode:=edge_bridge enable_traffic:=true` for the standalone Edge flow. Edge dispatches the same goal/cancel/stop operations. In each robot's Nav2 stack, `ReservedNavigation` publishes the planned route and waits for a permit matching that route ID. A traffic wait halts `FollowPath` and keeps the original navigation action active.
- The shared-domain launch uses one traffic process. With separate domains, the simulation monitor collects paths, costmaps and odometry in each robot's local context and runs one arbiter over the fleet. Only that robot's context publishes its permission, traffic lock and standstill. Robot action, velocity and operator service endpoints stay local.
- Simulation wire v3 carries fleet-wide movement intent and a traffic-wait flag correlated to the current navigation action. A fresh wait pauses the leg timer. The mission deadline and the verified continuous rescue holds continue independently. The bridge disarms and cancels its action if the arbiter status expires. Traffic-enabled development runs leave direct BackUp departures off.
- `mission_mode:=fleet` runs the polished standard S1 → C1 demo directly through ROS. It defaults to the close-start four-robot fixture and enables traffic. `edge_bridge` assigns mission execution to the standalone Edge client.

Initial validation covered the C++ reservation gate and seven Gazebo cases, including controlled shutdown.

| Standalone Edge test with traffic | Elapsed simulation time | Measured continuous holds |
|---|---:|---|
| Spaced starts, shared domain | 14.853 s | S1 10.016 s, C1 10.005 s |
| Spaced starts, four domains | 15.197 s | S1 10.041 s, C1 10.031 s |
| Close start row, shared domain | 45.996 s | S1 10.008 s, C1 10.018 s |
| Close start row, four domains | 44.867 s | S1 10.032 s, C1 10.038 s |

Both close-start runs showed non-lead robots yielding and resuming the same routes. The Edge link reported the waits while the corresponding goals were active. The four-domain tests checked all directed robot pairs for namespace isolation. In both fault tests, suspending the arbiter during motion triggered the stale-traffic stop, canceled active goals, and left all four robots locked with measured odometry below the stationary limits.

The ROS-only `fleet` launch completed S1 followed by C1 in 49.461 simulation seconds. Its ROS verifier recorded continuous in-radius holds of 10.039 s for S1 and 10.007 s for C1. The standalone Edge rows above use the separate verifier with measured velocity inputs.

Before a traffic priority swap, the arbiter checks the robots' remaining routes beyond their immediate reservations. A trailing robot waits when both routes follow the same directed stretch through a bend. Crossing and body-blocking handoffs require measured standstill and costmap clearance.

After the priority fix, both close-start Gazebo reruns completed S1 and C1 with measured stationary holds. The cleanup retained the original 194 regressions and reproduced the same Nav2 parameters and arbitration decisions across 928 replay ticks. Both post-cleanup Gazebo missions completed S1 and C1. The isolated run left one Gazebo process that required a separate shutdown signal.

### M6C — Physical transport compatibility (investigate in parallel from day one)

Resolve authorized access to Edge ports, full command protocol, receiver data access, global pose/goal feedback source, permission for team-owned endpoint/agent, Nav2 availability, command arbitration and robot deployment method. Compare organizer and current adapters field by field. Implement only confirmed interfaces. Physical adapter must preserve stale-data checks, goal IDs, cancellation, local lease and explicit rearm. Prepare isolated Edge runtime and team package manifest, not a new ROS installation. This is a gate for real motion, not a reason to block local M6A/B.

Get the approved read interface for timestamped global pose and health first. The existing `/odom` uplink describes robot-local odometry. Confirm who supplies shared-map localization and map revision. Get the authorized method for map-frame goals, goal IDs, feedback and cancellation, and confirm the single owner of motion commands and the local watchdog. Documented PING/STOP covers identity and stop. Keep follow-up work local until the organizer and user authorize physical integration.

Local M6C adds the opt-in `simulation_http_tcp` profile. The Gazebo bridge POSTs team telemetry and Nav2 feedback to the standalone Edge process. Each robot retains its team newline-delimited command connection. The TCP-only reference still carries both directions, and both modes use bounded worker I/O. Only a fresh state accepted by Edge can advance the existing command lease. A local organizer fixture separately exercises `POST /odom`, `PING`, and `STOP` with synthetic schemas. See the [M6C handover and commands](docs/edge_physical_transport.md) for results, performance data, and the remaining physical interface decisions.

After merging M6C with traffic integration, four-domain Gazebo runs completed both rescue holds with TCP in the close-start fixture and split HTTP/TCP in the spaced-start fixture. The close-start split run completed S1 and reported goal-specific traffic waits. It was stopped during C1 after repeated Nav2 collision warnings left robot 1 stationary.

For traffic on hardware, confirm how the approved endpoint will exchange robot paths and return expiring grants to each local Nav2 stack. Confirm an approved build and install path for the compiled `edgeai_traffic_bt` library and its ROS dependencies. The demonstrated Python-package deployment alone leaves that packaging question open.

### M7A — Supervised physical acceptance

With explicit user/organizer permission and assigned robots only: Edge runtime/import smoke test; one identity/PING and fresh telemetry; shared pose validation; approved STOP with standstill; short supervised navigation goal; feedback/cancel and local loss-of-link stop; repeat two then four. Verify physical stop method and control ownership before nonzero motion. Check sustained reliability and cleanup/public baseline. Separate read-only checks from motion approval. Never claim that a listening socket establishes readiness.

### M7B — Generalized competition execution

Generate Stage 2 tasks automatically from supplied target catalog; generate accessible rescue slots and cooperative geometry with footprint/clearance/reachability, no fixed S1/C1 staging. Keep known disconnected rejection and bounded retries. Review broad optional BackUp departure policy; only use safe, justified recovery. Test changed maps, starts, names, targets, mixed tasks and parallel execution. Accept structured dynamic updates from teammate, explicit robot/participant constraints and virtual targets, atomic validation and safe cancellation/replanning; keep completed history. Do not develop LLM or mapping algorithms.

### M7C — Competition operations and full integration

Configurable start/deadline/stop/freeze, retain state across stages, export required records automatically, trace LLM outputs from teammate. Document operator preflight/start/stop/recovery/handover. Run repeated full competition-like missions with teammates, report completion, times, failures and physical evidence. Prioritize reliable baseline over optimizing score prematurely.

## 8. Original read-only assessment checklist

1. Inspect `git status --short --branch`, `git log -1 --oneline`, and relevant source/config/tests; identify exact file/function/line references for robot caps, identity assumptions, endpoints, shared domain/clock/TF/peer behavior, hardcoded map/target/slot/staging, and transport-specific dependencies.
2. Establish what existing scheduler/executor/adapter can already handle. Separate fixtures from production logic. Check original FSM and ROS LLM path preservation.
3. Propose smallest M6A diff and fleet schema, test plan for one through four connections, and local documented-protocol emulator scope. State missing organizer interface details explicitly.
4. Design M6B shared-world/separate-domain launch topology, map/clock/bridge wiring and peer-safety exchange. Identify resource/visualization constraints.
5. Produce physical protocol gap table and exact questions for organizer/navigation teammates. Do not guess server commands or access remote systems.
6. Return prioritized file changes, acceptance criteria, risks, regression tests and dependencies. Stop for explicit user approval before editing. No implementation or simulation in this first assessment.

## 9. Acceptance matrix

| Test | Minimum passing evidence |
|---|---|
| Existing regression | 194 passed after the traffic cleanup. The replay matched the pre-cleanup decisions, ranks, and reservations |
| Fleet config | 1/2/3/4 arbitrary IDs; duplicates and invalid endpoint/domain profiles rejected before dispatch |
| Four connections | All independently identified, fresh observations, no cross-routing; wrong identity fails closed |
| Domain isolation | Passed locally with four ROS graphs, all 12 directed cross-robot pairs checked, and only the intended robot's control endpoints visible in each graph |
| Map/clock | Same global map revision, clock consistency, valid transforms; stale/future/replay rejected |
| Safety | Loss of one connection, stale localization/peer data, cancel/STOP, no automatic rearm or unintended motion; preserve current policy and thresholds |
| Rescue | One normal; two cooperative with overlapping 10s; four parallel feasible tasks; report measured distance/velocity/hold and elapsed time |
| Generalization | Changed IDs/maps/targets/starts without Python source edits; disconnected target no dispatch; impossible cooperative task handled |
| Physical transport | Authorized identity + telemetry + high-level goal/feedback/cancel/STOP verified on actual hardware; distinguish organizer baseline from team acceptance |
| Physical deployment | Team runtime/package works, ownership/QoS/TF verified, no duplicate publishers/services, supervised standstill and clean release |
| Competition operations | Frozen stage-relative exports, all robot IDs, completed history retained, deadline safe stop in place |

## 10. Reproduction commands (local only; verify paths first)

```bash
cd ~/edgeai_robot_ws
git status --short --branch
git log -1 --oneline
source ./setup_workspace.bash
PYTHONDONTWRITEBYTECODE=1 OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 \
PYTHONPATH="$PWD/src/edgeai_rescue:$PWD/src/edgeai_aruco${PYTHONPATH:+:$PYTHONPATH}" \
python -m pytest -q -p no:cacheprovider \
  src/edgeai_rescue/test src/edgeai_aruco/test src/edgeai_robot_description/test --tb=short

PYTHONPATH=src/edgeai_rescue:src/edgeai_aruco PYTHONDONTWRITEBYTECODE=1 OPENBLAS_NUM_THREADS=1 \
.pixi/envs/default/bin/python -B -m edgeai_rescue.edge_demo
```

Use the [four-robot Gazebo demo](src/edgeai_rescue/README.md#four-robot-gazebo-demo) for the verified shared-domain launch, coordinator and arming commands. For the historical two-robot run, set `ROS_DOMAIN_ID=86` and run `./start_part2.sh mission_mode:=edge_bridge num_robots:=2 enable_rviz:=true 'gz_args:=-r -s'`.

Use the [independent-domain Gazebo demo](src/edgeai_rescue/README.md#four-robots-in-independent-ros-domains) for the M6B build, launch, coordinator and per-domain arming commands.

Use the [traffic reservation commands](src/edgeai_rescue/README.md#traffic-reservations-in-gazebo) to run the close-start fixture with loopback development endpoints.

Terminal 2 standalone client (no ROS sourcing required):

```bash
cd ~/edgeai_robot_ws
PYTHONPATH=src/edgeai_rescue PYTHONDONTWRITEBYTECODE=1 OPENBLAS_NUM_THREADS=1 \
.pixi/envs/default/bin/python -B -m edgeai_rescue.edge_client \
 --map-yaml src/edgeai_rescue/maps/rescue_reference.yaml \
 --mission-config src/edgeai_rescue/config/mission.yaml \
 --arena-share src/edgeai_robot_description \
 --footprint-file src/edgeai_rescue/config/edge_footprint.yaml \
 --endpoint robot1=127.0.0.1:18868 --endpoint robot2=127.0.0.1:18869 \
 --plan src/edgeai_rescue/config/edge_fleet_demo.yaml
```

Terminal 3 source same ROS environment/domain as terminal 1; authorize `/robot1/rescue/start` and `/robot2/rescue/start` individually via `ros2 service call /robot1/rescue/start std_srvs/srv/Trigger '{}'` and equivalent robot2. These commands are simulation-only, never physical instructions. Stop coordinator first then simulation; verify all test-owned children exit. No LLM required.

## 11. Non-negotiable working constraints

- Native WSL only for local development. No edits to Windows copy, unrelated files or shared services.
- No Git commit/push/fetch/pull/merge/switch/reset/restore/clean/delete without explicit approval. Preserve local checkpoint and untracked files. Do not use blanket staging or destructive commands.
- No dependency installation, Pixi config/lock changes or system config changes without approval. Use existing runtime. No credentials in artifacts.
- No actual Edge or physical robot connections, command transmission, port binding on shared machines, or organizer modifications until specifically authorized. Do not inspect other teams' private files. No broad process kills.
- Do not weaken collision checking, localization covariance, freshness, stationarity, lease or command ownership safeguards to obtain a pass.
- No new LLM or Stage 1 algorithm development. No unnecessary rewrite. Ask for approval at milestone boundaries; report actual results, failed tests, limitations, changed files, commands and cleanup evidence. Never claim completion from mocks alone.

## 12. Reporting template for each milestone

- Scope and baseline commit (actual hash/status).
- Findings with file/function references and evidence.
- Changes made (after approval), design choices and alternatives.
- Commands run and exact results; simulated vs physical explicitly labeled.
- Safety and regression checks, cleanup verification.
- Remaining blockers, dependencies and next smallest action.

**Next milestone is M6C.** Confirm the organizer-approved interfaces for global telemetry, navigation and expiring grants, then verify the approved packaging and velocity ownership on the actual Edge and robots. The path to competition acceptance also needs automatic Stage 1 input handoff and Stage 2 task generation, live structured Stage 3 updates from the teammate's LLM, and deadline, state-retention and export checks in supervised four-robot runs. Actual Edge and robot access remain subject to explicit approval.
