# Robot communication and hardware readiness

The [Part 2 hardware runbook](../edge_node/PART2.md) covers the team SSH
transport, robot-local Nav2 and Edge reservations. The organizer interface
and Gazebo profiles below are separate. The team path uses a private Unix
socket on Edge and no additional network listeners. Live command ownership,
network timing and physical stop tests remain on-site checks.

## Interface decision

The December 8 **Robot Deployment Guide**, sections 2–5, 7, and 9–10, describes the organizer-operated odometry receiver, robot command server, and approved read-only student package test. The **Final Competition Rulebook**, Stage 1 and Stage 2, requires robot poses in the shared map and Edge-side planning, assignment, commands, and monitoring. The workspace has a verified Gazebo transport. The local review establishes the following boundary between those systems.

| Interface | Documented or verified locally | Decision or evidence still needed |
| --- | --- | --- |
| Identity and framing | The guide specifies one newline-delimited JSON request with `command: PING`, and an expected OK/PONG from the correct robot. The local diagnostics use a synthetic reply schema. | Canonical robot ID and case, exact reply/error fields, and session/framing rules. Treat a mismatch as unavailable. |
| Telemetry access | The robot bridge POSTs selected odometry fields to the shared Edge receiver. The guide verifies receive counters and says the receiver does not republish ROS odometry. | Approved read-only API, stream, file contract, or teammate interface. Request a redacted sample and rules for disconnect, staleness and replay. |
| Shared-map state | The current coordinator validates pose, frame, timestamps, localization uncertainty and availability. Robot-local odometry supplies a separate measurement. | Approved shared-map pose provider, frame and map revision, clock semantics, localization health, and independent measured velocity with a source timestamp. |
| Goal, feedback and cancellation | In simulation `RobotAdapter` dispatches a map goal and correlates action status with goal ID. The organizer guide documents PING and STOP. | Approved endpoint or team agent with goal acceptance, goal IDs, feedback, terminal result, cancellation and retry semantics. Confirm local Nav2 availability and permission to use it. |
| Stop, arbitration and watchdog | The guide's STOP publishes zero Twist. The documented control baseline has the public command server publishing `/cmd_vel`. The simulation adapter has a local command lease and explicit rearm. | Confirm the owner of the actuator command path, how STOP cancels any active controller, the local watchdog on link loss, and who can rearm. Confirm the on-site physical stop procedure before motion tests. |
| Deployment | The guide validates an isolated student prefix for one read-only odometry subscriber. The local Edge runtime imports and runs independently of ROS. | Approved team package path and dependency policy for the Edge host and robot agent. Obtain the actual runtime versions and verify the team package before any physical motion. |

The December 8 communication launcher starts the organizer's robot bridge, JSON command server and SSH reverse tunnel. Its odometry uplink is HTTP `POST /odom` on Edge port `8765`. Its command path uses the assigned Edge loopback ports for Grumpy (domain 5, port 8767), Bashful (0, 8777), Dopey (3, 8787) and Happy (2, 8797), each forwarded to its robot's `127.0.0.1:8768`. The team simulation profiles use separate development ports. The public services, identities, domain assignments and tunnels are owned by the organizers.

## Implemented simulation transport

| Profile | Telemetry and action status | Edge commands |
| --- | --- | --- |
| `simulation_tcp` | Team newline-delimited JSON on each robot's TCP connection | Same connection |
| `simulation_http_tcp` | Team HTTP `POST /team/robot-state` to the coordinator's loopback receiver | One team newline-delimited JSON connection per robot |

One Edge process coordinates one Gazebo world with separate ROS domains. The robot bridge supplies verified shared-map observations, measured odometry, and Nav2 status with goal-specific traffic waits to both modes. TCP progress carries the fleet's movement intent in both modes. The split mode binds its HTTP state to the robot ID, map revision and fresh session established over the TCP command connection. The packet carries an increasing state sequence and the local monotonic production time. The Edge rejects stale, future, replayed and mismatched packets. The existing common verifier timestamp still aligns fleet snapshots and governs the measured rescue holds.

The TCP `progress.seen` field acknowledges the newest telemetry sequence validated and consumed by Edge. It reuses the existing one-second robot-side motion lease. The HTTP `204` only confirms receipt into the HTTP mailbox. Bare TCP traffic or a `204` cannot keep a robot moving after the observations have stopped. The bridge already has the production time for each recent sequence, so processing the acknowledgment requires no HTTP round trip in the ROS tick. Both application loops exchange data through bounded mailboxes. HTTP connects, POSTs and receives on independent workers with 250 ms socket timeouts. One latest unsent sample per publisher avoids a backlog during a short stall. Increasing sequences may skip superseded samples. The next valid sample can renew the lease before it expires. Sustained loss triggers the existing cancel and lock path. A fresh TCP session starts disarmed and must obtain current telemetry and operator authorization again.

The TCP worker replaces queued state and progress snapshots with their latest values while keeping sequence numbers contiguous and control messages in order. It drains incoming frames in bounded batches. A delayed progress message cannot renew the bridge lease or authorize motion.

The optional organizer fixture accepts local `POST /odom` from simulated robot-local odometry and provides per-robot `PING` and `STOP` endpoints. The request names and path come from the guide. The fixture's JSON fields, response status codes and zero-Twist record are synthetic. Its `STOP` records a zero Twist. Actual simulated Nav2 cancellation and motion locking use the separate team command path. The fixture provides no mission-state reader and does not renew the motion lease.

## Run either simulator transport

From the workspace root, use the existing WSL runtime. Rebuild the rescue package and the optional Nav2 traffic plugin in the local overlay.

```bash
source ./setup_workspace.bash
colcon build --symlink-install --packages-select edgeai_traffic_bt edgeai_rescue
```

In both the launch and Edge terminals set `FLEET=edge_fleet_http_sim.yaml` for the split mode, or `FLEET=edge_fleet_isolated.yaml` for the TCP reference. Stop the previous run before switching because the profiles share command ports.

**Terminal 1 — Gazebo**

```bash
PKG=src/edgeai_rescue
FLEET=edge_fleet_http_sim.yaml
export LIBGL_ALWAYS_SOFTWARE=1 GALLIUM_DRIVER=llvmpipe LP_NUM_THREADS=2
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1
./start_part2.sh mission_mode:=edge_bridge num_robots:=4 enable_rviz:=false \
  config_file:="$PKG/config/edge_four_demo_mission.yaml" \
  fleet_profile:="$PKG/config/$FLEET" 'gz_args:=-r -s'
```

**Terminal 2 — Edge**

```bash
PKG=src/edgeai_rescue
FLEET=edge_fleet_http_sim.yaml
PYTHONPATH="$PKG" .pixi/envs/default/bin/python -B -m edgeai_rescue.edge_client \
  --map-yaml "$PKG/maps/rescue_reference.yaml" \
  --mission-config "$PKG/config/edge_four_demo_mission.yaml" \
  --arena-share src/edgeai_robot_description --footprint-file "$PKG/config/edge_footprint.yaml" \
  --fleet "$PKG/config/$FLEET" --plan "$PKG/config/edge_four_demo_plan.yaml"
```

**Terminal 3 — Arm after the four `connected` events**

```bash
source ./setup_workspace.bash
for index in 1 2 3 4; do
  ROS_DOMAIN_ID=$((87 + index)) ros2 service call "/robot$index/rescue/start" std_srvs/srv/Trigger '{}'
done
```

Retry a rejected arm call after localization is ready. Stop the launch with `Ctrl+C` after Edge prints its summary. For a smaller fleet, disable entries in a profile copy, match `num_robots` to the enabled roster and select a feasible plan. For one robot, arm through `/rescue/start` in its assigned domain.

To run the close-start traffic fixture with either transport, add `enable_traffic:=true` to the launch command, use `config/traffic_row_mission.yaml` for both mission-config arguments, and pass `config/traffic_row_plan.yaml` to Edge.

To exercise the organizer fixture, start `PYTHONPATH=src/edgeai_rescue .pixi/envs/default/bin/python -B -m edgeai_rescue.organizer_diagnostics emulate robot1 robot2 robot3 robot4` in another terminal. Add `organizer_odom_fixture_port:=PORT` to the Gazebo command using the port printed in the fixture's `/odom` URL. Run the existing `ping` and `stop` diagnostic subcommands against the printed per-robot endpoints. The fixture reports uploaded messages and recorded STOPs on shutdown.

## Local measurements

The original transport comparison used identical robot starts, map, plan, Nav2 configuration and safety settings within each fleet size. Traffic was disabled, and the split runs enabled the organizer odometry fixture. Wall times use the WSL monotonic clock. Telemetry timing ends at Edge ingestion, command timing at bridge receipt, and acknowledgment timing at Edge's receipt of Nav2 `ACTIVE`. Observation age compares the state clock with the verifier stamp in simulation time.

| Run | Telemetry wall ms, p50 / p95 | Command wall ms, median | Nav2 acknowledgment wall ms, median | Observation age sim ms, p50 / p95 | Mission sim s |
| --- | ---: | ---: | ---: | ---: | ---: |
| Two robots, TCP | 15.75 / 25.43 | 33.09 | 143.78 | 45.5 / 66.0 | 14.397 |
| Two robots, split | 14.54 / 24.14 | 27.85 | 93.37 | 35.0 / 62.0 | 15.292 |
| Four robots, TCP | 16.46 / 26.80 | 27.26 | 128.74 | 20.0 / 34.0 | 14.721 |
| Four robots, split | 15.74 / 26.58 | 29.59 | 85.62 | 22.0 / 37.0 | 14.752 |

The trials produced 964–4,227 telemetry observations and only two or three navigation goals per run. All four trials completed with zero unexpected watchdog stops. The command and acknowledgment medians describe these runs. They are too few to establish an improvement. The four-robot split run completed S1 and C1 with measured holds of 10.013 s and 10.015 s. All four bridges used one map revision, and the graph probe checked all 12 directed cross-domain pairs. The organizer fixture counted 905–907 local odometry POSTs per robot in that run.

## Acceptance and regression tests

| Split Gazebo test | Result |
| --- | --- |
| One robot | S1 completed in 14.107 simulation seconds with a 10.057-second stationary hold |
| Two robots | Cooperative C1 completed in 15.292 simulation seconds with a 10.046-second overlapping stationary hold |
| Three robots | S1 and C1 completed in 14.210 simulation seconds with holds of 10.000 s and 10.030 s |
| Four robots | S1 and C1 completed in 14.752 simulation seconds. Three robots moved and the fourth remained available |
| HTTP-only interruption during active goals | Edge reported a telemetry timeout. Both bridges canceled their active Nav2 goals, motion-locked, and recorded stationary odometry. Fresh sessions stayed disarmed with zero new dispatches |
| TCP-only interruption during active goals | Edge identified the disconnected robot. Both bridges canceled their active Nav2 goals, motion-locked, and recorded stationary odometry. Fresh sessions stayed disarmed with zero new dispatches |

The recorded Gazebo tests ran sequentially. The launch, coordinator and fresh-session cleanup records show zero live processes after each case. The local evidence and temporary harness are under `/tmp/edgeai-m6c.jpPReB`, including `accept.py`, `fault.py`, `probe.py` and `metrics.py`. The commands below reproduce the recorded cases while that directory exists. The launch commands above use workspace files and are independent of it.

```bash
source ./setup_workspace.bash
export LIBGL_ALWAYS_SOFTWARE=1 GALLIUM_DRIVER=llvmpipe LP_NUM_THREADS=2
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 PYTHONDONTWRITEBYTECODE=1
test_dir=/tmp/edgeai-m6c.jpPReB
python -B "$test_dir/accept.py" two tcp_two tcp
python -B "$test_dir/accept.py" two split_two split
python -B "$test_dir/accept.py" four tcp_four tcp
python -B "$test_dir/accept.py" four split_four split
python -B "$test_dir/fault.py" http fault_http
python -B "$test_dir/fault.py" tcp fault_tcp
python -B "$test_dir/accept.py" one split_one split
python -B "$test_dir/accept.py" three split_three split
python3 "$test_dir/metrics.py"
```

Use new run labels when repeating the temporary harness to preserve the original evidence. The full pre-change regression passed 194 tests in 64.25 seconds. The final regression passed 214 tests in 93.47 seconds. The test-specific shortened clock watchdog is confined to the clock-stall case so the HTTP-loss tests exercise the normal telemetry deadline.

```bash
source ./setup_workspace.bash
PYTHONDONTWRITEBYTECODE=1 OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 \
PYTHONPATH="$PWD/src/edgeai_rescue:$PWD/src/edgeai_aruco${PYTHONPATH:+:$PYTHONPATH}" \
python -m pytest -q -p no:cacheprovider src/edgeai_rescue/test src/edgeai_aruco/test \
  src/edgeai_robot_description/test --tb=short
```

## Files changed

| File | Change |
| --- | --- |
| `src/edgeai_rescue/edgeai_rescue/http_telemetry.py` | New bounded team HTTP publisher and session-aware receiver |
| `src/edgeai_rescue/edgeai_rescue/edge_wire.py` | Background workers for the existing JSON connection and listener |
| `src/edgeai_rescue/edgeai_rescue/edge_client.py` | Route TCP or HTTP state through one validator and record wall-clock telemetry and command events |
| `src/edgeai_rescue/edgeai_rescue/gazebo_bridge.py` | Optional team HTTP state output and separate fixture odometry output, with the current lease and motion gates |
| `src/edgeai_rescue/edgeai_rescue/gazebo_edge.py` | Journal telemetry timing without printing every sample |
| `src/edgeai_rescue/edgeai_rescue/edge_fleet.py` | Split profile and loopback endpoint validation |
| `src/edgeai_rescue/config/edge_fleet_http_sim.yaml` | New four-domain development profile |
| `src/edgeai_rescue/launch/rescue_part2.launch.py` | Pass transport and optional fixture ports to the existing robot bridges |
| `src/edgeai_rescue/test/test_http_telemetry.py` | New HTTP framing, identity, map, freshness, replay and session tests |
| `src/edgeai_rescue/test/test_edge_fleet.py`, `test_edge_network.py`, `test_gazebo_edge.py` | Exercise both transports and their failure and launch behavior |
| `EDGE_COMPETITION_HANDOVER.md`, `docs/edge_physical_transport.md`, `docs/edge_runtime.files` | Architecture, launch procedures, evidence and bundle manifest |

## Questions for the organizer and navigation team

> We have a ROS-independent Edge coordinator running with four separate ROS domains in Gazebo. We’re preparing the physical transport and would like to use the approved receiver and command path.
>
> 1. What supported read-only interface gives the Edge application fresh per-robot telemetry? Could you share a redacted sample, including the canonical robot ID, timestamp format, units and status fields?
> 2. Which component provides each robot’s pose and localization health in the shared map? How are frame, map revision and clock synchronization communicated? Is timestamped measured velocity available alongside the pose?
> 3. What approved interface supports map-frame goals, acceptance, goal IDs, feedback, terminal results and cancellation? If a team bridge is required, where may it run and which robot-local navigation interface should it use?
> 4. Who owns the path to `/cmd_vel` when local navigation is active? What cancels motion on STOP or disconnect, how is rearm authorized, and what are the approved deployment path and supervised test procedure?

Sanitized request/reply examples for PING and STOP, together with a sample navigation exchange if available, are enough to begin contract tests. Receiver access and robot access can be reviewed separately.

## Standalone Edge bundle

The [source manifest](edge_runtime.files) lists the standalone Python modules and development fixtures. It preserves the source layout expected by the existing commands. The runtime dependencies are Python, NumPy and PyYAML. The local reference versions are **Python 3.12.16, NumPy 2.5.4 and PyYAML 6.0.3**. Verify the approved Edge interpreter and library versions independently. The source bundle contains no interpreter or native library binaries.

Build and exercise an archive locally from the workspace root using the existing Pixi Python.

```bash
workspace=$PWD
stage=$(mktemp -d /tmp/edgeai-runtime.XXXXXX)
tar -czf "$stage/edge-runtime.tar.gz" -T docs/edge_runtime.files
mkdir "$stage/unpacked"
tar -xzf "$stage/edge-runtime.tar.gz" -C "$stage/unpacked"
cd "$stage/unpacked"
PYTHONPATH=src/edgeai_rescue OPENBLAS_NUM_THREADS=1 \
  "$workspace/.pixi/envs/default/bin/python" -B -m edgeai_rescue.edge_demo
PYTHONPATH=src/edgeai_rescue \
  "$workspace/.pixi/envs/default/bin/python" -B -m edgeai_rescue.edge_client --help
```

The mock run uses the bundled Gazebo map and target fixtures and performs synthetic motion. The extracted 27-file bundle passed an isolated run with automatic site imports disabled, access limited to the bundle and the two runtime dependencies, and ROS imports blocked. The Edge client and split profile loaded successfully. The mock mission completed S1 and C1 in **20.600 mock seconds**. A standalone client must receive `--arena-share` explicitly to avoid ROS package lookup. For competition execution, the arena profile, target catalog, map/image pair, robot footprint, plan and connection configuration must come from the approved team interfaces.

The focused local regression passed **63 tests** in 41.09 seconds. The command uses only local transport fixtures.

```bash
source ./setup_workspace.bash
PYTHONDONTWRITEBYTECODE=1 OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 \
PYTHONPATH="$PWD/src/edgeai_rescue:$PWD/src/edgeai_aruco${PYTHONPATH:+:$PYTHONPATH}" \
python -m pytest -q -p no:cacheprovider src/edgeai_rescue/test/test_organizer_diagnostics.py \
  src/edgeai_rescue/test/test_edge_coordinator.py src/edgeai_rescue/test/test_edge_network.py \
  src/edgeai_rescue/test/test_edge_fleet.py --tb=short
```

## Gate for supervised physical acceptance

Start supervised hardware testing after the interface owners confirm the contracts and allocate the robots. Verify the approved runtime, robot identity and fresh shared-map telemetry while stationary. Confirm command ownership and demonstrate the approved stop procedure before sending a supervised navigation goal. Check goal correlation, cancellation, watchdog stop and rearming with one robot before expanding to two and four.
