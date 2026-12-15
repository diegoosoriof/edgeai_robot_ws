# KTH EdgeAI Robot Workspace

ROS 2 workspace for the KTH EdgeAI Robotics Challenge. Part 1 explores,
maps and detects ArUco targets. On Edge, [`edge_node/`](edge_node/README.md)
combines the four robot poses and plans single and cooperative rescues from
the Part 1 export. The [Part 2 hardware path](edge_node/PART2.md) sends
goals to the robot-local Nav2 stacks and arbitrates route reservations. The Part 2 simulator runs independently on a prepared map.
See the [competition handover](EDGE_COMPETITION_HANDOVER.md) for what is
verified and what remains.

For real-robot testing, use the [final competition lab plan](docs/final_competition_lab.md),
the [printable field sheet](docs/final_competition_field_sheet.pdf) and the
[team test workbook](docs/final_competition_tests.xlsx). The lab plan separates
hardware checks from the simulation-only rescue commands.

The implementation was reviewed against *KTH EdgeAI Robotics Challenge — Midterm
Check, Task Description*, proposed for November 12, 2026. See the
[requirements review](docs/midterm_requirements_review.md) for evidence, checks
and remaining demonstration requirements.

## Install and build

Use Ubuntu 24.04 x86-64 with a graphical desktop for Gazebo/RViz. Pixi supplies
ROS 2 Jazzy, Gazebo Harmonic and the dependencies in `pixi.toml`; do not mix these
commands with a system ROS installation.

```bash
git clone --recurse-submodules --branch edge-four-robot-sim \
  https://github.com/diegoosoriof/edgeai_robot_ws.git
cd edgeai_robot_ws
# Also run this after cloning without --recurse-submodules:
git submodule update --init --recursive
pixi install
pixi run colcon build --symlink-install
```

Run commands below from the workspace root. In each additional Bash terminal:

```bash
source setup_workspace.bash
```

Simulation uses loopback Cyclone DDS and ROS domain `0` unless you set
`ROS_DOMAIN_ID`. Hardware uses the driver's assigned domain and network
settings. Each simulator launch has its own Gazebo partition, but launches
on the same ROS domain still share ROS topics. Stop one before starting another
on the same domain.

If an older Pixi executable cannot read the lockfile but the environment is
already installed, build directly with it:

```bash
export PATH="$PWD/.pixi/envs/default/bin:$PATH"
source .pixi/envs/default/local_setup.bash
colcon build --symlink-install
```

Rebuild after adding files or changing installed resources. Restart affected
nodes after changing Python code or configuration.

## Shared arena and targets

The authoritative arena resources are in `src/edgeai_robot_description/`:

| Resource | Used by |
| --- | --- |
| `worlds/rescue_arena.sdf` | Both midterm launches and the prepared-map generator |
| `models/rescue_target_S1/`, `models/rescue_target_C1/` | Both parts; one copy of each stand |
| `config/rescue_robots.yaml`, `config/stage1_robots.yaml` | Gazebo starts for the legacy and four-robot fixtures |
| `config/rescue_targets.yaml` | Marker IDs/size, detection types and rescue centers/radii/holds |
| `urdf/edgeai_robot_real.urdf.xacro` | Robot geometry and sensors in both parts |
| `config/rescue_simulation_dds.xml` | Loopback DDS for simulation entry scripts |

The arena spans x/y = 0–5 m; +X is east and +Y is north. The start area is
x = 0–1.4 m, y = 0–1.0 m. Robot1 starts at (0.45, 0.45) and robot2 at
(1.00, 0.65), both facing north. Exact starts are team choices permitted by the
brief; both footprints fit without touching walls or one another.

| Target | ArUco ID | Center (m) | Printed face | Rescue condition |
| --- | --- | --- | --- | --- |
| S1 | 1 | (1.0, 4.1) | East, +X, toward the opening around W1 | One robot within 0.5 m for 10 consecutive simulation seconds |
| C1 | 2 | (4.1, 1.0) | North, +Y, toward the upper approach | Both robots simultaneously within 0.7 m for 10 consecutive simulation seconds |

Both markers use `DICT_4X4_50`, a **0.16 m black square**, a white margin and a
center height of **0.35 m**. C1 has one shared rescue circle; the brief does not
specify separate circles for each robot. The marker panel's local +Z is its
printed-face normal. Its 90° roll points south before the world yaw is applied;
S1's include yaw is π/2 (east) and C1's is π (north). These orientations are
identical in both parts. S1's east-facing orientation is the team's requested
choice; the task brief describes S1 facing the lower/open arena.

After changing marker dictionary, size or IDs, regenerate the shared stands:

```bash
ros2 run edgeai_robot_description generate_rescue_targets.py \
  --config src/edgeai_robot_description/config/rescue_targets.yaml \
  --models-dir src/edgeai_robot_description/models
```

Centers and rescue circles in the SDF must agree with the target YAML; regression
tests check that agreement. Regenerate the prepared map after any collision
geometry change, then rebuild and restart. The current reference map is checked
against the shared world.

[Arena reference](docs/arena_layout_reference.png) ·
[Gazebo view](docs/rescue_arena_top_down.png).

## Part 1: explore, map and detect

### Real robots

For the full five-machine launch order, use the [four-robot field guide](docs/four_robot_start.md).
It covers driver checks, the Edge upload, the four-pose freeze and the supervised
Part 2 start.

Confirm the velocity adapter on every robot. Both stages default to
`EDGEAI_CMD_VEL_GAIN=10` for the adapter included here. Only use
`export EDGEAI_CMD_VEL_GAIN=1` with a verified driver accepting standard SI
commands. The separate `navigation.launch.py` is a navigation test without
the competition recorder or Edge upload.

Start the existing robot drivers as described in the organizer's
Robot Deployment Guide.
Part 1 hardware mode never starts Gazebo, keeps RViz off by default for SSH,
uses system time, and doesn't start a second set of drivers or publish guessed
transforms. Rebuild the robot workspace after pulling changes. On Edge, start
[`./edge_node/start.sh`](edge_node/README.md) from the cloned repository.
Then run the single-robot launch on Robot 1 with [automatic upload](docs/part1_edge_setup.md#automatic-upload-from-robot-1).
**Before Dopey starts**, launch the [parked workers](docs/part1_edge_setup.md#start-the-parked-robots-first)
on Grumpy (`./start_parked.sh robot2`), Bashful (`./start_parked.sh robot3`)
and Happy (`./start_parked.sh robot4`). Each retrieves Dopey's verified map
from Edge and returns its own stationary pose to Edge.
The alternative four-robot live relay requires a launch host such as Edge
that can discover all four drivers over ROS 2 DDS.

**Dopey is the explorer (`robot1`, ROS domain `3`).** Both Part 1 scripts
select Dopey's domain automatically with `--hardware`, even if Pixi set
domain 0. The [hardware assignment](src/edgeai_aruco/edgeai_aruco/part1_hardware.py)
keeps the software ID `robot1` in the SSH upload and in `robots.csv`.
Use the driver's RMW and DDS network settings and synchronize the hosts'
clocks. Before launching, read Dopey's live frame names.

```bash
EDGEAI_RUNTIME=hardware source ./setup_part1.bash
ros2 topic echo /odom --once --qos-reliability best_effort
ros2 topic echo /lidar/scan --field header --once --qos-reliability best_effort
ros2 topic echo /realsense/color/camera_info --field header --once --qos-reliability best_effort
ros2 topic echo /realsense/color/image_raw --field header --once --qos-reliability best_effort
ros2 topic info /cmd_vel -v
```

Use the odometry header's `frame_id`, a robot base frame connected to that
odometry frame and to the LiDAR, and the shared RGB image/CameraInfo optical
frame. The base-to-camera transform must be supplied by the existing drivers
or the calibrated robot description. Assign the observed values to
`ODOM_FRAME`, `BASE_FRAME`, and `CAMERA_FRAME` before running:

```bash
./start_part1.sh --hardware odom_frame:="$ODOM_FRAME" base_frame:="$BASE_FRAME" \
  camera_frame:="$CAMERA_FRAME"
```

For automatic upload, append `edge_ssh:=team-edge` to that command, replacing
`team-edge` with the verified SSH alias for the team account. Use Robot 1's
own domain and keep `robot_count:=1` (the hardware default). Natural frontier
completion or `./part1_control.sh --hardware save` triggers the same stop,
freeze and verified upload. Check `edge_upload` in the status summary. A
failed upload can be retried with Save while the launch is running. This
snapshot contains only Robot 1's pose. The Edge watcher combines it with
three fresh parked poses and prepares a plan without starting motion. For
password login see [the SSH wrapper](edge_node/README.md#connect-the-four-robots).
Without an SSH target, Save exports locally.

The default topics are `/lidar/scan`, `/odom`, `/cmd_vel` (unstamped
`geometry_msgs/msg/Twist`), `/realsense/color/image_raw`, and
`/realsense/color/camera_info`. Override them with `scan_topic`, `odom_topic`,
`cmd_vel_topic`, `image_topic`, and `camera_info_topic` if needed. Nav2 sends
velocity through the smoother and collision monitor, not directly from the
explorer. Before Start, ensure the navigation stack has command ownership:
no teleop or Edge command clients should send velocity concurrently. Keep the
organizer's emergency stop available during physical tests.

For the separate live relay mode omit `edge_ssh` and add
`robot_count:=4 hardware_fleet_file:=/absolute/path/fleet.yaml`.
The hardware launch defaults to one robot for bench testing; that output is
not a competition submission. The fleet file lists only the three parked
robots, each with its assigned driver domain and measured frame names, for example:

```yaml
robot2: {domain_id: 5, odom_frame: odom, base_frame: base_link}  # Grumpy
robot3: {domain_id: 0, odom_frame: odom, base_frame: base_link}  # Bashful
robot4: {domain_id: 2, odom_frame: odom, base_frame: base_link}  # Happy
```

Replace the example frames with measured values. Omitting `domain_id` uses
the assignment shown above. Entries can also override
`odom_topic` and `scan_topic`.

#### Run localization on each robot

With the Edge-only workflow, `start_parked.sh` starts localization automatically.
The manual launches below are for the separate live relay or standalone tests.

The explorer measures its own pose through SLAM. On **each of the three parked
robots**, use its own driver domain and measured frame names and run:

```bash
EDGEAI_RUNTIME=hardware source ./setup_workspace.bash
ros2 launch edgeai_aruco part1_localization.launch.py \
  odom_frame:="$ODOM_FRAME" base_frame:="$BASE_FRAME"
```

The launch starts a local scan matcher and AMCL, not navigation or a velocity
publisher. It defaults to `scan_topic:=/lidar/scan` and expects the live shared
occupancy grid on `/part1/shared_map`. Hardware Part 1 relays that map into each
parked domain and copies the robot's pose, scan match, odometry and TF back for
monitoring and export. The relay never sends motion commands. Each localizer
uses only its own scan and TF; it can keep localizing against the last received
map while it is running, even if the relay disconnects. Edge cannot count a
disconnected robot's pose as fresh.

On each robot, check `/part1_localization/amcl_pose` and
`/part1_localization/scan_match` once the explorer has surveyed enough of the
arena. By default the local scan matcher waits for 20 m² of known map.
An ambiguous match stays unlocalized; parked robots must not move just to get
a match during Part 1. Restart the parked localizers for a new Part 1 run so
they don't retain the previous run's map and pose.

For a separate frozen-map localization test, copy the same exported
`map.yaml` and `map.pgm` to each robot, then add
`map_yaml:=/absolute/path/map.yaml` to the launch above. This uses a local map
server and needs neither the relay nor a live explorer. Any robot, including
the former explorer, can use this mode; stop its SLAM or any other publisher
of `map → odom` first. Do not start it alongside the live Part 1 explorer.
The organizer's HTTP odometry feed does not carry the shared map or replace
these ROS interfaces.

In a second shell on the Part 1 launch host, using the same domain and DDS
settings:

```bash
./part1_control.sh --hardware preflight
# On the official Start signal:
./part1_control.sh --hardware start
./part1_control.sh --hardware status
# At stage end, while the drivers and launch are still running:
./part1_control.sh --hardware save
```

Preflight checks for live inputs, TF, matching camera calibration and a Twist
subscriber. If it reports missing input, check driver startup, domain/DDS
discovery and the measured frames. A successful preflight does not certify
physical stopping distances or localization. At stage end, keep all four
robots in place for Stage 2.

#### Monitor the real test with RViz

On a host with a graphical desktop, add `enable_rviz:=true` to the hardware
launch command above. If you launch Part 1 over plain SSH, leave RViz off there
and start it separately on your laptop. Use the explorer's `ROS_DOMAIN_ID`
and DDS settings on the laptop, which must be able to discover Part 1 over DDS:

```bash
EDGEAI_RUNTIME=hardware source ./setup_part1.bash
rviz2 -d src/edgeai_robot_description/rviz/part1_hardware.rviz
```

The view shows the live SLAM map, LiDAR, TF frames and saved markers. Enable
**ArUco Debug Camera** to check detections after Start, or **Explorer RGB** to
check the feed before Start. Before SLAM publishes `map`, you can temporarily
set **Fixed Frame** to the measured odometry frame to check LiDAR and TF.
If you overrode either driver topic, set the corresponding display's **Topic**
when running the viewer separately. Use RViz for monitoring, not for sending
manual goals during an autonomous test.

### Simulation

```bash
./start_part1.sh
```

This starts four robots by default. Robot 1 explores and maps with SLAM Toolbox
and Nav2. The other three stay parked and use scan-to-map initialization for
AMCL once enough of the shared map is known. Gazebo reads the poses in the
spawn file. The parked robots' localizers receive the map and laser scans.
Set `robots_file:=/absolute/path/starts.yaml` to try different starts. SLAM
is initially unconfigured and the explorer is paused. In another terminal:

```bash
./part1_control.sh start
./part1_control.sh status
# Save before stopping the launch:
./part1_control.sh save
```

`start` activates fresh SLAM and Nav2, then starts recording and releases the
explorer. Motion goals come from live frontiers; Nav2 camera sweeps follow reached
frontiers and run once more when no frontiers remain. No saved map, scripted
route or supplied target coordinate is used for exploration or visual pose
estimation. Call Start once per launch. Stop with
Ctrl+C and relaunch for a fresh run; old output directories are never loaded.
The ArUco detector and map-frame marker registry are also gated by Start.

RViz uses **Fixed Frame: `map`**. The map comes from `/map`. Enable
**Robot 1 ArUco Debug** for annotated camera images. **Robot 1 Saved Markers**
shows green panels with black ID labels that remain visible after leaving view.
For a manual display, add **MarkerArray** on
`/robot1/aruco/known_markers_visualization`, with **Reliable / Transient Local**.
The registry transforms each detection to `map` at its image timestamp. The
recorder retains one position per detected marker from the
[Stage 1 catalog](src/edgeai_aruco/config/stage1_targets.yaml).

### Evidence and Edge handoff

Evidence goes to `runs/part1/<UTC timestamp>_<id>/`:

- `detections.jsonl`: every recorded successful target detection, ID, type, image
  timestamp and visually estimated camera-relative position in metres.
- `images/`: annotated detection evidence.
- `timing_summary.json`: run timing, target observations and robot pose status.
- `submission/`: the frozen Stage 1 bundle with `map.pgm`, `map.yaml`,
  `targets.csv` and `robots.csv`. Save stops exploration and waits for measured
  standstill before publishing the bundle. Repeating Save returns the same
  snapshot. Robots without a valid pose have a status and blank pose fields.

With the hardware upload workflow, use `./edge_node/start.sh status` on Edge.
The watcher stores the combined submission and plan in
`~/edgeai-stage1/runs/<run_id>/`. For a separate, already-complete four-robot
recording, validate its unmodified `submission/` directory with

```bash
run_dir=$(cat runs/part1/latest_run.txt)
PYTHONPATH=src/edgeai_rescue python -m edgeai_rescue.stage1_handoff \
  "$run_dir/submission" --require-ready
```

The SLAM map is the shared frame used by the robots and targets. For the
competition submission, include the confirmed transform to the organizer's
frame by setting `organizer_frame` and
`map_to_organizer:='[x, y, yaw]'` at launch. The transform describes the
Stage 1 map origin in the organizer's frame and uses meters and radians.
The prepared-map Part 2 simulator also supports unknown starts for
localization testing. Set `localization.initialization: global` in the
mission YAML passed to `start_part2.sh`.

`runs/part1/latest_run.txt` points to the current run. To relocate output, launch
with `output_root:=/absolute/path` and use the same `PART1_OUTPUT_ROOT` for the
control script. Live evidence is also available on `/part1/target`,
`/part1/summary` and `/robot1/aruco/detections`. Raw visual observations use
the configured optical frame (x right, y down, z forward). Exported target
positions are the marker centers projected onto the map plane.

## Part 2: autonomous rescue

### Edge and the four physical robots

Follow the [Part 2 launch procedure](edge_node/PART2.md) after Edge freezes
the four-robot submission. Stop the Part 1 launches, keep the drivers and
start the Edge console with `./edge_node/start.sh part2 --run-id "$RUN_ID"`.
Each robot runs `./start_part2_robot.sh` through the same team SSH login.
The console waits for the official start, then assigns live Nav2 goals,
coordinates route permissions and verifies rescue holds. Validate command
ownership, stopping and the network on site before enabling motion.

### Midterm simulation

Stop Part 1 before launching the simulator.

```bash
./start_part2.sh elapsed_before_part2:=360.0
```

**Replace 360.0 with the actual elapsed time, including the transition.** The
midterm allows 13 minutes combined, plus 2 minutes of verification; the roughly
6/7 minute split is guidance. Keep a single external stopwatch from the start of
Part 1 through the transition and Part 2. The launch argument supplies the
already-used portion of the 780-second budget; it does not automatically read
Part 1's timing file or measure the switch. Part 2's FSM counts simulation time
from mission initialization. Pauses and startup/transition overhead must also be
accounted for on the external timer. `elapsed_before_part2:=0.0` is for independent
Part 2 testing.

Part 2 starts two robots, a shared prepared `/map`, separate AMCL/Nav2 stacks,
peer obstacle handling, collision monitors, the mission FSM, verifier and RViz.
Robot2 goes to S1 while robot1 goes toward its C1 slot. After S1's verified hold,
robot2 uses Nav2's collision-checked backup and then navigates to C1. Rescue
completion comes from distance/continuous-time checks, independently of Nav2's
success result. Leaving the radius or losing fresh localization resets an
unfinished hold; C1 requires both robots at the same time.

The same URDF supplies geometry in both parts. Part 2 adds a wheel-axle
`drive_frame` in memory for Nav2 control, disables its unused RGB-D stream, and
measures rescue distances from the original `base_footprint` as required.

Useful options:

```bash
# Prepare without releasing the mission:
./start_part2.sh autostart_mission:=false
# Use a different team-prepared, arena-aligned map:
./start_part2.sh map_yaml:=/absolute/path/map.yaml
# Headless (also supported by start_part1.sh):
./start_part2.sh enable_rviz:=false gz_args:='-r -s --headless-rendering'
```

In an activated terminal:

```bash
ros2 service call /rescue/start std_srvs/srv/Trigger '{}'
ros2 topic echo /rescue/state
ros2 topic echo /rescue/verification
ros2 topic echo /rescue/progress
ros2 service call /rescue/stop std_srvs/srv/Trigger '{}'
```

Evidence goes to `runs/part2/run_<UTC timestamp>_<id>/`: `mission_events.jsonl`,
`mission_summary.json`, `verification.jsonl`, `verification_summary.json`, the
resolved mission configuration and map metadata. Verification logs contain robot
poses, target distances, continuous hold durations and completion flags. These
are AMCL/TF estimates; **physical collision status is not recorded by this
verifier**. Observe Gazebo for contact and complete a full run before claiming a
collision-free demonstration.

Part 2's prepared map is generated offline from the shared arena collision
geometry. Its resolution is 0.025 m and origin is (−0.25, −0.25); its `map` frame
matches the arena coordinates. Part 1's SLAM map has its own estimated origin and
orientation, so passing it to Part 2 without alignment is insufficient.

```bash
ros2 run edgeai_rescue generate_reference_map \
  --output src/edgeai_rescue/maps/rescue_reference
pixi run colcon build --symlink-install
```

Mission assignments/goals and tuning:
[Part 2 configuration](src/edgeai_rescue/config/mission.yaml),
[Nav2 configuration](src/edgeai_rescue/config/nav2.yaml),
[package guide](src/edgeai_rescue/README.md).

The standalone Edge demo can run four Gazebo robots in one shared ROS domain
or in four independent domains. See the [local launch and arming commands](src/edgeai_rescue/README.md#four-robots-in-independent-ros-domains)
and the [competition handover](EDGE_COMPETITION_HANDOVER.md) for test results and deployment gaps.

## Verification and limitations

After building and sourcing `setup_workspace.bash`:

```bash
python -m pytest -q src/edgeai_aruco/test src/edgeai_rescue/test \
  src/edgeai_robot_description/test/test_rescue_arena.py
```

These tests check marker patterns/orientations, arena dimensions, safe starts and
rescue slots, prepared-map consistency, start gating, mission transitions and
continuous rescue holds. They do not demonstrate complete autonomous coverage or
collision-free travel. The separate arena sensor smoke test is:

```bash
python src/edgeai_robot_description/test/verify_rescue_arena.py \
  --output-dir /tmp/edgeai_arena_check
```

That test moves/teleports only its own test robots to check sensors and marker
visibility. It is not a scored autonomous run. There is currently no automated
full Part 2 Gazebo mission test in this repository.

Part 1 wheel odometry may drift during collisions or slip; stop/reset a blocked
run. Detecting both targets depends on autonomous coverage and camera approach
angles. Before the demonstration, confirm both targets are observed, save the
map, inspect both continuous holds and check Gazebo for collisions. See the
[requirements review](docs/midterm_requirements_review.md) for the full assessment.

## Other development modes

`./start_sim.sh` launches the older single-robot `empty.sdf` sensor sandbox;
`enable_aruco:=true` enables its 0.20 m placeholder marker. This is separate from
the shared 0.16 m midterm arena. See the [ArUco guide](src/edgeai_aruco/README.md).

For arena sensor debugging, without a scored mission:

```bash
ros2 launch edgeai_robot_description rescue_arena.launch.py robot_count:=2
```

This uses a `world` fixed frame and static odometry anchors. The Part 1/2 launches
manage their own SLAM/localization transforms instead. Manual teleoperation and
operator-selected exploration goals are only for development; neither is allowed
during the assessed autonomous demonstrations.

## Repository layout

```text
setup_workspace.bash            Shared Pixi/ROS/DDS setup for every terminal
start_part1.sh / part1_control.sh   Part 1 launch, start, status and map save
start_part2.sh                  Part 2 launch
setup_part2.bash                Compatibility alias for shared setup
src/edgeai_robot_description/  Shared arena, stands, robot, starts and target specs
src/edgeai_aruco/              Camera perception, marker registry, Part 1 adapters
src/mrtsp_exploration_ros2/    Frontier exploration submodule
src/edgeai_rescue/             Part 2 mission, localization/Nav2 config, prepared map
runs/part1/ / runs/part2/       Separate run evidence (not loaded by Part 1)
docs/                          Arena references and midterm requirements review
```
