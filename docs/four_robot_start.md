# Four robots and Edge · field guide

**Start order** — Edge watcher → Grumpy, Bashful and Happy waiting → Dopey preflight → Part 1 signal → verified upload and four poses → stop Part 1 launches → Edge Part 2 console → four robot agents → Part 2 signal.

Only Dopey explores. The others must be in their assigned starting positions and able to see the mapped environment with LiDAR. Leave them stationary. Each robot needs its own outbound SSH connection to the same team account on Edge. Separate networks are fine. No robot needs another robot's IP.

## 1. Prepare the five machines

Use the same team source on all five. Open each **team** Bash terminal in the workspace root, the directory containing `edge_session.sh`. Keep organizer shells separate. Follow the organizer's separate `Robot_Deployment_Guide.docx`, steps 1–9, for site-specific access. The commands below assume the default team directory `~/edgeai-stage1` on Edge.

- **Source archive** — If using `edgeai-field.tar.gz`, transfer it to each team's home directory over an approved channel. On each host run `mkdir ~/edgeai-field && tar -xzf ~/edgeai-field.tar.gz -C ~/edgeai-field` once. Then `cd ~/edgeai-field` in every team terminal. If the directory exists, use a fresh path. The archive includes the exploration submodule source.
- **Existing clone** — Use `cd ~/edgeai_robot_ws` or the actual checkout. Run `git submodule update --init --recursive` on the robots. Verify `ls -l edge_session.sh start_parked.sh start_part2_robot.sh edge_node/start.sh`. If any are missing, get the updated source before continuing.
- **Robot builds** — In the separate approved team workspace on each robot, run the following once after installing or updating the source. The supplied Pixi environment targets Linux x86-64. An approved Linux x86-64 host with direct ROS discovery of that robot can also run the team stack. Keep `~/dd2419_ws` unchanged. The organizer's single-package installer alone cannot build the C++ reservation plugin.

```bash
uname -m
pixi install && pixi run colcon build --symlink-install
```

**Edge team shell** — No ROS build is needed here. Check the directory and run the offline rehearsal. Expect `PASS`. If Python dependencies are missing, follow [Edge setup](../edge_node/README.md#start-on-edge).

```bash
hostname
id -un
date -u
./edge_node/start.sh check && ./edge_node/start.sh self-test
```

## 2. Bring up and check each robot while stopped

Keep existing drivers, communication launchers and the shared Edge receiver running. Check with the organizer before starting missing services. Avoid duplicate launchers or tunnels. **Happy only**, if Pixi has the documented CUDA detection issue, run `export CONDA_OVERRIDE_CUDA=12.4` in each affected R1, R2 and R3 shell before Pixi runs. Keep it out of startup files.

| Robot | Team identity to set in R4 | Organizer Edge port for PING/STOP |
|---|---|---|
| Dopey | `export ROBOT_ID=robot1 ROS_DOMAIN_ID=3` | 8787 |
| Grumpy | `export ROBOT_ID=robot2 ROS_DOMAIN_ID=5` | 8767 |
| Bashful | `export ROBOT_ID=robot3 ROS_DOMAIN_ID=0` | 8777 |
| Happy | `export ROBOT_ID=robot4 ROS_DOMAIN_ID=2` | 8797 |

1. **R1, robot drivers** — Identify which driver the floor team is using. If the organizer's startup service is missing and that is the assigned driver, run `cd ~/robot_startup && ./robot_start.sh --all` and leave it open. The repository has its own `robot_start.sh` with a different adapter path. Never run both.
2. **R3, clean diagnostic shell** — Run `cd ~/dd2419_ws`, then `pixi run --frozen printenv ROS_DOMAIN_ID`. Check the table and verify `pixi run --frozen ros2 topic list` shows odometry and LiDAR. Follow the [stationary checks](final_competition_lab.md#a-stationary-checks) for sensor samples and command ownership.
3. **R2, organizer bridge** — Once the shared receiver is ready, if the bridge is missing, run `bash ~/robot_bridge_ws/scripts/communication/communication_start.sh` and leave it open.
4. **Organizer checks** — Confirm rising odometry counts for each robot, correct identity and PONG on its assigned port, then a witnessed STOP with zero Twist and stationary wheels. These ports are for organizer checks. The team uses SSH.
5. **R4, team shell** — Run the matching export from the table. Use the same DDS settings as the driver. Set `EDGE_SSH` to your approved alias or `user@host`. Verify any new SSH host key with the organizer. Enter passwords only at SSH prompts.

**Confirm the active velocity adapter on each robot before either stage.** Inspect the running adapter path in R1 or with `pgrep -af '[v]elocity_adapter.py'` on the robot. Confirm the conversion with the floor team. A topic name or a stationary STOP test cannot establish the gain. Run the matching export in R4 and keep it through Part 2.

| How the active adapter treats `/cmd_vel` | R4 command |
|---|---|
| Multiplies linear and angular inputs by ten, as in this repository's `velocity_adapter.py` | `export EDGEAI_CMD_VEL_GAIN=10` (default) |
| Accepts m/s and rad/s directly, verified on this robot | `export EDGEAI_CMD_VEL_GAIN=1` |

If the gain is unknown or different, keep the robot stationary until the interface is confirmed. Setting 1 with a 10× adapter can command excessive speed. The team software compensates in the Part 1 Nav2 settings and at the final Part 2 output. Leave the driver's own settings unchanged.

```bash
export EDGE_SSH='team-edge'  # replace with the approved destination
date -u
ssh -T "$EDGE_SSH" 'hostname && id -un && date -u && test -w "$HOME/edgeai-stage1" && echo "Edge directory OK"'
export EDGEAI_RUNTIME=hardware
source ./setup_workspace.bash
echo "$ROBOT_ID domain $ROS_DOMAIN_ID"
ros2 pkg prefix edgeai_traffic_bt
timeout 10s ros2 topic echo /odom --once --qos-reliability best_effort
timeout 10s ros2 topic echo /lidar/scan --field header --once --qos-reliability best_effort
ros2 topic info /cmd_vel -v
```

All four SSH checks must reach the same host and login and print `Edge directory OK`. Verify clock synchronization on all five machines. Check for fresh samples in the team shell. Keep the driver's raw odometry topic separate from the team's reliable Nav2 feeds `/part1/nav_odom` and `/rescue/nav_odom`. On **Dopey** also read the two camera headers.

```bash
timeout 10s ros2 topic echo /realsense/color/image_raw --field header --once --qos-reliability best_effort
timeout 10s ros2 topic echo /realsense/color/camera_info --field header --once --qos-reliability best_effort
```

In R4 on **each** robot, fill the quotes below with the actual odometry header frame, verified physical base frame (check `child_frame_id`), and scan header frame. Use names without leading slashes. The TF checks should print valid transforms before timing out.

```bash
export ODOM_FRAME='' BASE_FRAME='' LASER_FRAME=''
timeout 6s ros2 run tf2_ros tf2_echo "${ODOM_FRAME:?}" "${BASE_FRAME:?}"
timeout 6s ros2 run tf2_ros tf2_echo "$BASE_FRAME" "${LASER_FRAME:?}"
```

In Dopey's R4, fill in the shared RGB optical frame and the organizer's confirmed reference. `MAP_TO_ORGANIZER` is the measured pose of the map origin in that reference, formatted as a list of three numbers `[x_m, y_m, yaw_rad]`. Do not guess a zero transform. For a practice run without an organizer reference, omit the last line of Dopey's launch in step 3 and remove the trailing backslash on the camera line.

```bash
export CAMERA_FRAME='' ORGANIZER_FRAME='' MAP_TO_ORGANIZER=''
timeout 6s ros2 run tf2_ros tf2_echo "$BASE_FRAME" "${CAMERA_FRAME:?}"
```

**Before motion** — Confirm the supervised hardware test, control ownership, footprint, limits, watchdog, clear floor and physical stop procedure with the floor team. The organizer's read-only example and a zero-velocity STOP do not validate autonomous driving. Use the physical stop procedure immediately in an emergency.

## 3. Start Part 1

**Edge team shell** — Start before Dopey and leave it open until the freeze and plan print.

```bash
./edge_node/start.sh
```

**Grumpy, Bashful and Happy, each in R4** — Use the robot's own ID from the table. For a 3 × 3 m practice arena, append `--min-localization-area 6` to each parked command. The normal threshold is 20 m² of known map.

```bash
./edge_session.sh "${EDGE_SSH:?}" ./start_parked.sh "${ROBOT_ID:?}"
```

Wait for `Connected to Edge` on **all three**. Leave them open. **Dopey R4** now launches one explorer. The other three workers run independently.

Use the wrapped command below for the competition. The standalone `navigation.launch.py` is for testing goals. It skips exploration, recording and upload.

```bash
./edge_session.sh "${EDGE_SSH:?}" ./start_part1.sh --hardware robot_count:=1 \
  odom_frame:="${ODOM_FRAME:?}" base_frame:="${BASE_FRAME:?}" \
  camera_frame:="${CAMERA_FRAME:?}" \
  organizer_frame:="${ORGANIZER_FRAME:?}" map_to_organizer:="${MAP_TO_ORGANIZER:?}"
```

**Dopey R5, second team shell** — Use the same workspace and driver DDS settings. Wait for `success=True`.

```bash
./part1_control.sh --hardware preflight
```

**Motion starts here.** Only at the Part 1 signal, in Dopey R5 run once

```bash
./part1_control.sh --hardware start
```

Monitor with `./part1_control.sh --hardware status`. Dopey stops and uploads automatically after exploration. To finish early, run `./part1_control.sh --hardware save`. Leave time **inside Part 1** for the upload, three stationary localizations and the freeze. Keep Dopey in place. Check `edge_upload` reaches `uploaded`. If it says `failed`, correct the SSH issue and repeat Save while the launch is up.

## 4. Check the handoff on Edge

The three parked robots fetch the same map from Edge and report poses. Edge combines them with Dopey's stopped pose, freezes the submission, writes a preview plan and exits. It waits for a separate Part 2 start. After the new upload, use the Edge team shell or a second Edge terminal.

```bash
RUN_ID=$(cat "${EDGEAI_EDGE_ROOT:-$HOME/edgeai-stage1}/current")
echo "${RUN_ID:?}"
./edge_node/start.sh status --run-id "$RUN_ID"
```

Match the exact ID to Dopey's upload. Verify `frozen: true`, `ready: true`, four plausible localized poses in `map` and at least one target. Check the organizer transform and any skipped targets or excluded robots in the preview. If the watcher missed this upload, run `./edge_node/start.sh watch --run-id "$RUN_ID"`. A parked worker that joined late needs its command relaunched with `--run-id` and the same literal ID.

At the official cutoff only, if poses are missing, preserve the available rows with `./edge_node/start.sh freeze --run-id "$RUN_ID" --allow-incomplete`. This locks the incomplete run and blocks Part 2. Follow the organizer's recovery procedure.

**After a complete freeze**, stop just the four Part 1 team launches with Ctrl+C in R4. Confirm the old SLAM, AMCL and navigation controllers have exited. Keep the drivers, bridges and organizer receiver open. Keep the robots in place and the R4 shells open.

## 5. Start Part 2

**Edge team shell** — Use the verified ID. The default time limit is 480 seconds. If the organizer specifies another limit, append `--duration SECONDS` with that value. Keep this console open.

```bash
./edge_node/start.sh part2 --run-id "${RUN_ID:?}"
```

**All four robots, including Dopey, in their original R4 shells** — Copy the exact run ID printed on Edge into the quotes on each robot. Check the robot ID and frames again. The hardware launcher is `start_part2_robot.sh`. The similarly named `start_part2.sh` starts simulation.

```bash
export RUN_ID=''  # paste Edge's exact run ID here
echo "$ROBOT_ID $ODOM_FRAME $BASE_FRAME $RUN_ID"
./edge_session.sh "${EDGE_SSH:?}" ./start_part2_robot.sh "${ROBOT_ID:?}" --run-id "${RUN_ID:?}"
```

**Motion starts here.** Wait for Edge to print `All four stationary`. Only at the official Part 2 signal, type the full current `START` command including the code into the Edge console. It can change if readiness drops. Edge plans from live poses, dispatches goals and coordinates space reservations. Each robot executes its goals with Nav2.

For a routine stop type `STOP` on Edge. Verify all robots actually stop. Use the on-site physical stop procedure in an emergency. Find evidence under `~/edgeai-stage1/runs/<RUN_ID>/` on Edge.

- `submission/` contains `map.pgm`, `map.yaml`, `robots.csv` and `targets.csv`.
- `part2/<SESSION_ID>/submission/` contains `task_allocation.csv`, `rescue_results.csv` and `robots.csv`.

See [Part 1 recovery](part1_edge_setup.md) and [Part 2 readiness and stopping](../edge_node/PART2.md) for diagnostics.
