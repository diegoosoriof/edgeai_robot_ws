# Four robots and Edge · Part 1 and Part 2 field guide

**Dopey explores. Grumpy, Bashful and Happy wait in their assigned places.** When Dopey stops, it uploads the map, targets and its pose to Edge. Each parked robot gets the map from Edge, localizes with LiDAR and sends its pose back. Edge freezes the four-robot result. **Part 2 needs a separate start on Edge.**

Use this guide on the five machines. Separate Wi-Fi networks work if each robot can reach the same team SSH account on Edge. No robot needs an address or login for another robot. **If the same code is already built on all four robots**, run the [Edge check](#1d-prepare-edge-in-e3) and continue with step 2.

| Order | Operator | What confirms the step worked |
|---|---|---|
| [1. Install](#1-prepare-the-five-machines) | All five | Matching source, four successful robot builds, Edge `PASS` |
| [2. Check while stopped](#2-bring-up-and-check-each-robot-while-stopped) | Everyone | Drivers, gain, SSH, clocks, sensors, transforms and stop procedure verified |
| [3. Start Part 1](#3-start-part-1) | Edge → three parked robots → Dopey | Three connections, successful preflight, then Dopey starts at the signal |
| [4. Freeze Part 1](#4-verify-the-handoff) | Dopey → Edge | Same run ID, four localized poses, frozen files and a usable plan |
| [5. Start Part 2](#5-start-part-2) | Edge → all four robots → Edge | `All four stationary`, then enter the current `START` code at the signal |
| [6. Finish](#6-stop-and-keep-the-results) | Everyone | All wheels stopped and results saved on Edge |

**Emergency** — Use the on-site physical stop procedure immediately. A zero Twist, an SSH command or a software watchdog cannot guarantee a physical stop. For a routine early finish use Dopey's `save` in Part 1 or `STOP` on Edge in Part 2. [Recovery commands](#7-recovery) are at the end.

## 1. Prepare the five machines

### 1A. Assign the terminals

Use the current network addresses supplied on site. From a laptop, open each required SSH shell with `ssh user@host` using the assigned account, or use a local terminal on that machine. Check `hostname` and `id -un` after connecting. Keep passwords and private keys out of the guide and shell history.

| Shell | Where | Job |
|---|---|---|
| E1 and E2 | Organizer's Edge session | Shared odometry receiver, identity and PING/STOP checks |
| E3 | Team account on Edge | Watch the upload, then run the Part 2 console |
| E4 | Same team account on Edge | Inspect progress while E3 is occupied |
| R1 | Each robot | Hardware drivers, kept open through both parts |
| R2 | Each robot | Organizer communication bridge, kept open through both parts |
| R3 | Each robot | Clean organizer diagnostics in `~/dd2419_ws` |
| R4 | Each robot | Team software for both parts, in the same shell |
| R5 | Dopey only | Second team terminal for preflight, start, status and save |

Use Bash. Each terminal has its own variables and working directory. Fill in every empty pair of quotes before running a block. Run one block at a time and check the result before continuing. **E3, E4, R4 and R5** are the team terminals. Start each in the directory containing `edge_session.sh`. R1–R3 use their own paths below.

### 1B. Get the same source onto all five machines

Use **one route** on all five machines before the timed session. Use the updated field archive or an `edge-second-part` checkout with the Python transfer fix after `fb51e31`. The source-only archive includes the working code and this guide. Keep private organizer materials separate.

#### Route A · Source archive

On the laptop that has the archive, run `sha256sum dist/edgeai-field.tar.gz` from the repository root. Transfer the same archive to each machine using your approved transfer method. For SSH, fill in one destination at a time and repeat for all five. Use the relevant laptop for each network.

```bash
DEST=''  # assigned user@host or SSH alias for this one machine
scp dist/edgeai-field.tar.gz "${DEST:?}:edgeai-field.tar.gz"
```

On each destination, compare the checksum to the laptop's. Once it matches, extract into a fresh directory. If `~/edgeai-field` already exists, choose another unused directory and use that path throughout.

```bash
sha256sum ~/edgeai-field.tar.gz
```

```bash
mkdir ~/edgeai-field && python3 -m tarfile -e ~/edgeai-field.tar.gz ~/edgeai-field && cd ~/edgeai-field
```

#### Route B · Existing checkout

In an approved team checkout, use its actual path, for example `cd ~/edgeai_robot_ws` or `cd ~/team_code/latrum/edgeai_robot_ws`. Check the branch, revision and any local changes before updating.

```bash
git status -sb
git log -1 --oneline
```

If a clean `edge-second-part` checkout needs updating, use `git pull --ff-only origin edge-second-part`. Run `git submodule update --init --recursive` on the robot checkouts. Compare `git rev-parse --short HEAD` across all machines. The archive includes the exploration submodule and requires no Git commands.

#### Check the files on all five machines

From the team workspace on each machine, verify that these files exist and all searches print a match. If anything is missing, fix the source copy before continuing.

```bash
ls -l edge_session.sh start_part1.sh part1_control.sh start_parked.sh start_part2_robot.sh edge_node/start.sh
grep -F "DeclareLaunchArgument('edge_ssh'" src/edgeai_robot_description/launch/part1.launch.py
grep -F EDGEAI_CMD_VEL_GAIN src/edgeai_aruco/edgeai_aruco/part1_hardware.py
grep -F 'tarfile.open(fileobj=sys.stdin.buffer' src/edgeai_aruco/edgeai_aruco/stage1_upload.py
grep -F 'tarfile.open(fileobj=sys.stdout.buffer' src/edgeai_rescue/edgeai_rescue/part2_robot.py
```

### 1C. Build on each robot in R4

The supplied Pixi environment targets Linux x86-64. An approved Linux x86-64 team host with direct ROS discovery of that robot can also run R4 and R5. The organizer's single-package installer cannot build the C++ reservation plugin. Keep the organizer's `~/dd2419_ws` unchanged.

```bash
uname -m
pixi install && pixi run colcon build --symlink-install
```

Expect five packages finished, including `edgeai_traffic_bt`. Repeat after changing source. A failed or aborted package blocks that robot.

### 1D. Prepare Edge in E3

**No map is needed on the first run.** The self-test creates synthetic inputs in a temporary directory, tests the Part 1 upload and Part 2 download, then discards them. An empty live inbox is expected until Dopey finishes exploring.

Edge uses Python 3.10+, NumPy and PyYAML. It needs no ROS build or new listening port. The default data directory is `~/edgeai-stage1` under the team login. If assigned a custom directory, first read [Custom Edge directory](#custom-edge-directory).

```bash
hostname
id -un
date -u
./edge_node/start.sh check && ./edge_node/start.sh self-test
```

Expect `Edge ready at` and `PASS`. Note the host, account and directory for the four SSH checks. The self-test uses disposable data and simulated robots. If Python dependencies are missing, install them in the team folder and repeat the check.

```bash
python3 -m venv edge_node/.venv
edge_node/.venv/bin/python -m pip install -r edge_node/requirements.txt
./edge_node/start.sh check && ./edge_node/start.sh self-test
```

## 2. Bring up and check each robot while stopped

Place **all four** robots in their designated starting positions. Leave room for Dopey to pass and for the parked robots to see the mapped environment. Confirm the supervisor, physical stop procedure, command ownership and motor timeout. Before the official signal, limit checks to permitted system readiness. Leave mapping, target recording and exploration off.

| Robot | Part 1 | Run this one line in its R4 terminal | Organizer Edge port |
|---|---|---|---|
| Dopey | Explore | `export ROBOT_ID=robot1 ROS_DOMAIN_ID=3` | 8787 |
| Grumpy | Park | `export ROBOT_ID=robot2 ROS_DOMAIN_ID=5` | 8767 |
| Bashful | Park | `export ROBOT_ID=robot3 ROS_DOMAIN_ID=0` | 8777 |
| Happy | Park | `export ROBOT_ID=robot4 ROS_DOMAIN_ID=2` | 8797 |

**Happy only.** If the documented Pixi CUDA detection issue appears, run `export CONDA_OVERRIDE_CUDA=12.4` before Pixi in each affected R1, R2 or R3 shell. Keep it temporary. On the other robots, clear any inherited override with `unset CONDA_OVERRIDE_CUDA`. Leave shared configurations unchanged.

### 2A. Organizer services and driver checks

1. **E1** — Have the organizer confirm the shared HTTP odometry receiver on port `8765`. Keep a working receiver running. Avoid duplicate servers and manual tunnels.
2. **R1** — Identify any existing hardware launcher. If it is already running, keep it. Otherwise start **one** approved launcher from the table and leave it open.

| Assigned hardware launcher | R1 command |
|---|---|
| Organizer's standard launcher | `cd ~/robot_startup && ./robot_start.sh --all` |
| Team launcher, only when specifically assigned | From the team workspace, `./robot_start.sh --all` |

3. **R3** — Use the organizer workspace. Check the hostname, domain, fresh stationary odometry and LiDAR header. A timeout without a sample needs investigation.

```bash
cd ~/dd2419_ws
hostname
pixi run --frozen printenv ROS_DOMAIN_ID
pixi run --frozen ros2 topic list
timeout 10s pixi run --frozen ros2 topic echo /odom --once --qos-reliability best_effort
timeout 10s pixi run --frozen ros2 topic echo /lidar/scan --field header --once --qos-reliability best_effort
pgrep -af '[v]elocity_adapter.py'
```

4. **R2** — If the organizer bridge is missing, run the following and leave it open. It manages its own reverse tunnel.

```bash
bash ~/robot_bridge_ws/scripts/communication/communication_start.sh
```

5. **E1/E2 and R3** — Confirm rising per-robot odometry counts. Ask the organizer to verify the correct identity and `OK/PONG` on the assigned Edge loopback port. In R3, immediately before the organizer's STOP test, run the following. Expect all six components zero and verify the wheels stay still. These ports are for organizer checks. Team uploads and rescue commands use SSH.

```bash
timeout 10s pixi run --frozen ros2 topic echo /cmd_vel --once
```

Keep R3 open. Capture the baseline for handover before starting team nodes. Check that the organizer owns the expected `robot_command_server` and `velocity_adapter` publishers.

```bash
CHECK=$(mktemp -d "$HOME/edgeai-check.XXXXXXXX")
echo "${CHECK:?}"
pixi run --frozen ros2 node list | sort > "$CHECK/nodes.before"
pixi run --frozen ros2 topic info /cmd_vel -v | tee "$CHECK/cmd.before"
pixi run --frozen ros2 topic info /phidgets/motor/duty_cycles -v | tee "$CHECK/motors.before"
```

### 2B. Confirm the velocity adapter on each robot

In **R4**, first run the matching identity export from the robot table. Then use the path from R3 and the floor team's confirmation to select **one** gain. Keep it in that shell through Part 2.

| How the running adapter treats linear and angular Twist | R4 command |
|---|---|
| Multiplies both by ten, as the bundled `velocity_adapter.py` does | `export EDGEAI_CMD_VEL_GAIN=10` (software default) |
| Verified standard m/s and rad/s input with no multiplication | `export EDGEAI_CMD_VEL_GAIN=1` |

**If the gain is unknown, stop here.** Selecting 1 with a 10× driver can cause excessive speed. A topic name or a stationary STOP test cannot establish the gain. Dopey compensates inside Part 1 Nav2. In Part 2 the agent applies the conversion once after checking localization, reservations and speed. Leave the driver's own settings unchanged.

### 2C. Check SSH and the team ROS environment in each R4

Fill in the approved team alias or `user@host` for Edge. For a custom SSH port use an SSH alias. Check any new host-key fingerprint with the organizer before accepting it. Enter passwords only at SSH prompts.

```bash
export EDGE_SSH=''  # same Edge account on all four robots
date -u
ssh -T "${EDGE_SSH:?}" 'hostname && id -un && date -u && test -w "$HOME/edgeai-stage1" && echo "Edge directory OK"'
```

Every robot must reach the E3 host and login and print `Edge directory OK`. Verify actual clock synchronization across all five machines. Comparing the printed times only catches obvious errors.

```bash
export EDGEAI_RUNTIME=hardware
source ./setup_workspace.bash
echo "${ROBOT_ID:?} domain ${ROS_DOMAIN_ID:?} driver gain ${EDGEAI_CMD_VEL_GAIN:?}"
ros2 pkg prefix edgeai_traffic_bt
timeout 10s ros2 topic echo /odom --once --qos-reliability best_effort
timeout 10s ros2 topic echo /lidar/scan --field header --once --qos-reliability best_effort
ros2 topic info /cmd_vel -v
```

Check the robot ID and domain against the table. Confirm a driver subscriber accepting unstamped `geometry_msgs/msg/Twist` and no competing controller. If R3 sees messages and R4 does not, check DDS discovery, RMW settings, the domain and QoS. The raw driver topic stays `/odom`. The team provides reliable Nav2 feeds on `/part1/nav_odom` and `/rescue/nav_odom` automatically.

### 2D. Measure frames in R4

On each robot fill the quotes with the odometry header's `frame_id`, the verified control frame (check `child_frame_id`), and the LiDAR header's `frame_id`. Use names without leading slashes. Each viewer should print valid transforms before timing out.

```bash
export ODOM_FRAME='' BASE_FRAME='' LASER_FRAME=''
timeout 6s ros2 run tf2_ros tf2_echo "${ODOM_FRAME:?}" "${BASE_FRAME:?}"
timeout 6s ros2 run tf2_ros tf2_echo "$BASE_FRAME" "${LASER_FRAME:?}"
```

**Dopey R4 only** — Check that both camera headers use the same RGB optical frame. Confirm matching dimensions and valid calibration with preflight.

```bash
timeout 10s ros2 topic echo /realsense/color/image_raw --field header --once --qos-reliability best_effort
timeout 10s ros2 topic echo /realsense/color/camera_info --field header --once --qos-reliability best_effort
```

Fill in the measured camera frame. For competition, also enter the confirmed organizer frame and the measured pose of the map origin in that frame. Use a quoted list of three numbers in the order `[x_m, y_m, yaw_rad]`. Never guess a zero transform.

```bash
export CAMERA_FRAME='' ORGANIZER_FRAME='' MAP_TO_ORGANIZER=''
timeout 6s ros2 run tf2_ros tf2_echo "$BASE_FRAME" "${CAMERA_FRAME:?}"
```

**Before continuing**, confirm the physical footprint, speed limits and watchdog with the floor team. The configured body is 0.43 × 0.35 m. Part 1 uses a 0.20 m local inflation radius. The Part 2 software limits are 0.20 m/s forward, 0.15 m/s reverse and 0.60 rad/s. These values still need supervised hardware verification.

## 3. Start Part 1

### 3A. Edge E3 starts the watcher

```bash
./edge_node/start.sh
```

Expect `Waiting for Dopey to upload a map` or `Waiting for a new upload after …`. Keep E3 open. It ignores old uploads by default.

### 3B. Grumpy, Bashful and Happy start their parked workers in R4

Run this same block on the three parked robots. Confirm the correct identity on each machine before launching the worker. **For a 3 × 3 m practice arena only**, append `--min-localization-area 6` to the last line. The default matcher needs 20 m² of known map.

```bash
echo "${ROBOT_ID:?} on domain ${ROS_DOMAIN_ID:?}"
./edge_session.sh "${EDGE_SSH:?}" ./start_parked.sh "${ROBOT_ID:?}"
```

Wait for **`Connected to Edge` on all three**. Keep R4 open on each. They wait for the next run and remain stationary. Do this before Dopey's start so the workers recognize the run as new.

### 3C. Dopey R4 launches the explorer and recorder

Use `robot_count:=1` because only Dopey explores. The other three workers run separately. The SSH wrapper passes the destination to the recorder automatically. `navigation.launch.py` is a standalone navigation test and skips the recorder and upload.

**Competition launch** — Use this with the confirmed organizer reference from step 2D.

```bash
./edge_session.sh "${EDGE_SSH:?}" ./start_part1.sh --hardware robot_count:=1 \
  odom_frame:="${ODOM_FRAME:?}" base_frame:="${BASE_FRAME:?}" \
  camera_frame:="${CAMERA_FRAME:?}" \
  organizer_frame:="${ORGANIZER_FRAME:?}" map_to_organizer:="${MAP_TO_ORGANIZER:?}"
```

<details>
<summary>Practice only, if no organizer reference was provided</summary>

Use this command in place of the competition launch. Expect Edge to warn about the missing organizer transform.

```bash
./edge_session.sh "${EDGE_SSH:?}" ./start_part1.sh --hardware robot_count:=1 \
  odom_frame:="${ODOM_FRAME:?}" base_frame:="${BASE_FRAME:?}" \
  camera_frame:="${CAMERA_FRAME:?}"
```

</details>

Leave R4 running. Look for Dopey on domain 3, the expected driver gain and `waiting for /part1/start` in the log.

### 3D. Dopey R5 verifies the live configuration

Open a second team shell in the **same workspace** as R4. Use the same DDS settings. The following commands select Dopey's domain, check that the recorder has the actual SSH destination and run the stationary preflight.

```bash
export EDGEAI_RUNTIME=hardware
source ./setup_part1.bash
echo "$ROS_DOMAIN_ID"
ros2 param get /part1_recorder edge_ssh
./part1_control.sh --hardware preflight
```

**Proceed only with domain 3, the correct nonempty SSH destination and `success=True`.** A blank destination means automatic upload is disabled. Preflight checks sensors, calibration, transforms and the velocity subscriber. It cannot certify the motor response.

### 3E. Part 1 signal · Dopey R5 · motion can begin

At the official signal, with the arena clear and supervised operation approved, run **once**. Start the external Part 1 timer at the signal.

```bash
./part1_control.sh --hardware start
```

An intermediate `success=False` can mean Nav2 was inactive before the script activated it. Confirm the **final** start response says `success=True` and contains the new run directory. If activation or the final start fails, investigate before retrying.

In R5, monitor progress and record this run's ID.

```bash
./part1_control.sh --hardware status
RUN_DIR=$(cat "${PART1_OUTPUT_ROOT:-runs/part1}/latest_run.txt")
basename "${RUN_DIR:?}"
```

Dopey builds the map and detects ArUco targets. The configured catalog uses `DICT_4X4_50`, a 0.16 m black square and marker IDs 1–10. Positions come from detections. No manual goals, pose corrections or target entries during execution.

### 3F. Finish while there is time for localization

The draft Part 1 limit is **6 minutes**. Confirm the actual limit on site. The watcher has no competition timer. Allow time **inside Part 1** for Dopey to stop, upload and obtain three fresh parked poses before declaring completion or reaching the cutoff.

- **Normal finish** — After its final camera sweep and frontier recheck, Dopey requests a stop, waits for standstill and fresh localization, then exports and uploads automatically.
- **Routine early finish** — If the clock is running short, run the following in R5. This ends exploration. Save can preserve a blank Dopey pose when localization is unavailable, which blocks automatic planning.

```bash
./part1_control.sh --hardware save
```

Whether automatic or early, keep R4 open and check the receipt in R5.

```bash
cat "${RUN_DIR:?}/timing_summary.json"
```

Look for `edge_upload` with `"state": "uploaded"` and a destination ending in `incoming/<RUN_ID>/robot1`. A local `submission/` alone does not confirm receipt. Dopey must stay still after its pose is recorded. Images and logs stay on Dopey.

## 4. Verify the handoff

### 4A. Watch Edge collect all four poses

The parked robots each download the same map from Edge, run a LiDAR scan match and AMCL, and return stationary pose reports about once per second. A parked report older than three seconds cannot supply a fresh pose. On Grumpy, for example, expect `Edge confirmed robot2 is localized`.

Dopey uploads **one** robot row. E3 combines it with the other three, prints `Frozen submission at` and `Part 2 proposal at`, then exits to the prompt. Receiving the upload never releases a navigation goal.

Use **E4** to inspect a pending run. After the watcher exits, run the same block in **E3** so the next commands have the correct variables. Wait for Dopey's new receipt first. The `current` file can still point to the previous run.

```bash
EDGE_DATA="${EDGEAI_EDGE_ROOT:-$HOME/edgeai-stage1}"
RUN_ID=$(cat "$EDGE_DATA/current")
echo "${RUN_ID:?}"
./edge_node/start.sh status --run-id "$RUN_ID"
```

**Compare the ID character for character with Dopey R5.** If it differs, do not use that run. Use [recovery](#7-recovery) for missing uploads or workers.

### 4B. Check the frozen data in E3

```bash
RUN_PATH="${EDGE_DATA:?}/runs/${RUN_ID:?}"
ls -l "$RUN_PATH/submission"
cat "$RUN_PATH/submission/robots.csv"
cat "$RUN_PATH/submission/targets.csv"
```

- [ ] `"frozen": true` and `"ready": true` for this run.
- [ ] Four plausible `localized` rows, all in `map` with the same map revision. The competition reference transform is present and correct.
- [ ] At least one detected target. The current Part 2 console requires it.
- [ ] Review the preview assignments, `skipped`, `excluded_robots` and `start_checks`. A robot can be localized yet have no clear departure. Investigate with the floor team before motion. Never edit the preview or frozen files.

The Part 1 submission is **`$RUN_PATH/submission/` on Edge**, containing `map.pgm`, `map.yaml`, `targets.csv` and `robots.csv`. The plan preview is `$RUN_PATH/plan.json`. Keep the whole run directory intact.

### 4C. Switch controllers without moving the robots

After the complete freeze, press Ctrl+C in **each R4** to end Dopey's Part 1 launch and the three parked workers. Keep those terminals open for Part 2. Leave R1, R2 and the organizer services running. In each R4 check that the old SLAM, AMCL, Nav2 and team control nodes have exited.

```bash
ros2 node list
ros2 topic info /cmd_vel -v
```

If a controller is still active, resolve its ownership before starting a new one. Do not lift, rotate or reposition the robots. The next localizers use the retained poses.

## 5. Start Part 2

### 5A. Edge E3 opens the disarmed console

Confirm the official duration. The draft's Part 2 procedure gives 8 minutes, while its section 12 summary gives 6. The code defaults to **480 seconds**. Set `DURATION_S=360` if the organizer confirms six minutes. The clock starts when Edge accepts the start code.

```bash
DURATION_S=480  # replace with the confirmed number of seconds
echo "Part 2 run ${RUN_ID:?} for $DURATION_S seconds"
./edge_node/start.sh part2 --run-id "$RUN_ID" --duration "$DURATION_S"
```

Wait for `Part 2 waiting on Edge for run …`. Leave E3 in the foreground. Use E4 for any other Edge commands.

### 5B. Each robot R4 connects to that run

**Include Dopey this time.** Use the same R4 shells and verified adapter gains. If you opened a new shell, first restore the team directory, identity, gain, SSH settings, hardware environment and measured frames from step 2. Copy the exact run ID from E3 into the quotes on each robot.

```bash
export RUN_ID=''  # paste only the verified ID here
echo "${ROBOT_ID:?} domain ${ROS_DOMAIN_ID:?} gain ${EDGEAI_CMD_VEL_GAIN:?}"
echo "${ODOM_FRAME:?} ${BASE_FRAME:?} run ${RUN_ID:?}"
```

Check each ID against the table in step 2 and confirm the same run on all four. Run the following on each robot. **`start_part2.sh` starts simulation. Use `start_part2_robot.sh` on hardware.**

```bash
./edge_session.sh "${EDGE_SSH:?}" ./start_part2_robot.sh "${ROBOT_ID:?}" --run-id "${RUN_ID:?}"
```

Each agent checks the frozen files and map, seeds AMCL and starts its own Nav2 stack. All four must be connected and ready, including any robot with no assigned rescue. Edge checks fresh sensors, clocks, localization, active Nav2, no outstanding goals and at least 0.5 seconds of measured standstill.

### 5C. Part 2 signal · Edge E3 · fleet motion can begin

Wait for **`All four stationary. At the official signal type START …`**. At the signal, type the entire current `START` command including the displayed code into E3 and press Enter. The code changes if any robot loses readiness. Never reuse an earlier code.

Edge recomputes assignments from live poses, the frozen map and the observed targets. Each robot reports its planned route and waits for Edge to grant space before following it. Idle robots still occupy space. A path change requires a new grant. Do not send manual goals or change assignments.

| Rescue | What Edge verifies after navigation succeeds |
|---|---|
| Normal, `S` | One robot stationary within 0.50 m for 10 consecutive seconds |
| Cooperative, `C` | Two different robots each within 0.70 m and stationary for 10 overlapping seconds |

Watch for `NAVIGATING`, `HOLDING` and `COMPLETED`. Moving or leaving the allowed region resets an unfinished hold. A lost robot or failed navigation can stop the whole session.

## 6. Stop and keep the results

### 6A. Stop and verify standstill

On completion or timeout, Edge ends the session. For an earlier routine stop, type **`STOP`** in E3 and press Enter. Ctrl+C is also supported. If necessary, in a separate team shell configured for the affected robot's hardware domain, request a local software stop.

```bash
ros2 service call /rescue/stop std_srvs/srv/Trigger '{}'
```

Confirm all four robots have physically stopped. Keep them at their final poses. In an emergency, use the physical stop procedure immediately.

### 6B. Check the exact session on Edge

Copy the session ID from E3's printed evidence path. A stopped or interrupted run may exit with an error and still save its evidence. Stopping before `START` creates no execution session.

```bash
SESSION_ID=''  # copy the directory name between part2/ and /submission
SESSION="${RUN_PATH:?}/part2/${SESSION_ID:?}"
cat "$SESSION/summary.json"
ls -l "$SESSION/submission"
cat "$SESSION/submission/rescue_results.csv"
cat "$SESSION/submission/robots.csv"
```

The Part 2 submission is **`$SESSION/submission/`** with `task_allocation.csv`, `rescue_results.csv` and `robots.csv`. Check the termination reason, every target and any `stop_unconfirmed` or `unavailable` rows. `All assigned tasks completed` may still leave a skipped target. Retain the session's `plan.json` if generated, `events.jsonl`, `summary.json` and the original Part 1 files for review and the next stage. Confirm the final submission format with the organizer.

### 6C. Hand back the robots

Once stopped, close remaining team programs in R4. In the original R3 shells compare nodes and command publishers to the baseline. Verify each robot with the organizer's PING/STOP check again.

```bash
cd ~/dd2419_ws
pixi run --frozen ros2 node list | sort > "${CHECK:?}/nodes.after"
diff -u "$CHECK/nodes.before" "$CHECK/nodes.after"
pixi run --frozen ros2 topic info /cmd_vel -v
pixi run --frozen ros2 topic info /phidgets/motor/duty_cycles -v
```

Resolve unexplained team publishers or remaining processes. Preserve submissions outside temporary student workspaces. Follow the organizer's handover procedure for your own deployment and leave shared services with their owner.

## 7. Recovery

### A connection or launch fails

| Symptom | What to check |
|---|---|
| `tar: robot1/map.pgm: Cannot open: Function not implemented` | An older receiver failed while unpacking the upload. Check for the Python transfer fix in step 1B on Edge and Dopey, then repeat step 1D. Dopey sends the live receiver command over SSH. Update the other robots before Part 2. Never create placeholder maps. |
| SSH fails or the parked robot never prints `Connected to Edge` | Recheck the step 2C test, account, verified host key, route and writable directory. Use the approved SSH destination, never the PING/STOP port. |
| Missing executable or ROS package | Check the workspace path, rebuild from step 1C and open a clean hardware shell. The Edge folder also needs its sibling `src/` tree. |
| Preflight failed | Read the exact missing topic or transform. Check R1, fresh headers, domain 3, calibration, TF and the `/cmd_vel` subscriber. For a blank `edge_ssh`, close the unstarted team launch and use the R4 wrapper from step 3C. |
| Nonstandard driver topics | Use `scan_topic:=`, `odom_topic:=` and `cmd_vel_topic:=` on Dopey in Part 1, plus `image_topic:=` and `camera_info_topic:=` if needed. Parked workers accept `--scan-topic` and `--odom-topic`. Part 2 agents also accept `--cmd-vel-topic`. Supply actual names and check those topics in step 2. |
| Localization stays unavailable | Read E4 status and the affected R4 log. Check LiDAR, odometry, TF, clock skew, scan ambiguity and known map area. A frozen map cannot grow. Keep the robot in place. |
| Part 2 stays unready | Read E3's per-robot reason and R4's diagnostic. Resolve offline sessions, stale clocks, sensor loss, inactive Nav2 or motion. A pose more than 0.20 m or 0.35 rad from its saved start prevents arming. Seek approved recovery for any disagreement. |
| Link loss or navigation failure during rescue | Verify standstill, preserve results from step 6 and examine the stop reason. There is no automatic mission resume. Any approved new session requires a fresh readiness check and start code. |

### Upload failed on Dopey

In R5, check `timing_summary.json` for `edge_upload.error`. If the original wrapper connection is alive, correct the problem and repeat `./part1_control.sh --hardware save`. A failed transfer can be retried with the identical snapshot. An upload in progress or already confirmed needs no duplicate transfer.

If the SSH session itself died, the wrapper cannot reconnect in place. **Only for an already stopped run with an exported snapshot and failed upload**, verify the ID from step 3E and the four local files. Then in the same R5 hardware shell, fill in the same approved Edge destination and sign in again to resend the unchanged snapshot.

```bash
export EDGE_SSH=''  # same account used in R4
ls -l "${RUN_DIR:?}/submission"
./edge_session.sh "${EDGE_SSH:?}" python -c '
import os, sys
from pathlib import Path
from edgeai_aruco.stage1_upload import upload_snapshot
print(upload_snapshot(Path(sys.argv[1]), os.environ["EDGE_SSH"]))
' "$RUN_DIR/submission"
```

For this separate retry, use the returned receipt and Edge status as confirmation. The original recorder's failure entry can remain. Do not edit checksums or overwrite a conflicting run.

### Missed upload or late worker

Use the **exact ID from Dopey's receipt**, even if `current` still references an older run. In E3, if the original watcher is waiting for a later run, stop only that watcher with Ctrl+C. Resume the intended upload.

```bash
RUN_ID=''  # paste Dopey's exact run ID
./edge_node/start.sh watch --run-id "${RUN_ID:?}"
```

If a parked worker started late or lost its SSH login, stop only that worker with Ctrl+C. Before the freeze, relaunch in that robot's R4 with the same ID. Retain the practice area option if applicable.

```bash
RUN_ID=''  # paste the same ID on this robot
./edge_session.sh "${EDGE_SSH:?}" ./start_parked.sh "${ROBOT_ID:?}" --run-id "${RUN_ID:?}"
```

Return to step 4. For a fresh exploration attempt, restart the watcher and all three parked workers **without** an old run ID before Dopey begins.

### Official Part 1 cutoff with missing poses

Stop exploration and preserve what is available. If Edge has the verified upload but poses are still missing **at the official cutoff**, use E4 with the ID confirmed in step 4A.

```bash
./edge_node/start.sh freeze --run-id "${RUN_ID:?}" --allow-incomplete
```

**This locks the snapshot.** Missing poses remain blank and the current software blocks automatic rescue. Preserve local evidence if there is no verified upload. Report the situation to the organizer and follow the authorized recovery procedure. Never fill gaps by hand.

### Custom Edge directory

Skip this when using the default `~/edgeai-stage1`. For a dedicated data directory, set `EDGEAI_EDGE_ROOT` to the same absolute **Edge** path without spaces in E3, E4, every R4 and Dopey's R5 before setup. Use the assigned path in the remote write check in step 2C too. The robot's local home directory can differ from Edge's.

## What was tested

The source corresponding to `fb51e31` built all five packages. The local suite passed 473 tests. In separate offline runs, Dopey completed exploration and uploaded automatically, all three parked robots localized and resumed reporting after an interruption, and four Nav2 agents completed both rescue types with space reservations. A separate disconnect test stopped the simulated fleet. These runs used synthetic sensors and a local SSH stand-in. Real SSH, driver gain, timing, braking and arena performance still need supervised on-site checks.

The competition sequence follows the supplied draft rulebook, Stage 1 sections 4–7 and Stage 2 sections 6–8 and 12. The hardware checks and handover follow the organizer's separate `Robot_Deployment_Guide.docx`. Confirm the current limits, permitted recovery and submission format with the organizers.
