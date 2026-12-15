# Final competition · lab plan

**Today’s goal is a real Stage 1 map and target list on Edge with four poses verified against the floor.**
Use one explorer and three parked robots. The rules allow one or two explorers with
no extra credit for two. If motion is unavailable, leave with the four sensor and
communication records, a stationary marker test and the exact missing interface.

[Print the two-page field sheet](final_competition_field_sheet.pdf) ·
[Record results in the team workbook](final_competition_tests.xlsx) ·
[Hardware setup](../README.md#real-robots) · [Current implementation](../EDGE_COMPETITION_HANDOVER.md)

**Keep `start_part2.sh` and the Edge simulator clients off the real robots.**
The rescue planner still uses a prepared arena. The physical navigation
interface and live LLM updates need integration. See the [roadmap](#roadmap-to-the-final)
for work the Edge and LLM leads can start while the floor team tests Stage 1.

## Run today's slot

These are suggested blocks for 90 minutes. With 30 minutes, do the first two
blocks and handover. When time runs short, drop a repeat and keep time for cleanup.
Use the **practice arena only**. Keep the final layout unknown until the official start.

| Minutes | Lead | Test and decision |
| --- | --- | --- |
| 0–5 | Floor lead | Confirm booking, robot labels, operators, current IPs, battery readiness, clear space, site speed limits, physical stop and who can rearm. Keep one person focused on safety during motion. |
| 5–20 | ROS + Edge | Check each assigned robot in parallel using [A](#a-stationary-checks). Save the public baseline. Verify sensors from the actual launch host too. If a robot fails, mark it blocked and continue independent stationary checks. |
| 20–35 | Perception + ROS | Run [B](#b-camera-only-test) without driving. Measure markers, frames, practice landmarks and starts. Check parked-robot software and map delivery. |
| 35–50 | Floor + ROS | Only after supervised motion clearance, do [C](#c-one-explorer). Prove cancellation, obstacle avoidance and measured stop with one robot. A bench export is useful even if only one robot is booked. |
| 50–75 | All | Do [D](#d-four-robot-rehearsal) with the full reservation. Run the clock, freeze, validate on Edge and compare to floor measurements. Repeat on a changed practice layout if time permits. |
| 75–90 | Floor + Edge | Complete [handover](#handover). Save evidence, list each failed test with an owner and retest date, and release each robot individually. |

**People.** Floor calls start/end, times the run and manages the physical stop.
ROS owns drivers, transforms (TF), navigation and cancellation. Perception owns
the marker checks, map, parked localization and floor measurements. Edge owns
communications, planning, inference and exports. Assign roles by name in the workbook.
Combine desk roles for a smaller team while keeping the spotter free.

**Stop the test** for unexpected motion, lost control, a person entering the course,
a risk of contact, stale localization during motion or conflicting command sources.
Use the on-site physical stop procedure immediately when needed. Record the event
and confirm standstill and control ownership before any rearm. The organizer's
STOP publishes a zero Twist. A controller can send another command. Verify
cancellation and the local watchdog separately. Nav2 describes its
[Collision Monitor](https://docs.nav2.org/rolling/configuration_and_development/configuration_guide/core_servers/collision_monitor/configuring_collision_monitor_node/)
as software without hard real-time safety certification.

## A. Stationary checks

The December 8 deployment guide assigns these domains and **Edge loopback** ports.
Reconfirm the allocation on site. Dopey is the Part 1 explorer.

| Physical robot | ROS domain | Edge port | Team software ID |
| --- | ---: | ---: | --- |
| Dopey | 3 | 8787 | robot1 |
| Grumpy | 5 | 8767 | robot2 |
| Bashful | 0 | 8777 | robot3 |
| Happy | 2 | 8797 | robot4 |

**On each assigned robot in a clean R3 Bash shell**, keep existing hardware and
communication launchers running. With the organizer, identify any previous
owner or duplicate before starting anything. Use guide steps 1–9 for missing
services or stale tunnels. On Happy alone, if Pixi reports the documented CUDA
detection problem, use `export CONDA_OVERRIDE_CUDA=12.4` in that shell only.
Keep shared configs, domains, tunnels and drivers unchanged.

```bash
cd ~/dd2419_ws
hostname
pixi run --frozen printenv ROS_DOMAIN_ID
pixi run --frozen ros2 topic list
timeout 10s pixi run --frozen ros2 topic echo /odom --once --qos-reliability best_effort
timeout 15s pixi run --frozen ros2 topic hz /odom
for topic in /lidar/scan /realsense/color/image_raw /realsense/color/camera_info
do
  printf '\n%s\n' "$topic"
  timeout 10s pixi run --frozen ros2 topic echo "$topic" --field header --once --qos-reliability best_effort
done
```

- **Pass** when the domain matches, odometry continues with near-zero stationary
  velocity and sensor timestamps advance on repeat. Note actual Hz, odom parent
  and child, laser frame and RGB optical frame. The guide observed about 18–20 Hz
  odometry. This is a reference. A timed `hz` may exit 124 after printing samples.
  A one-shot timeout with no sample fails. Check QoS with `ros2 topic info TOPIC -v`.
- **Organizer on Edge** verifies correct identity + OK/PONG and rising per-robot
  receiver counts on HTTP `/odom` port 8765. In R3 run
  `timeout 10s pixi run --frozen ros2 topic echo /cmd_vel --once` immediately before
  the organizer sends STOP to that robot. Verify their acknowledgment, all six
  Twist components zero **and wheels still**. Wrong identity or an unexplained
  command source blocks that robot. HTTP odometry alone supplies neither sensor
  topics nor a shared-map pose.
- **Before team programs**, capture the guide's baseline in R3. Keep this shell
  and its printed directory for handover. Check publisher identities with the
  organizer. Expected public publishers are `robot_command_server` on `/cmd_vel`
  and `velocity_adapter` on `/phidgets/motor/duty_cycles`.

```bash
mkdir -p "$HOME/team_handover"
CHECK=$(mktemp -d "$HOME/team_handover/$(hostname)-$(date +%Y%m%d-%H%M%S)-XXXXXX")
printf 'Baseline directory %s\n' "$CHECK"
pixi run --frozen ros2 node list > "$CHECK/nodes.before.txt"
pixi run --frozen ros2 topic info /cmd_vel -v | tee "$CHECK/cmd.before.txt"
pixi run --frozen ros2 topic info /phidgets/motor/duty_cycles -v | tee "$CHECK/duty.before.txt"
```

**On the approved team host**, from this built workspace in each team shell,
set `ROS_DOMAIN_ID` explicitly to the assigned driver's domain. Use the same DDS
network settings as that driver. The example uses Dopey. Check each domain
separately. Do not copy simulator settings onto a robot.

```bash
export ROS_DOMAIN_ID=3 EDGEAI_RUNTIME=hardware
source ./setup_workspace.bash
printf 'Domain %s   RMW %s   DDS %s\n' "$ROS_DOMAIN_ID" "$RMW_IMPLEMENTATION" "${CYCLONEDDS_URI:-default}"
timeout 10s ros2 topic echo /odom --once --qos-reliability best_effort
for topic in /lidar/scan /realsense/color/image_raw /realsense/color/camera_info
do
  timeout 10s ros2 topic echo "$topic" --once --field header --qos-reliability best_effort
done
ros2 topic info /cmd_vel -v
```

Set `ODOM_FRAME`, `BASE_FRAME`, `LASER_FRAME` and `CAMERA_FRAME` to the measured
names in the relevant shells, without leading slashes. Verify the base is the
correct physical reference and camera frame is optical. Confirm matching RGB
and CameraInfo dimensions, valid intrinsics, synchronized clocks and live TF.
These timed viewers should print transforms before they expire.

```bash
timeout 6s ros2 run tf2_ros tf2_echo "$ODOM_FRAME" "$BASE_FRAME"
timeout 6s ros2 run tf2_ros tf2_echo "$BASE_FRAME" "$LASER_FRAME"
timeout 6s ros2 run tf2_ros tf2_echo "$BASE_FRAME" "$CAMERA_FRAME"
```

If local samples work but the host sees none, investigate DDS discovery,
interface routing, clock offset and QoS. Use an approved, reachable host.
The guide's `deploy_student.sh` supports one `ament_python` package with installed
dependencies. Its accepted `student_test` only reads odometry. Check guide steps
11–12 for that smoke test if needed. Verify the actual localizer, Nav2, SLAM,
launch resources and dependencies on the intended machines separately.

## B. Camera-only test

In the practice arena print the organizer's `ArUco_Targets.pdf` at 100%.
Measure **160 × 160 mm including the black border**, retain the white margin and
mount vertically with center about 350 mm above the floor. Use different IDs.
Try 1/S1, 2/C1 and 10/C4 head-on and oblique at two measured distances. Use the
rest if time permits. Map for IDs 1 through 10 in order is
`S1 C1 S2 S3 S4 C2 C3 S5 S6 C4`. S takes one robot, C takes two.

Run only this detector on the approved host in the explorer domain, with
`CAMERA_FRAME` set as above. It publishes observations without starting Nav2.
The standalone default is 0.20 m, so keep the explicit 0.16 m override.

```bash
ros2 run edgeai_aruco aruco_detector --ros-args -r __ns:=/lab_check \
  -p dictionary:=DICT_4X4_50 -p marker_size:=0.16 \
  -p image_topic:=/realsense/color/image_raw \
  -p camera_info_topic:=/realsense/color/camera_info \
  -p input_frame:="$CAMERA_FRAME" -p optical_frame:="$CAMERA_FRAME" \
  -p publish_debug_image:=false
```

In a second configured shell check the IDs and pose. Cover the marker, check
the array clears, then uncover it. Stop this standalone detector with Ctrl+C
before Stage 1. Its coordinates are relative to the camera.

```bash
timeout 12s ros2 topic echo /lab_check/aruco/ids
timeout 10s ros2 topic echo /lab_check/aruco/detections --once --filter 'len(m.detections) > 0'
```

**Pass** when the visible ID is correct, pose is finite, forward depth is
positive and consistent with measured distance, and a blank view clears old IDs.
If the scale is wrong, check printed size, intrinsics, image resolution and
optical frame before using map estimates.

## C. One explorer

**Before motion**, have the on-site organizer supervise acceptance of the
actual command path, speed, footprint, physical stop, goal cancellation, loss
of command/feedback and explicit rearm. Use the site's supervised single-robot
procedure. Verify a fresh Twist subscriber and one authorized motion source.
No simultaneous teleop or Edge driver. Test link faults first in simulation.
Do not disconnect shared infrastructure to create a fault.

In the explorer shell from A, check only the assigned robot first.

```bash
./start_part1.sh --hardware robot_count:=1 odom_frame:="$ODOM_FRAME" \
  base_frame:="$BASE_FRAME" camera_frame:="$CAMERA_FRAME"
```

In another shell on the same host, same explorer domain, run
`./part1_control.sh --hardware preflight`. Require `success=True`. It checks inputs,
TF, calibration and a velocity subscriber. It cannot verify safe stopping or exclusive
command ownership. Resolve the specific failure before starting.

1. **Motion begins** with `./part1_control.sh --hardware start`. Call once on the
   practice start signal. Start an external clock at the signal. Watch live map
   growth, camera sweeps, avoidance of a fixed practice obstacle and actual motion.
   Use `./part1_control.sh --hardware status` to see observations and robot states.
2. **Routine finish** with `./part1_control.sh --hardware save` during a frontier goal.
   Check cancel, measured speed returning to zero, wheels stationary, no resumed
   motion and the submission path. Record elapsed time and stopping distance.
   For an emergency use the physical procedure immediately, without waiting for Save.
3. Relaunch fresh for a second trial. Finish during a camera spin. Pass both
   without contact, renewed motion after stopping or stale observations.
   Keep the drivers and launch alive through each Save. This bench bundle has
   one robot and will fail the four-robot validator by design.

## D. Four-robot rehearsal

1. **Start clean.** End the bench launch after standstill. Leave the existing drivers
   running. Use the same software revision on all hosts. Record `git rev-parse --short HEAD`
   and `git status --short`. In a separate practice log measure the start marks,
   two wall lengths, a doorway, an obstacle and the floor point directly below each
   marker center. Keep these reference measurements out of the planner.
2. **Parked robots.** On each, with its approved environment, own domain and
   measured TF frames, verify `ros2 pkg prefix nav2_amcl` and
   `ros2 pkg prefix edgeai_aruco`. Then run the following locally. Restart these
   localizers for each new practice run.

```bash
ros2 launch edgeai_aruco part1_localization.launch.py \
  odom_frame:="$ODOM_FRAME" base_frame:="$BASE_FRAME" use_sim_time:=false
```

3. **Edge host for the live relay.** Create a team-local `fleet.yaml` with only
   the parked robots. This example assumes the allocation in A. Replace the
   sample frames with the actual names. For Dopey's separate single-robot
   upload, use the [Edge setup](part1_edge_setup.md#automatic-upload-from-robot-1).

```yaml
robot2: {domain_id: 5, odom_frame: odom, base_frame: base_link}
robot3: {domain_id: 0, odom_frame: odom, base_frame: base_link}
robot4: {domain_id: 2, odom_frame: odom, base_frame: base_link}
```

Set `FLEET` to its absolute path. Set `ORGANIZER_FRAME` and `MAP_TO_ORGANIZER`
from the confirmed start geometry. The latter is the **map frame origin and
yaw in the organizer frame**, in the form `[x_m, y_m, yaw_rad]` with three
decimal numbers. Check axis signs and rotation with an independent surveyed
point in practice. Never copy the Gazebo transform. If the official frame is
pending, use a measured practice frame labeled as such.

```bash
./start_part1.sh --hardware robot_count:=4 hardware_fleet_file:="${FLEET:?set absolute path}" \
  odom_frame:="$ODOM_FRAME" base_frame:="$BASE_FRAME" camera_frame:="$CAMERA_FRAME" \
  organizer_frame:="${ORGANIZER_FRAME:?set frame}" \
  map_to_organizer:="${MAP_TO_ORGANIZER:?set measured transform}"
```

4. **Preflight, start, observe, save** using C in the matching control shell.
   Run against the external clock. Log time to first map, each target, each
   localization and final standstill. Watch `/map` and `/part1/summary`.
   Each parked robot should receive `/part1/shared_map` and then publish
   `/part1_localization/scan_match` and `/part1_localization/amcl_pose`.
   They wait for **20 m² known** by default. Early blank poses can be expected.
   If a robot stays blank, check map area, scan age, clock skew and TF.
   Never move parked robots or seed poses by hand to obtain a pass.
5. **Compare practice data.** Look for unknown gaps in reachable corridors,
   doubled walls, misplaced obstacles and scale errors. Count unique correct,
   missed, duplicate and false IDs. Check each type and required robot count.
   Compare each robot's base center and yaw, including the explorer's final
   position, against measured truth in the **same frame**. In the workbook,
   record horizontal error `sqrt((x_est − x_true)² + (y_est − y_true)²)`.
   Suggested practice targets are ≤0.10 m for robot positions and wall-length
   errors, ≤0.15 rad for yaw and ≤0.15 m for markers. These are team goals.
   Confirm official tolerances. Compare to the real rescue radius in every run.
6. **Test repeated Save** in practice while still launched. After the first
   successful Save, check the path matches this run's Start response. From the
   workspace root with the default output directory, run the following.
   Set `PART1_OUTPUT_ROOT` in the control shell before the first Save if using a
   custom `output_root`. Keep the hashes outside the submission.

```bash
run_dir=$(cat "${PART1_OUTPUT_ROOT:-runs/part1}/latest_run.txt")
printf '%s\n' "$run_dir"
```

```bash
(cd "${run_dir:?check current run}/submission" && sha256sum map.pgm map.yaml targets.csv robots.csv) > "${run_dir:?}/frozen.sha256"
./part1_control.sh --hardware save
(cd "$run_dir/submission" && sha256sum -c ../frozen.sha256)
```

7. **Edge operator.** Transfer the unchanged `submission/` and sibling manifest
   to the designated Edge Node using the approved route. Set `BUNDLE` to the
   absolute path of that copy of `submission/`. From the team workspace there,
   use an approved Python with NumPy and PyYAML.

```bash
(cd "${BUNDLE:?set path to submission}" && sha256sum -c ../frozen.sha256)
PYTHONPATH=src/edgeai_rescue python3 -m edgeai_rescue.stage1_handoff "$BUNDLE" --require-ready
```

**Pass** when all four hashes match twice, `stage2_pose_ready` is true,
four distinct labels correspond to four accurate poses, and the Edge software
can read the expected map, target set, statuses and organizer transform.
The validator alone can pass an empty target list or absent transform. Confirm
both and the map revision. The current planner still needs an importer.
Leave robots in place. If Save stalls, confirm physical stop first, then
check `/part1/explorer_stopped`, fresh odometry, `/map` and the current output path.
Never substitute an old run.

**Regression to reproduce.** On the 13 December working tree, a two-room scan
fixture from commit `105c407` returned no pose. The same fixture passed on
that commit. In practice include similar corners with a distinguishing wall.
Log map area, first match and any pose jumps. A genuinely ambiguous scan should
stay unlocalized. A clearly distinguishable pose should resolve correctly.

## Roadmap to the final

The draft overview and stage procedures say **6 / 8 / 8 minutes** and the
summary tables say **8 / 6 / 6**. Get a final ruling. Train for **6 / 6 / 6**
until confirmed and record both six-minute progress and actual finish times.
Preparation, submission, transitions and authorized recovery are outside the
draft stage clocks. Start each clock on the official signal. Allow for startup
and stopping latency. The old combined midterm timer does not apply.

| Order | Responsibility and work | Exit test |
| --- | --- | --- |
| 1 · Today | Floor + ROS + perception run A–D. Edge records a validated snapshot. | Two different practice layouts, a repeatable freeze, no collisions, four correct poses and one record per visible marker. |
| 2 · In parallel | ROS + Edge agree on a robot agent or approved interface and implement it. Check live map pose, map revision, localization health, stamped measured velocity, goal IDs, feedback, cancel, stop, watchdog and rearm. | Simulator faults first. Then one supervised physical goal, short cancel, stop and explicit rearm. A stale connection cannot resume an old goal. Expand to two, then four. |
| 3 · Before fleet motion | Edge imports the frozen bundle into planning. Perception checks coordinates. Generate accessible one- and two-robot approach positions with footprint clearance. Add Stage 2 exports. | Move practice targets between independent runs, change IDs and counts, include an unreachable target. Plans follow the inputs, avoid blocked cells, flag infeasible work and keep other tasks running. No prepared arena or edited coordinates. |
| 4 · Next fleet slot | ROS + Edge test normal, cooperative, mixed, close starts, yielding, reuse and automatic reassignment. | All four available. No conflicting assignments. Verify holds independently and complete all tasks within the clock. Concurrent motion of all four is optional. |
| 5 · Start offline now | LLM + Edge deploy a permitted model on the designated Edge Node. Connect live updates to retained state and add Stage 3 exports. | Run the instruction deck below with live inference and new instructions during a mission. Preserve completed work and trace each instruction to execution. |
| 6 · Last rehearsal | Floor runs two blind, timed three-stage trials. Change layout and instructions **between** trials. | No manual corrections, collisions or resets. All packages reopen on Edge. Record elapsed time, interventions, missing credit and approved recovery separately per stage. |

### Stage 1 · 30 points

Map coverage 10, map accuracy 5, correct detections 6, target positions 4,
Edge access 5. Prioritize a usable map and four correct poses. In practice,
compare the known portion against a separate free-space reference, then compare
wall lengths and target errors. Never pre-map the final arena.

### Stage 2 · 40 points

Physical rescues 20, automatic Edge planning 5, coordination 5, efficiency 10.
The efficiency points require **all** tasks to finish. Start with sequential
work if needed. Optimize overlap after repeatable completion.

**Software gap.** `start_part2.sh` starts simulation. The Edge profiles are also
simulation-only. Never aim those clients at the organizer ports. The public
guide documents PING and STOP. Confirm the goal and feedback interface with
the team and organizer. While waiting, use the
[isolated Gazebo runs](edge_physical_transport.md#run-either-simulator-transport)
on separate simulation hosts or isolated sessions. Reproduce close-start stale
TF, partial fleet arming and the C1 stall. Log TF age, goal IDs, permits, waits,
costmaps, measured velocity and holds. Keep freshness limits and motion locks.

| Drill | What counts |
| --- | --- |
| S1 alone | One base center within **0.50 m** of the marker's floor projection and stationary for **10 continuous seconds**. Measure distance and time independently. |
| C1 staggered arrivals | Two distinct base centers each within **0.70 m** and stationary for **10 overlapping seconds**. If A holds from 0–12 s and B from 4–14 s, the 8 s overlap fails. |
| Negative control in simulation | Cross the radius, move or lose fresh pose/velocity at second 9. An unfinished timer resets. No credit from Nav2 success alone. Completed tasks stay complete after departure. |
| Mixed fleet | Four connected, two different IDs per pair, no double booking. Try a narrow passage, one unavailable robot, changed target order, robot reuse and a blocked approach. Verify safe waits, replanning and retained completion records. |

### Stage 3 · 30 points

Interpretation 10, dynamic planning 5, rescue execution 10, on-Edge integration
5. The standalone client currently accepts **one initial instruction**.
Use this [mock test](../src/edgeai_rescue/README.md#llm-guided-mission-task-2b)
for development. Final acceptance requires real local inference integrated with
the running mission. No external inference or hand-translated commands.

| Read or paste verbatim in practice | Check automatically |
| --- | --- |
| “Send one more available robot to help at C1.” | Add a requirement without removing Stage 2 credit. Apply organizer-defined extra hold criteria. |
| “While C1 is in progress, reassign robot3 to S2 if available.” | Check identity, availability and previous goal cancellation. Keep unaffected work intact. Use the actual registered IDs in the practice prompt. |
| “Send one available robot to a new victim at (2.5, 3.0).” | Create a virtual target in the organizer frame, convert to map coordinates, validate reachability and apply a normal hold. |
| “Send two robots to a victim one metre east of S1.” | Resolve the offset in the agreed global axes, including a rotated map. Verify distinct robots and the cooperative hold. |
| “Send it there.” Then replay an old request ID or simulate a model timeout. | No guessed movement, no duplicate execution, no partial updates. Preserve the active plan and log the error or clarification. |

Use feasible practice positions for positive tests. Verify each instruction,
actual model output, changed task IDs, allocation, robot feedback, completion
and latency. Test a new instruction mid-motion and after a completed rescue.
No manual correction of outputs, assignment, estimates, maps or goals.

### Freeze and transition

Keep a separate directory for each stage and trial. Use meters, radians and
seconds relative to **that stage's** start. The draft proposes the following
automatic Edge exports. Confirm final schemas and deadlines before the event.

| Stage | Required rehearsal files | Carry forward |
| --- | --- | --- |
| 1 | `map.pgm`, `map.yaml`, `targets.csv`, `robots.csv` | Same map revision, frame, targets, four poses and states. Start rescue tasks pending. |
| 2 | `task_allocation.csv`, `rescue_results.csv`, `robots.csv` | Same environment and positions, assignments, availability and completed task IDs. |
| 3 | `instructions.json`, `llm_outputs.json`, `task_updates.json`, `rescue_results.csv`, `robots.csv` | Trace original input through physical outcome. |

Stop in place at every boundary. Freeze even an incomplete run. Request
organizer recovery only afterward and record it outside the original snapshot.
Earlier failures do not automatically disqualify the next stage. Physical
verification by organizers takes priority. Save logs and the workbook
separately from submissions. Never hand-edit frozen data.

## Handover

Use guide steps 13–18 for each robot. End team navigation, detector, localizers,
relay, Edge clients, playback, remote jobs and restart sources. Verify physical
standstill and organizer STOP. Compare local and remote process ownership and
control publishers with the saved baseline. Archive results outside `student_ws`.
Only after those checks, follow the guide's cleanup procedure for your own
temporary deployment. Close team shells. Keep shared services with the organizer.

```bash
cd ~/dd2419_ws
pixi run --frozen ros2 node list > "${CHECK:?use original baseline directory}/nodes.after.txt"
pixi run --frozen ros2 topic info /cmd_vel -v > "$CHECK/cmd.after.txt"
pixi run --frozen ros2 topic info /phidgets/motor/duty_cycles -v > "$CHECK/duty.after.txt"
diff -u "$CHECK/nodes.before.txt" "$CHECK/nodes.after.txt"
timeout 10s pixi run --frozen ros2 topic echo /odom --once
```

Compare both before/after publisher files by node and namespace. Explain
changes. Recheck PING, rising HTTP counts, STOP, sensors and standstill.
Block release on unknown control sources. Sign off operator, organizer, robot
and end time. Tidy the practice arena.

**Confirm on site** the time discrepancy, official robot IDs, starting transforms,
speed and stationary tolerances, approved runtime and command interfaces,
permitted Edge model, extra-robot criteria, schemas and hand-in process.
Primary references are the supplied *Final Competition Rulebook* draft,
*Robot Deployment Guide* dated 8 December 2026 and *ArUco Targets* page 1.
