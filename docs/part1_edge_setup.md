# Part 1 with all four robots connected only to Edge

## Send one map after exploration

**Dopey is Robot 1** and explores in ROS domain `3`. Grumpy (`robot2`, domain
`5`), Bashful (`robot3`, domain `0`) and Happy (`robot4`, domain `2`) stay parked.
Each robot communicates only with Edge.
Robot 1 needs no connection to the parked robots. The parked robots keep
their Edge connections active and remain stationary throughout Part 1.

| When | Sender | Receiver | Data |
| --- | --- | --- | --- |
| During exploration | Parked robots | Edge | Poll for Dopey's next verified map |
| Once Robot 1 stops mapping | Robot 1 | Edge | Map image and metadata, targets, final pose and status |
| Once Edge receives the map | Edge | Robots 2, 3 and 4 individually | Identical `map.yaml` and `map.pgm` with the same map revision |
| After stationary LiDAR matching and AMCL localization | Each parked robot | Edge | Robot ID, map revision, frame, timestamp, position, yaw and status |
| At the end of Part 1 | Edge | Local submission directory | Frozen map pair, `targets.csv` and `robots.csv` for all four robots |

**Leave time for localization inside Part 1.** The draft
[competition rulebook](../KTH_EdgeAI_Final_Competition_Rulebook.docx), Stage 1
§6 step 2, allows the upload upon completion of exploration. Under §§4.3,
6 and 7, Edge needs the four poses and statuses by the time the team declares
completion or the clock expires, whichever comes first. Measure transfer and
localization time in practice and stop exploring early enough to cover both.
Freeze the data available at the deadline even if a pose is missing. Report
the status and follow organizer-approved recovery separately. Wait for the
Part 2 signal before dispatching any rescue tasks.

## Start on Edge before exploration

Clone the same repository revision on Edge and the four robots. From
the root of the Edge checkout run

```bash
./edge_node/start.sh self-test
./edge_node/start.sh
```

The [Edge launcher](../edge_node/README.md) watches one new Dopey upload.
It verifies the hashes, combines Dopey's stopped pose with the three fresh
parked poses, freezes the submission and writes Part 2 assignments. The
launcher exits without dispatching navigation goals. For an existing
upload use `./edge_node/start.sh watch --current`. Check the run ID against
Dopey's receipt.

## Start the parked robots first

Use the same built workspace revision on all four robots. Rebuild after
updating the code so the `parked_pose` executable is installed. Start the
organizer's drivers and check clock synchronization, the LiDAR, odometry and
TF using the [stationary checks](final_competition_lab.md#a-stationary-checks).
Each robot needs SSH access to the **same team account** on Edge. Use
[the interactive wrapper](../edge_node/README.md#connect-the-four-robots)
if the account requires a password. The examples below assume
noninteractive login. Leave the existing command tunnels
and HTTP odometry service unchanged.

On each parked robot, set `EDGE_SSH` to the verified SSH alias or `user@host`.
Set `ODOM_FRAME` and `BASE_FRAME` from that robot's TF tree. For example, if
the measured frames are `odom` and `base_link`, use the following in Bash.

```bash
export EDGE_SSH=team-edge ODOM_FRAME=odom BASE_FRAME=base_link
```

From the workspace root, run **only the corresponding command on each robot**
before issuing Dopey's Part 1 Start.

| Robot | ROS domain selected automatically | Command |
|---|---:|---|
| Grumpy | 5 | `./start_parked.sh robot2` |
| Bashful | 0 | `./start_parked.sh robot3` |
| Happy | 2 | `./start_parked.sh robot4` |

Wait for `Connected to Edge` on all three. Leave the processes running.
Each worker polls Edge for a new run, downloads only the map pair, checks
the hashes, frame and map revision, then starts its own map server, scan
matcher and AMCL. Avoid running a second localizer or SLAM publisher for
`map → odom` on these robots. The worker does not need DDS access to Dopey.

* **Small practice map.** The default scan matcher requires 20 m² of known
  map. For a 3 × 3 m practice arena, append `--min-localization-area 6` to
  each parked command. A frozen map cannot grow while the worker waits.
* **Nonstandard topics.** Override `--scan-topic /lidar/scan` or
  `--odom-topic /odom` with that robot's actual topics. The three environment
  variables can also be supplied as `--edge-ssh`, `--odom-frame` and `--base-frame`.
* **Late join or restart.** Automatic discovery ignores runs started before
  this worker. Add `--run-id "$RUN_ID"` using Dopey's exact run ID to rejoin
  an ongoing run. A worker stays on that one map until stopped. Use Ctrl+C
  to stop it and start fresh before a new exploration.
* **Connection loss.** The localizer keeps its map and the worker retries
  SSH with the latest pose. A pose is valid only with recent stationary
  odometry, AMCL, a consistent scan match and a fresh map transform.
  Stale or ambiguous observations produce blank coordinates. Check the
  local files under `runs/parked/<robot_id>/<run_id>/`.

### Check the parked robots on Edge

Dopey's verified upload publishes `~/edgeai-stage1/current`. Each robot
reports approximately once per second to
`~/edgeai-stage1/incoming/<run_id>/poses/<robot_id>.json`. Files persist
after a disconnection. From another Edge terminal run

```bash
./edge_node/start.sh status
```

While waiting, the status command checks the three-second freshness window
and reports any rejected measurements. Once frozen it displays the saved
rows. Use the [deadline command](../edge_node/README.md#resume-or-inspect-a-run)
to preserve incomplete results if time runs out.

When Edge acknowledges a localized pose, the worker continues reporting
while stationary. The parked worker can only record a pending command file.
After the four-robot freeze, stop all Part 1 launches and follow the
[Part 2 procedure](../edge_node/PART2.md). Motion uses a fresh, session-bound
stream through the team login. Old pending files cannot release navigation.

## Automatic upload from Robot 1

Use the approved **team SSH account**. The example uses `team-edge` as a
placeholder for an SSH alias or `user@host`. Configure a custom port in
the SSH alias if needed. The robot needs the OpenSSH client, a verified
host key and noninteractive team authentication. Use the organizer's
approved access method and keep personal keys off shared robots.

Edge needs a writable team directory, Bash, Python 3.10+, NumPy, PyYAML,
`sha256sum`, `cmp`, `mktemp`, `flock` and GNU `mv`. Automatic transfers use
Python's standard library to unpack Dopey's files and send the Part 2 bundle.
No new listening service is needed. When checking connectivity, use
the same account and robot shell planned for the run.

```bash
ssh -T -o BatchMode=yes -o StrictHostKeyChecking=yes team-edge \
  'test -w "$HOME" && command -v sha256sum cmp mktemp mv flock python3'
```

In the built workspace on **Dopey**, follow the
[hardware setup](../README.md#real-robots) to check DDS settings and measured
frame names. Both `--hardware` scripts select ROS domain `3`. The Edge
command port `8787` is reserved for the organizer's command tunnel. File
uploads use the SSH alias. For the competition also supply the
confirmed organizer frame and map origin `[x_m, y_m, yaw_rad]`.

```bash
./start_part1.sh --hardware robot_count:=1 edge_ssh:=team-edge \
  odom_frame:="${ODOM_FRAME:?}" base_frame:="${BASE_FRAME:?}" camera_frame:="${CAMERA_FRAME:?}" \
  organizer_frame:="${ORGANIZER_FRAME:?}" map_to_organizer:="${MAP_TO_ORGANIZER:?}"
```

Keep that launch running. In a second Robot 1 shell on the same domain,
run `./part1_control.sh --hardware preflight` and check for `success=True`.
Use `./part1_control.sh --hardware start` at the official start signal.

* **Automatic finish.** After the explorer's final sweep and frontier
  recheck, the recorder requests a stop. It waits for the explorer to
  acknowledge, measured standstill and fresh map localization before export.
* **Finish early.** Use `./part1_control.sh --hardware save` to leave time
  for localization. Save still requires measured standstill. It permits
  an unlocalized Dopey row with a blank pose at the deadline, which
  prevents automatic planning.
  The command waits for confirmation and reports a transfer failure separately
  from a successful local export.
* **Check the result.** Run `./part1_control.sh --hardware status` or read
  the run's `timing_summary.json`. The `edge_upload.state` field changes from
  `waiting` to `uploading` and then `uploaded` or `failed`. Only `uploaded`
  confirms a verified remote copy. Keep the launch up until you see the result.
* **Retry.** If the upload fails, check `edge_upload.error` and the SSH
  connection, then repeat Save. It reuses the original files. The uploader
  rejects changed files and conflicting copies for the same run ID. An
  upload attempt times out after 15 seconds. Repeating Save during transfer
  or after a confirmed upload does not start another transfer.

The [uploader](../src/edgeai_aruco/edgeai_aruco/stage1_upload.py) takes
`map.pgm`, `map.yaml`, `targets.csv` and `robots.csv` from the exact run's
`submission/` directory. It adds the exact start time in `started_ns`
and a sibling `frozen.sha256` for all five inputs. Images and logs stay local. Edge verifies the hashes in a temporary directory, then
publishes the whole run at `~/edgeai-stage1/incoming/<run_id>/`. The files
are under `robot1/`, with `started_ns` and `frozen.sha256` one level above. To check a receipt
on Edge, use the run ID from the reported destination.

```bash
cd "$HOME/edgeai-stage1/incoming/${RUN_ID:?set the uploaded run ID}/robot1" &&
  sha256sum -c ../frozen.sha256
```

Edge validates the combined submission before planning. Uploading this
input never starts robot motion. Omit `edge_ssh` to keep manual local export.
The upload option is available only in single-robot hardware mode.

### Standalone localization test without the parked worker

On each parked robot, use its assigned domain, measured TF frames and a
built workspace. Place the same map pair from Edge in one local directory
and set `MAP_YAML` to the absolute path of its `map.yaml`. Start with no
other localizer or SLAM process publishing `map → odom` for this robot.

```bash
export ROS_DOMAIN_ID="${ROBOT_DOMAIN:?set the assigned domain for this robot}"
EDGEAI_RUNTIME=hardware source ./setup_workspace.bash
ros2 launch edgeai_aruco part1_localization.launch.py \
  odom_frame:="${ODOM_FRAME:?set odometry frame}" base_frame:="${BASE_FRAME:?set base frame}" \
  map_yaml:="${MAP_YAML:?set absolute path to map.yaml}"
```

In another shell on that robot with the same ROS settings, check
`/part1_localization/scan_match` and `/part1_localization/amcl_pose`.
This standalone test uses the local map server and requires no network
access to Robot 1. The estimates stay local until a pose uplink is added.

The matcher waits for **20 m²** of known map by default. In a 3 × 3 m
practice arena, try `min_localization_area:=6.0` on each parked robot.
This only changes when matching starts. Check accuracy against measured
practice positions and leave ambiguous matches unresolved.

## Existing live option if Edge can run the full ROS workspace

The following is a separate configuration that uses a **live map** during
exploration. Run the entire Part 1 launch on Edge. This puts SLAM, the map
relays and recorder on Edge, with one ROS domain per robot. Running it on
Robot 1 would require Robot 1 to reach the parked domains. Verify DDS
connectivity and network isolation on site. Domain IDs alone do not enforce
network access restrictions.

Use the [stationary checks](final_competition_lab.md#a-stationary-checks) to
confirm each robot's assigned `ROS_DOMAIN_ID`, driver DDS settings, clocks,
LiDAR, odometry and measured TF frames. Edge must be able to discover the
drivers in each robot's domain. SSH connectivity alone cannot establish
that. Use the built team workspace in the following shells.

**On each parked robot**, set its own domain and measured frame names.
For example, Grumpy was assigned domain 5 in the December 8 guide.

```bash
export ROS_DOMAIN_ID=5  # Example for Grumpy only
EDGEAI_RUNTIME=hardware source ./setup_workspace.bash
ros2 launch edgeai_aruco part1_localization.launch.py \
  odom_frame:="${ODOM_FRAME:?set odometry frame}" base_frame:="${BASE_FRAME:?set base frame}"
```

**On Edge**, create `fleet.yaml` listing only the parked robots.
Dopey uses domain 3. Check the parked domains and replace the example
frame names with those verified on site.

```yaml
robot2: {domain_id: 5, odom_frame: odom, base_frame: base_link}
robot3: {domain_id: 0, odom_frame: odom, base_frame: base_link}
robot4: {domain_id: 2, odom_frame: odom, base_frame: base_link}
```

Set the explorer frames and the confirmed map origin in the organizer frame
as `[x_m, y_m, yaw_rad]`. Then launch from the workspace root on Edge.

```bash
./start_part1.sh --hardware robot_count:=4 hardware_fleet_file:="$PWD/fleet.yaml" \
  odom_frame:="${ODOM_FRAME:?}" base_frame:="${BASE_FRAME:?}" camera_frame:="${CAMERA_FRAME:?}" \
  organizer_frame:="${ORGANIZER_FRAME:?}" map_to_organizer:="${MAP_TO_ORGANIZER:?}"
```

In a second Edge shell with the same explorer domain and DDS settings, run
`./part1_control.sh --hardware preflight`. Confirm `success=True` and follow
the [Part 1 control sequence](../README.md#run-localization-on-each-robot)
at the official start signal. Edge relays its live map to each parked
domain on `/part1/shared_map`. Check `./part1_control.sh --hardware status`
for four `localized` entries. At the end of Part 1 run
`./part1_control.sh --hardware save` on Edge. Set `BUNDLE` to the printed
submission path and validate the snapshot locally on Edge.

```bash
PYTHONPATH=src/edgeai_rescue python3 -m edgeai_rescue.stage1_handoff "${BUNDLE:?}" --require-ready
```

## Optional offline test of a complete submission

The SSH example below checks an **already completed four-robot rehearsal
snapshot** on Edge. It cannot distribute the map or collect missing poses.
Skip this section when the recorder runs on Edge.

Use the organizer-provided team SSH login if it permits file transfer and
remote commands. Replace `team-edge` below with your SSH alias or
`user@host`. Use a team laptop with access to both machines if the recorder
cannot reach Edge. Keep personal keys off shared robots.

From the workspace root on the sending machine, run this in Bash. It installs
the [standalone Edge files](edge_runtime.files) in a new private directory
under the team account. The validator uses Python 3.11+ with NumPy and PyYAML.
It needs no ROS installation on Edge. If that directory already exists, check
the installed version before reusing it.

```bash
export EDGE=team-edge
(
  set -eo pipefail
  tar -czf - -T docs/edge_runtime.files | ssh "$EDGE" '
    set -e
    umask 077
    mkdir -p "$HOME/edgeai-stage1"
    cd "$HOME/edgeai-stage1"
    mkdir -p runs
    test ! -e src
    tar -xzf -
    PYTHONPATH=src/edgeai_rescue python3 -m edgeai_rescue.stage1_handoff --help
  '
)
```

Confirm that the validator prints its options before the rehearsal.

Define this Bash function in the sending shell with `EDGE` set as above.
It sends only the four exported files and a checksum manifest. Each upload
gets a fresh directory. It preserves any existing manifest and checks it
before sending. Record the path printed by Edge for this run.

```bash
send_stage1_to_edge() (
  set -euo pipefail
  cd "${1:?pass the run directory containing submission}/submission"
  if [[ ! -e ../frozen.sha256 ]]; then
    sha256sum map.pgm map.yaml targets.csv robots.csv > ../frozen.sha256
  fi
  sha256sum -c ../frozen.sha256
  tar -cf - -C .. frozen.sha256 submission/{map.pgm,map.yaml,targets.csv,robots.csv} |
    ssh "${EDGE:?set team SSH destination}" '
      set -e
      umask 077
      cd "$HOME/edgeai-stage1"
      dest=$(mktemp -d "$PWD/runs/receive.XXXXXXXX")
      tar -xf - -C "$dest"
      cd "$dest/submission"
      sha256sum -c ../frozen.sha256
      echo "Edge snapshot $PWD"
      PYTHONPATH="$HOME/edgeai-stage1/src/edgeai_rescue" \
        python3 -m edgeai_rescue.stage1_handoff "$PWD" --require-ready
    '
)
```

Set `RUN_DIR` to an existing rehearsal run directory containing `submission/`.
Run the following on the sending machine.

```bash
send_stage1_to_edge "${RUN_DIR:?set the rehearsal run directory}"
```

Expect four matching hashes on Edge and `"stage2_pose_ready": true`. Check
target IDs and the organizer transform separately. The validator does not
start Part 2. The [Edge launcher](../edge_node/README.md) prepares assignments for
the automatic upload workflow. Follow the [hardware launch procedure](../edge_node/PART2.md)
for execution after supervised checks.
