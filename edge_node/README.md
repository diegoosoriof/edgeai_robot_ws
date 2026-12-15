# Edge node

Run this folder from a full clone of the team repository. The launcher imports
the robot file format and planning code from `../src`. Edge needs Linux,
Bash, Python 3.10+, NumPy and PyYAML. It needs no ROS build or new network port.

For navigation and robot execution after the freeze, use the
[Part 2 launch and reservation procedure](PART2.md).

## Start on Edge

From the repository root, before Dopey begins exploring, run

```bash
cd edge_node
./start.sh self-test
./start.sh
```

**First run with no map is expected.** The self-test makes a sample map and
targets in a disposable directory. It exercises the real upload and map
download commands locally, simulates three stationary reports, verifies the
Part 2 download and plans one single and one cooperative rescue.
It never connects to a robot. Expect `PASS`. The second command waits for
one **new** upload. Leave it running until it prints the submission and plan.

If an older checkout prints `tar: robot1/map.pgm: Cannot open: Function not implemented`,
update the code on Edge and the four robots. Dopey supplies the live receiver
command over SSH. The updated transfers use Python's standard library for
archive I/O. There is no need to create files in the live inbox.

If the dependency check fails, install the two packages in this folder with

```bash
python3 -m venv .venv
.venv/bin/python -m pip install -r requirements.txt
./start.sh check
```

The launcher picks up `.venv` automatically. It can also use an existing Python
environment or the system Python. The `check` command verifies the local
tools and data directory. Test each robot's SSH connection separately.

## Connect the four robots

Use the same revision on all four robots and Edge. Rebuild the robot workspace
and verify the clocks, host key, TF frames and sensors using the
[robot runbook](../docs/part1_edge_setup.md). Use one approved team SSH
account for all four connections. Dopey never connects to Grumpy, Bashful or Happy.

The robot commands below run from the **repository root on each robot**.
Replace `team-edge` with the verified SSH alias or `user@host`. Set
`ODOM_FRAME` and `BASE_FRAME` from each robot's driver. The wrapper logs
in once through OpenSSH and keeps the connection open for that command.
Enter any password in the SSH prompt on the robot. Leave the sessions open.

| Robot | Command before exploration |
| --- | --- |
| Grumpy | `./edge_session.sh team-edge ./start_parked.sh robot2` |
| Bashful | `./edge_session.sh team-edge ./start_parked.sh robot3` |
| Happy | `./edge_session.sh team-edge ./start_parked.sh robot4` |

Wait for all three to print `Connected to Edge`. On Dopey also set the
measured camera frame and the confirmed transform for the competition.

```bash
./edge_session.sh team-edge ./start_part1.sh --hardware robot_count:=1 \
  odom_frame:="${ODOM_FRAME:?}" base_frame:="${BASE_FRAME:?}" camera_frame:="${CAMERA_FRAME:?}" \
  organizer_frame:="${ORGANIZER_FRAME:?}" map_to_organizer:="${MAP_TO_ORGANIZER:?}"
```

In a second Dopey shell, run `./part1_control.sh --hardware preflight`.
Follow the [supervised start and finish procedure](../docs/part1_edge_setup.md#automatic-upload-from-robot-1).
Leave enough time before the Part 1 deadline for localization. With password
login, a lost session requires a fresh wrapper login. For a parked robot that
rejoins late, append `--run-id RUN_ID` to its command.

## What happens automatically

1. Dopey stops, records its map pose and uploads its four files plus a
   checksummed start time. Keep Dopey stationary. Edge uses this measured
   pose from the map freeze and receives no continuous Dopey telemetry.
2. Each parked robot retrieves that map from Edge, localizes with LiDAR and
   AMCL and returns a report every second. Edge checks the map revision,
   robot, frame, timestamps and standstill. A parked observation over three
   seconds old, in the future or from another run cannot supply a pose.
3. When all four poses are present, Edge freezes one submission. It keeps
   the original map revision and records the later freeze time in the final
   map metadata. Later reports cannot change the frozen files.
4. Edge plans single and cooperative approaches on that map and exits.
   Review `skipped`, `excluded_robots` and `start_checks` in the proposal.
   The planner uses the workspace's Nav2 footprint and clearance settings.
   A route still requires live checks. The watcher stops here.
   [Part 2](PART2.md) uses a separate foreground command and requires
   an explicit operator start after all four agents report readiness.

By default, the data directory is `~/edgeai-stage1` under the login used by
the robots. If the team has a dedicated directory, set `EDGEAI_EDGE_ROOT`
to the same absolute Edge path in the watcher shell and all four robot
shells before launch. Use a private path without spaces.

| Relative path | Contents |
| --- | --- |
| `current` | Run ID of the most recent verified upload |
| `incoming/<run_id>/robot1/` | Original Dopey map, targets and pose |
| `incoming/<run_id>/poses/` | Latest reports for robots 2 through 4 |
| `runs/<run_id>/submission/` | Final `map.pgm`, `map.yaml`, `targets.csv`, `robots.csv` |
| `runs/<run_id>/plan.json` | Proposed goals, assignments and queues bound to the frozen submission |

## Resume or inspect a run

Run these commands from `edge_node/` on Edge.

| Situation | Command |
| --- | --- |
| Dopey has already uploaded | `./start.sh watch --current` |
| Resume one exact upload | `./start.sh watch --run-id RUN_ID` |
| Inspect poses or a frozen submission | `./start.sh status` |
| Freeze available data at the deadline, even with missing poses | `./start.sh freeze --run-id RUN_ID --allow-incomplete` |
| Retry planning after a ready freeze | `./start.sh plan --run-id RUN_ID` |

Replace `RUN_ID` with the ID from Dopey's receipt. The watcher doesn't know
the official deadline. Use the deadline command if localization is incomplete
at the cutoff. Missing poses stay blank, and an incomplete freeze blocks
automatic planning. The watcher ignores a previous run by default. Restart
it before a new exploration. A legacy upload without `started_ns` needs a
new run with the updated robot code.
