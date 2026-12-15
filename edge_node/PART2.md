# Part 2 on Edge and the four robots

Edge assigns targets, arbitrates path reservations and records progress. Each
robot runs its own AMCL, Nav2, collision monitor and command watchdog. The
only inter-machine connections for this path are the four robot-initiated SSH
sessions to Edge. No robot needs another robot's IP address. The organizer's
odometry receiver and PING/STOP tunnels remain separate.

## 1. Prepare before the official signal

Use the same checkout on all machines. Follow the [Part 1 procedure](README.md)
through the four-robot freeze. Record the exact run ID printed by Dopey and
check it on Edge. Keep all robots in place.

On **Edge**, from the repository root, run

```bash
export RUN_ID="$(cat "${EDGEAI_EDGE_ROOT:-$HOME/edgeai-stage1}/current")"
./edge_node/start.sh status --run-id "$RUN_ID"
```

Check `frozen` and `ready` are true, the frame is `map`, and the four poses,
targets and organizer transform match the observed run. Dopey's original
one-row upload alone cannot arm the fleet. If the automatic watcher was
started late, run `./edge_node/start.sh watch --current` to finish the handoff.

After the freeze, close the Part 1 explorer and parked launches with Ctrl+C.
Leave the organizer's hardware drivers running. Confirm the old Nav2, AMCL
and SLAM publishers have stopped. The Part 2 launcher creates a fresh local
stack and seeds AMCL from each retained pose. Never run both stages'
controllers simultaneously.

On each **robot**, build the revision before the rehearsal. Use the existing
workspace setup and include the reservation plugin.

```bash
pixi run colcon build --symlink-install --packages-up-to edgeai_rescue
```

Confirm the physical stop procedure, command ownership, motor watchdog,
speed limits, driver Twist type, actual body dimensions, measured TF frames,
scan and odometry topics with the floor team. The local stack assumes a
differential drive, an unstamped Twist, a 0.43 × 0.35 m footprint and a base
frame at its control reference. The configured limits are 0.20 m/s forward,
0.15 m/s reverse and 0.60 rad/s. These are software settings. Verify them
on site before any motion. Synchronize clocks and verify the host key and
SSH login from every robot.

Keep the [verified driver gain](../docs/four_robot_start.md#2-bring-up-and-check-each-robot-while-stopped)
in each robot's team shell. The default `EDGEAI_CMD_VEL_GAIN=10` matches the
repository adapter. Use `EDGEAI_CMD_VEL_GAIN=1` only for a confirmed standard
Twist driver. The agent checks speed, localization and reservations in SI
units before dividing the outgoing Twist by the configured gain. Confirm the
active driver independently on each machine before enabling motion.

## 2. Open the disarmed Edge console

Keep this foreground terminal open on **Edge**.

```bash
./edge_node/start.sh part2 --run-id "$RUN_ID"
```

The draft time limit is 480 seconds. If the organizer specifies a different
limit, set `--duration SECONDS` at launch. Timing starts when the console
accepts the official start command. Starting Edge or connecting a robot
does not release any movement.

## 3. Connect each robot

In each robot's workspace, set `RUN_ID` to the exact ID above. Set
`ODOM_FRAME` and `BASE_FRAME` from its live TF tree. Use the same team
account and optional `EDGEAI_EDGE_ROOT` as in Part 1. Replace `team-edge`
with the verified team SSH destination. Run **only the matching row**.

| Robot | ROS domain | Command |
| --- | ---: | --- |
| Dopey | 3 | `./edge_session.sh team-edge ./start_part2_robot.sh robot1 --run-id "$RUN_ID"` |
| Grumpy | 5 | `./edge_session.sh team-edge ./start_part2_robot.sh robot2 --run-id "$RUN_ID"` |
| Bashful | 0 | `./edge_session.sh team-edge ./start_part2_robot.sh robot3 --run-id "$RUN_ID"` |
| Happy | 2 | `./edge_session.sh team-edge ./start_part2_robot.sh robot4 --run-id "$RUN_ID"` |

The wrapper signs in once through OpenSSH. For existing noninteractive
access, use `EDGE_SSH=team-edge ./start_part2_robot.sh robot1 --run-id "$RUN_ID"`
on Dopey and select the corresponding ID elsewhere. The default topics
are `/lidar/scan`, `/odom` and `/cmd_vel`. Use `--scan-topic`, `--odom-topic`
or `--cmd-vel-topic` for verified driver differences.

Each agent verifies all four files, the live map and the map revision. The
SSH session binds its robot ID, run, map and four-file manifest to the Edge
console. The console rejects duplicate or late connections. A robot must
have fresh localization, odometry and LiDAR, active Nav2, no outstanding
goal and at least 0.5 seconds of measured standstill. A start discrepancy
above 0.20 m or 0.35 rad prevents arming. Investigate the robot's diagnostic
line and verify the run, clocks and localization if it stays unready.

## 4. Start and monitor

**Motion can begin at the following step.** Only at the official signal
and after supervised hardware acceptance, enter the current `START` code
printed by the Edge console. It changes whenever pre-start readiness is lost.

Edge recalculates the plan from the retained map, target list and live
poses. It ignores manual edits to the preview plan. Goals include approach
poses and unique IDs. Idle robots remain occupied space. A failed navigation
action currently ends the fleet session, so investigate failed routes and
localization before another authorized run.

* Nav2 advertises its planned path before following it. Edge uses the same
  [spatial reservation policy](../src/edgeai_rescue/edgeai_rescue/traffic.py)
  as the simulator. The hardware profile checks a 0.60 m lookahead at 0.10 m
  spacing with a 0.08 m margin around the body. Edge includes the current
  bodies, granted corridors and unexpired previous grants.
* A waiting robot pauses path following. A grant names a specific route and
  waypoint cursor. A replacement path requires a new grant. Priority changes
  require measured standstill and fresh local costmap clearance. Missing,
  stale, blocked or unknown clearance prevents that exchange.
* A robot's own footprint may appear in Dopey's scan. Nav2 clears beneath
  the robot polygon in its working static layer while the live obstacle
  layer, collision monitor and original map remain in place.
* Each robot reports action state and measured pose and motion. Edge requires
  a successful action and 10 continuous stationary seconds inside 0.50 m
  for a single rescue, or overlapping 10 seconds for both assigned robots
  inside 0.70 m for a cooperative rescue. Motion or an interrupted observation
  resets an unfinished hold. Finished tasks retain credit during robot reuse.

## 5. Stop and retain evidence

Type `STOP` or press Ctrl+C in the Edge console for a routine stop. A
robot can also trigger the local `/rescue/stop` service of type
`std_srvs/srv/Trigger`. Loss of a robot during execution ends the fleet
session. The agent closes its command gate, publishes zero and requests
Nav2 cancellation on lost readiness or an expired command lease (0.4 s).
A denied route pauses path following without canceling the high-level goal.
A new session needs a new explicit start. For an emergency use the on-site
physical stop procedure immediately. A software watchdog cannot guarantee
a physical stopping distance or handle a stopped computer on its own.

On Edge, look under
`~/edgeai-stage1/runs/<run_id>/part2/<session_id>/`. The console prints the
exact path. The directory includes the active `plan.json`, measured feedback
and grants in `events.jsonl`, the termination reason in `summary.json` and a
separate `submission/` containing `task_allocation.csv`, `rescue_results.csv`
and `robots.csv`. The CSVs follow the draft contents. Column names and
stationarity tolerances still need organizer confirmation. Final poses reflect
the latest valid observations at cutoff. Check actual standstill separately.
A disconnected robot has blank coordinates if its state is unavailable.
The original Part 1 submission remains unchanged.
