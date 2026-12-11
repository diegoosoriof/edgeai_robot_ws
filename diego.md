# Diego's Part 2 multi-agent notes

Part 2 now runs an autonomous four-robot rescue through the existing mission
executor and Nav2 stack. This is the normal Part 2 launch, not a separate demo.

## What changed

- **Fleet startup.** On the shared arena, four robots line up in the bottom-left
  strip facing north. The executor assigns one robot to S1 and two to C1.
  The C1 team can approach staging poses while S1 is active. The original
  fixed two-robot mission and the LLM-guided mode remain available.
- **Right of way.** The coordinator assigns a starting rank from the configured
  robot order. It reserves a short chain of rectangles along each route rather
  than reserving the whole route. A robot stops without turning if any rectangle
  in its requested chain overlaps another robot's body or a higher-ranked grant.
  RViz omits the conflicting rectangle and everything after it.
- **Waiting and recovery.** The robot resumes at its current waypoint on the
  same route after three clear updates. Fresh wheel odometry must confirm both
  robots are stopped before a priority swap. A swap cannot let a robot drive
  into an occupied corridor. Optional staging failures no longer discard a
  teammate's route, and the scheduler prefers robot/slot pairs with fewer
  failed approaches when it reallocates a rescue.
- **Navigation.** Hybrid A* can plan reverse maneuvers when a robot needs to
  get clear of a tight start or corner. Reservation rectangles follow the
  robot's heading, including in reverse. The default cruise speed is
  0.45 m/s, down from 0.60 m/s.

## Run it

From the workspace root, after building with the [workspace setup](README.md#install-and-build):

| What to run | Command |
| --- | --- |
| Standard four-robot mission with RViz | `./start_part2.sh` |
| Generate a different arena with a repeatable seed | `./start_part2.sh scenario_seed:=301 num_robots:=4` |
| Run without the RViz window | `./start_part2.sh enable_rviz:=false` |
| Original fixed-pair mission | `./start_part2.sh num_robots:=2` |

Seeded runs generate a Gazebo world, matching map, target locations, and robot
starts. The seed reproduces the layout, not the exact trajectories or timing.
For LLM mode and other launch options, see the [Part 2 package guide](src/edgeai_rescue/README.md).

## Tune driving and traffic

Edit [mission.yaml](src/edgeai_rescue/config/mission.yaml) and restart Part 2.
Planner and controller internals are in [nav2.yaml](src/edgeai_rescue/config/nav2.yaml).

| Setting | What it controls |
| --- | --- |
| `navigation.cruise_speed` | Path-following cruise speed on clear stretches, in m/s. `executor.nominal_speed` only affects travel-time estimates. |
| `traffic.priority_order` | Initial rank, highest priority first. |
| `traffic.lookahead` | How far ahead along the path to check, in metres. A longer lookahead makes robots wait earlier. |
| `traffic.spacing` | Maximum distance between reservation rectangles. Smaller spacing means more rectangles along curves. |
| `traffic.footprint_margin`, `front_margin`, `rear_margin` | Extra width on each side and extra length at the nose and tail, in metres. |
| `traffic.stall_seconds`, `body_swap_seconds`, `swap_lookahead` | Standstill delays before a swap, and how much of the escape to check against the live costmap. The full requested chain still has to clear robot bodies and higher grants. |

## See why a robot stopped

In RViz, turn on **Reservation rectangles (debug)**. Green boxes are granted
to a moving robot. Orange boxes are the clear prefix of a waiting robot's
request; the dark-orange outline marks its body. The text label shows the
current rank and blocker.

```bash
source setup_workspace.bash
ros2 topic echo /rescue/traffic
ros2 topic echo /rescue/progress
```

In the traffic report, `yielding` means a higher-priority grant blocks the route;
`blocked` means a robot body is in the requested chain. `clearing` means the
coordinator is confirming that the corridor stays clear. If a parked robot's
body blocks the only route, changing priority alone will not move it.

## Verify the changes

```bash
source setup_workspace.bash
python -m pytest -q src/edgeai_rescue/test src/edgeai_aruco/test \
  src/edgeai_robot_description/test/test_rescue_arena.py
colcon test --packages-select edgeai_traffic_bt
colcon test-result --verbose
EDGEAI_TRAFFIC_GAZEBO_TEST=1 python -m pytest -q src/edgeai_rescue/test/test_traffic_gazebo.py
python scripts/test_part2_scenarios.py --seeds 301 306 --repeats 2
```

Individual runs write traffic and rescue evidence under `runs/part2/`.
The seeded batch writes `results.json` with per-trial logs and generated
layouts under `runs/part2_scenarios/`. Footprint overlap checks use localized
poses; they are not Gazebo contact measurements or real-robot validation.
