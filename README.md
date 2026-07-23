# Sprobat Greenhouse Demonstration

<table>
<tr>
<td align="center" width="33%">
  <b>Obstacle-Free Run</b><br><br>
  <a href="docs/obstacle_free.mp4">
    <img src="docs/obstacle_free.gif" height="250" alt="Obstacle-Free Run">
  </a><br>
  <!-- <sub><a href="docs/obstacle_free_h264.mp4">Watch original .mp4</a></sub> -->
</td>
<td align="center" width="33%">
  <b>Obstacle Recovery Run</b><br><br>
  <a href="docs/obstacle_run.mp4">
    <img src="docs/obstacle_run.gif" height="250" alt="Obstacle Recovery Run">
  </a><br>
  <!-- <sub><a href="docs/obstacle_run_h264.mp4">Watch original .mp4</a></sub> -->
</td>
<td align="center" width="33%">
  <b>CPU Usage</b><br><br>
  <img src="docs/cpu_usage.png" alt="CPU Usage" height="100%"><br>
</td>
</tr>
</table>

A small-scale reproduction of Sprobat's greenhouse navigation problem: a
TurtleBot3 drives a boustrophedon pattern through 3 parallel ~1 m "crop row"
corridors in Gazebo, using Nav2, with a mission node that reports progress
and skips a row instead of aborting the whole run if it's blocked.

**Stack:** ROS2 Humble, TurtleBot3 (Burger), Gazebo Classic, Nav2.

> **Honesty Note:** no Gazebo GUI was available while building and testing
> this (developed on macOS, no Linux machine on hand) - everything was
> verified headless, watching Nav2/TF/costmaps/the mission live through
> Foxglove (see "Viewing the sim") rather than Gazebo's own client. Treat the
> first bring-up as a real first run, and see "Troubleshooting" for the most
> likely snags.

## Repository Layout

```
.devcontainer/                  Dockerfile + devcontainer.json
src/sprobat_greenhouse/
  launch/
    greenhouse_bringup.launch.py   single launch file: world + robot + Nav2
    mission.launch.py              launches the mission node
  worlds/
    greenhouse.world               3-row Gazebo world
    obstacle_box.sdf               box spawned at runtime for the recovery test
  maps/
    greenhouse.yaml / .pgm         static map for AMCL (see "About the map")
  config/
    nav2_params.yaml               tuned costmaps/controller/BT
    waypoints.yaml                 boustrophedon row/waypoint plan
  sprobat_greenhouse/
    mission_node.py                the mission
    waypoint_loader.py             YAML -> waypoints (pure Python)
    world_markers.py               MarkerArray builders: walls / obstacles / footprint
    world_markers_node.py          publishes those on /greenhouse/markers for Foxglove's 3D panel
    obstacles.py                   shared obstacle-list parsing
  test/
    test_waypoint_loader.py        pure unit tests
    test_obstacles.py              pure unit tests (obstacle-list parsing)
    test_world_markers.py          pure unit tests (marker content/geometry)
    test_mission_node_unit.py      mission state-machine unit tests (mocked Nav2 client)
    test_mission_launch.py         launch_testing: boots the real node process
```

## Setup

1. Install [Docker](https://docs.docker.com/get-docker/) and the [VS Code Dev Containers extension](https://marketplace.visualstudio.com/items?itemName=ms-vscode-remote.remote-containers).
2. Open this folder in VS Code -> "Reopen in Container". First build installs TurtleBot3/Nav2/Gazebo/`foxglove_bridge`/`xvfb` and runs `colcon build`.

No host X server setup is needed -- `greenhouse_bringup.launch.py` owns its own internal virtual display (Xvfb) and renders everything headless. See "Viewing the sim" for how that's exposed to a browser tab.

## Build & Run

```bash
colcon build --symlink-install
source install/setup.bash
```

**1. Bring up the World, Robot and Nav2**

```bash
pkill -9 -f "gzserver|component_container|foxglove_bridge|robot_state_publisher|rviz2|spawn_entity|mission_node|world_markers_node|Xvfb|ros2 launch|ros2launch"
ros2 launch sprobat_greenhouse greenhouse_bringup.launch.py
```

Gazebo renders headless into its own internal virtual display; Nav2 comes up ~8 s later, once the robot has spawned, already localized (no manual "2D Pose Estimate" needed).

**Viewing the Sim** (one browser tab, no host X server, no VNC)

`foxglove_bridge` starts by default (`foxglove:=true`) on port `8765`. Open [app.foxglove.dev](https://app.foxglove.dev) -> "Open connection" -> `ws://localhost:8765`. Foxglove has no generic way to show Gazebo's own static world geometry, so `world_markers_node` (wired in by default) fills that gap: it publishes a `visualization_msgs/MarkerArray` on `/greenhouse/markers` with the greenhouse's walls, any runtime-spawned obstacle box(es), and the robot's real Nav2 footprint polygon, tracking `base_footprint` live. Add `/greenhouse/markers` to the 3D panel to see all three.

Port `8765` is exposed via `--network=host` in `devcontainer.json`. Where that isn't honored (e.g. Docker Desktop for Mac without host networking), VS Code's own port forwarding picks up the slack (check the **"PORTS"** tab).

**2. Run the Mission** (in a second terminal)

```bash
ros2 launch sprobat_greenhouse mission.launch.py
```

Watch progress either from the logs or the topic:

```bash
ros2 topic echo /mission/status
```

Per row: `NAVIGATING`/`RETRYING` per approach waypoint (preceded by `REORIENTING` whenever a turn is needed), `ROW_CHECK_CLEAR` once the proactive planner check passes at the row mouth, `NAVIGATING` again for the traverse, then `ROW_COMPLETE`. A blocked row instead reports `ROW_BLOCKED_SKIPPING` (proactive, never entered) or `ROW_FAILED_SKIPPING` plus a reactive `ROW_ESCAPED` (turns around and drives back out). The mission ends with `MISSION_COMPLETE note="rows_completed=... rows_failed=..."`.

**3. Recovery Test**

```bash
# explicit positions of obstacles ("x,y" pairs, row centrelines y=0.5/1.5/2.5):
ros2 launch sprobat_greenhouse greenhouse_bringup.launch.py obstacles:="1.0,0.5;6.0,1.5"
# once Gazebo/Nav2 are up (obstacle spawns ~20s in):
ros2 launch sprobat_greenhouse mission.launch.py
```

Expected: row 1 is skipped proactively, row 2 completes normally and row 3 fails after driving into it (the robot turns around and drives back out). The process never crashes or hangs.

**4. Tests**

```bash
colcon test --packages-select sprobat_greenhouse
colcon test-result --verbose
```

Runs all five test files (`test_mission_node_unit.py`'s mocked-Nav2-client state machine, `test_mission_launch.py`'s real process boot, and the three pure-logic suites). If `colcon test`/`pytest` isn't available, any of them can also be run directly, e.g. `python3 -m unittest test_mission_node_unit` from `src/sprobat_greenhouse/test/`.

## Tuning for 1m Rows (`config/nav2_params.yaml`)

- **footprint, not radius:** costmaps use TurtleBot3 Burger's actual footprint polygon instead of a padded circle (one of the biggest factors in whether a 1 m corridor is considered passable at all)
- **`inflation_radius` 0.55 -> 0.25, `cost_scaling_factor` -> 4.0**: at the default, inflation from both crop-row walls overlaps across the whole 1 m width and saturates the corridor to near-lethal cost (the direct cause of the robot refusing rows / hugging one wall in early passes)
- **controller: DWB -> Regulated Pure Pursuit.** DWB's sampled-trajectory scoring oscillated in a corridor only ~3x the robot's width; RPP tracks a single carrot point with built-in cost-regulated slow-down, smoother and cheaper here
- **finer local costmap resolution** (0.05 -> 0.025 m) so a 1 m corridor isn't represented by only ~20 cells across, which was stair-stepping the inflation gradient
- **tighter goal tolerance** (0.25 -> 0.12 m xy) so the robot stops centred at each row-end waypoint instead of skewed into the next manoeuvre.
- **velocity smoother capped at 0.18 m/s**, well under TurtleBot3's real limits, so it doesn't fight RPP's cost-regulated slow-down.

## Recovery design & trade-off

**Where it lives:** mission-node level (`mission_node.py`), on top of Nav2's own stock behaviour tree, left un-customized. Nav2's BT already tries clear-costmaps -> spin -> wait -> back-up before a goal is reported failed. On top of that, the mission node retries the same waypoint once (`row_retries`, default 1); if it still fails, it abandons the rest of that row, publishes `ROW_FAILED_SKIPPING`, and moves to the next row's entry.

**How the escape works:** a robot wedged mid-corridor can't turn around at the blockage or plan its way out with a forward-only controller. `back_out_of_row` turns the robot 180 degrees in place (Nav2's `Spin`) to face back toward the row mouth, then drives there forward with the same `NavigateToPose` + RPP that got it in (a route already proven clear moments ago). (An earlier version used `BackUp` instead; it aborted short of its target in a corridor this tight, since its collision check runs against the same inflated costmap that makes the corridor tight in the first place.)

**Why mission-level instead of a custom BT plugin:** my first attempt was actually a custom `default_nav_to_pose_bt_xml` - I wanted to catch the exact moment Nav2's own recovery gives up on the corridor and starts turning the robot around. I went through a few different trees and never got one that actually worked: whatever caught "the robot is now turning around mid-row" also had to stay completely quiet during ordinary driving, and in a corridor this narrow the robot is always close to a wall on one side or the other, so a tree tuned to react to that ended up firing during normal path-following too, not just on a real blockage. After a few dead ends I gave up on the BT-XML route and moved the check into `mission_node.py` instead: it watches the goal's own feedback for the robot's heading swinging away from the direction it was told to drive, which only happens once Nav2's recovery has actually taken over (not during a normal straight drive). It's plain Python, so I could test it without a running Nav2 stack, and it doesn't touch the BT at all, so the BT stays reusable for other missions. The trade-off is coarser granularity: it only reacts once a goal is already failing, not the instant something looks wrong mid-row.

If a requirement changed to "recover *within* a row instead of only at its ends" (e.g. detour around a mid-corridor blockage), that would push the logic into a custom BT recovery node or a costmap-based local re-route, since mid-row recovery needs the planner's spatial reasoning, not just mission bookkeeping.

## Bonus: ros2_control awareness

`ros2_control` sits between Nav2, the mission node and the wheels as a hardware-abstraction layer: `controller_manager` loads a controller (e.g. `diff_drive_controller`) that talks only to an abstract `hardware_interface::SystemInterface` - a plugin exposing `read()`/`write()` for joint commands and states. In simulation that plugin is `gazebo_ros2_control/GazeboSystem`, forwarding to Gazebo's own joints; on real hardware it would be a custom plugin talking to motor drivers over serial/CAN/etc.

The hard part in a real swap is almost entirely in `read()`(returning trustworthy encoder feedback is a hardware-specific problem), and the rest is largely mechanical once that exists.

## Limitations

- No real Gazebo window was used to check this - I watched it run through Foxglove (a browser-based dashboard) and the logs instead, since I built this without a Linux machine.
- The map is hand-drawn, not scanned. It matches this exact greenhouse layout, but it doesn't have any of the imperfections a real sensor scan would have.
- Catching the moment Nav2's own recovery decides a row is blocked and starts turning the robot around was the hardest part of this whole project. I first tried solving it with a custom BT tree, but never got one that worked: it also had to stay quiet during ordinary driving, where the robot is constantly close to a wall in a 1 m row, not just react to an actual blockage. It ended up living in `mission_node.py` instead, watching the goal's own heading feedback - works for this use case, but it is probably not applicable universally.