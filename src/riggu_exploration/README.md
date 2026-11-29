# riggu_exploration

Autonomous exploration: a frontier explorer (C++) drives Nav2 while slam_toolbox maps, then returns to its start pose and saves the map. Runs on the Pi next to `riggu_bringup`; never arms.

| File | Purpose |
|---|---|
| `launch/explore.launch.py` | `riggu_navigation/navigation.launch.py slam:=true` + `map_saver` (under `lifecycle_manager_exploration`, no bond) + `explorer`. Args: `use_sim_time`, `params_file`, `joy_config`, `nav_params_file`, `robot_config`, `max_radius`, `bounds_file`, `map_name`, `map_dir`, `time_limit` (empty = yaml), `rviz` (`false`) |
| `config/explorer.yaml` | Every explorer parameter (frames, topics, search sizes, timeouts, bounds, saving, arming). Pad combo: `riggu_teleop/config/joy_generic.yaml` `explorer` |
| `src/frontier.cpp`, `include/riggu_exploration/frontier.hpp` | `frontier_core`, no ROS: frontier clusters, wavefront, scoring, bounds, blacklist, hold-toggle |
| `src/explorer_node.cpp` | `explorer` node: the state machine and ROS wiring |
| `rviz/exploration.rviz` | Map, scan, model, global costmap, plan, footprint, frontier markers |
| `test/test_frontier.cpp` | gtest: detection/clustering, minimum size, wavefront (walls, unknown, escaping inflation), scoring, blacklist, bounds, hold-toggle |
| `test/test_exploration_config.py` | pytest: yaml keys = node parameters, safety defaults, sizes vs the costmap, launch wiring and overrides |
| `test/test_explore_mock.py` | launch_test, `mode:=mock imu:=false`, `/scan` raycast (numpy, 400 beams) on `riggu_navigation/maps/house`: pad start, disarm stop, refusal while disarmed, then a run bounded to the spawn room (`bounds_file` polygon): done, home within 0.3 m facing the start heading, map + pose graph saved, ≥ 90 % of the room's reference free cells. ~2 min. `ROS_DOMAIN_ID` 91 |

**Algorithm** (every `replan_period`, 2 s, and after each goal)
1. Frontiers: free `/map` cells (< `occupied_threshold`) with an unknown 4-neighbour, inside the bounds and outside the blacklist, clustered 8-connected; clusters under `min_frontier_size` (0.3 m) are dropped.
2. Wavefront: Dijkstra from the robot over `/global_costmap/costmap_raw` through known cells under `max_cost`. The launch sets it to the inflation cost at the padded footprint's circumscribed radius (robot.yaml + nav2 `cost_scaling_factor`; ~99 on riggu): with the axle at the front, Nav2's inscribed radius is 7.5 cm, so its 253 would allow goals the footprint can't reach. A robot inside that band escapes through non-lethal cells, at most `escape_distance` (0.5 m); goal cells are always below `max_cost`.
3. Per frontier, the goal is the reachable cell within `goal_search_radius` (0.3 m) of it nearest the robot, heading along the approach (the C1 sees all around; no turn on the spot at the goal). Only the return goal uses a set heading: the one the robot started with. Score = travel distance − `size_weight` · size; lowest wins.
4. The current goal is kept while its frontier exists and nothing beats it by `switch_margin` (1 m). A goal that fails, is reached, or makes no `progress_distance` in `progress_timeout` is blacklisted (`blacklist_radius`, 0.5 m).
5. Finished when nothing reachable is left for `no_frontier_confirmations` replans, or after `time_limit` (1200 s): return to the start position and heading (`return_to_start`, up to `return_attempts` Nav2 goals), then save, also if the return fails.

**Interfaces**

| Name | Type | |
|---|---|---|
| `/explorer/state` | `std_msgs/String`, transient local | `idle`, `exploring`, `returning`, `saving`, `done` |
| `/explorer/saved_map` | `std_msgs/String`, transient local | Base path of the last saved map (`<dir>/<name>`, no extension) |
| `/explorer/frontiers` | `visualization_msgs/MarkerArray` | Frontiers (green: next, orange: others, grey: unreachable), blacklist spheres, goal, bounds |
| `/explorer/start`, `/explorer/stop` | `std_srvs/Trigger` | Start refused unless armed, Nav2 is up and the robot pose is known |
| uses `navigate_to_pose`, `/controller_manager/list_controllers` (2 Hz), `/map_saver/save_map`, `/slam_toolbox/serialize_map`, `/joy`, `/estop` | | |

**Safety**
- Start needs `diff_drive_controller` active (`require_armed`). Disarm (Back), `/estop` true (B) or the pad combo again stops it and cancels the goal; a manual stop neither returns nor saves (`scripts/save_map.sh` still works).
- Motion goes only through Nav2: velocity smoother → twist_mux (the pad wins) → collision monitor.
- `max_radius` (from the start pose) and `bounds_file` (YAML `[[x, y], ...]` or `polygon: [...]`, map frame) drop frontiers outside them; set them on the real robot (stairs, open doors). The C1 can't see below ~14 cm: supervise with the pad in hand.

**Sim (Gazebo house, 2026-11-29, 3 runs):** the whole house in 4–7 min, 96–98 % of the reference map's free cells, back within 0.11 m of the start. The map is self-consistent to ≤ 8 cm; once, the whole SLAM frame came out rotated 1.5° from the world (start heading).

**Saving:** `<map_dir>/<map_name>.{yaml,pgm}` (map_saver, trinary, free 0.25 / occupied 0.65 = `save_map.sh`) and `.{posegraph,data}` (slam_toolbox). `map_dir` defaults to `$RIGGU_MAP_DIR` or `~/riggu_maps`, `map_name` to `explore_<YYYYmmdd_HHMMSS>`; an existing name gets `_2`, `_3`, ….

Tuning: [docs/TUNING.md](../../docs/TUNING.md#exploration). Troubleshooting: [docs/TROUBLESHOOTING.md](../../docs/TROUBLESHOOTING.md#navigation).

## Sim

```bash
riggu sim                          # terminal 1
riggu explore [--max-radius R]     # terminal 2: Nav2 + SLAM + explorer + RViz; saves into maps/
riggu explore start                # terminal 3 (or ros2 service call /explorer/start std_srvs/srv/Trigger)
riggu explore stop
```

## Real robot

`riggu-base` running. From the laptop: `riggu robot explore [--max-radius 4] [--name room2]` (asks y/N, tmux on the Pi), `riggu robot rviz explore`. Arm (LB + Start), then hold LB + Y for 1 s to start; LB + Y again, Back or B stops it. `riggu robot stop` ends the launch. On the Pi directly:

```bash
ros2 launch riggu_exploration explore.launch.py max_radius:=4.0 map_name:=room2
```
