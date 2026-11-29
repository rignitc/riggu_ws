# riggu_navigation

Mapping, localisation, and Nav2 for riggu. Runs on the Pi next to `riggu_bringup`, which owns `odom → base_footprint` (EKF); these launches add `map → odom`.

| File | Purpose |
|---|---|
| `launch/slam.launch.py` | slam_toolbox online async under `lifecycle_manager_slam` → `/map`, `map → odom`. Args: `use_sim_time`, `slam_config`, `robot_config`, `rviz` (`false`) |
| `launch/localization.launch.py` | map_server + AMCL under `lifecycle_manager_localization` → `/map`, `/amcl_pose`, `/particle_cloud`, `map → odom`. Args: `map` (**required**, `.yaml`), `use_sim_time`, `params_file`, `robot_config`, `rviz` (`false`) |
| `launch/navigation.launch.py` | Localisation (`slam:=false`, includes `localization.launch.py`, `map:=` **required**) or SLAM (`slam:=true`, includes `slam.launch.py`) + `controller_server`, `planner_server`, `smoother_server`, `behavior_server`, `bt_navigator`, `waypoint_follower`, `velocity_smoother` under `lifecycle_manager_navigation`. Args: `map`, `slam`, `use_sim_time`, `params_file`, `robot_config`, `rviz` (`false`) |
| `scripts/waypoints.py` | `ros2 run riggu_navigation waypoints <file.yaml> [--loop] [--localizer slam_toolbox]`: a YAML list of `[x, y, yaw]` through `/follow_waypoints`, once or looped. Waits for Nav2 and an AMCL pose (never sets one). Missed waypoints are logged; exit 0 only if a lap reached all |
| `config/waypoints_house.yaml` | Sim tour: spawn room → west room → north-west room → spawn, through both doors |
| `config/slam_toolbox.yaml` | Jazzy online-async defaults; 5 cm, `base_footprint`, map update 2 s, interactive mode off |
| `config/nav2_params.yaml` | `map_server`, `amcl` (DifferentialMotionModel, likelihood field, 60 beams, 500–2000 particles); Smac 2D planner; MPPI DiffDrive (20 Hz, 1000 × 40 steps, footprint-aware `CostCritic`); default BTs (replanning + recoveries); behaviours; waypoint follower; velocity smoother (open loop, 20 Hz); local (3 × 3 m, odom, 5 Hz) and global (map, static + obstacle) costmaps, inflation 0.55 m |
| `maps/house.{yaml,pgm}` | Sim reference map of `riggu_gazebo/worlds/house.sdf`. Map origin = sim spawn (world `2.5 -1.5`, yaw 0). Real maps live in `~/riggu_maps` on the Pi |
| `rviz/mapping.rviz`, `rviz/navigation.rviz` | Fixed frame `map`: map, scan, model, TF; navigation adds AMCL particles/pose, costmaps, plan, footprint, collision-monitor polygons, 2D Pose Estimate, Goal Pose and the **Navigation 2** panel (waypoint / through-poses mode) |
| `test/test_navigation_config.py` | pytest: frames, resolution, motion model, launch laser range, reference map; Nav2 plugins, frames, limits and footprint from `robot.yaml`, cmd_vel wiring, `map:=` required |
| `test/test_waypoints.py` | pytest: waypoint file parsing, args; the sim tour has ≥ 0.3 m clearance on `maps/house` |
| `test/test_slam_mock.py`, `test/test_localization_mock.py` | launch_test on `mode:=mock` with a synthetic `/scan`: slam_toolbox maps a box room; AMCL converges on the reference map from a 36 cm / 10° guess (no-motion updates). `ROS_DOMAIN_ID` 88/89 |
| `test/test_navigation_mock.py` | launch_test, `mode:=mock imu:=false` + `navigation.launch.py` on the house map, `/scan` raycast from the robot's odometry: `NavigateToPose` succeeds within 0.2 m, and a pad command on `/cmd_vel_joy` replaces Nav2's on `/cmd_vel_mux` mid-goal. `ROS_DOMAIN_ID` 90 |

- **Laser range** (`min/max_laser_range`, `laser_min/max_range`) comes from `riggu_description/config/robot.yaml` (`lidar.range_*`, C1 0.05–12 m), set by the launches.
- **Initial pose:** AMCL starts without one (`set_initial_pose: false`). Give it with RViz *2D Pose Estimate* (or `/initialpose`), then drive a metre or so: AMCL updates every 0.25 m / 0.2 rad.
- **Saving:** `scripts/save_map.sh <name>` writes `<name>.yaml/.pgm` (map_saver) and `<name>.posegraph/.data` (slam_toolbox, to continue mapping later) to `${RIGGU_MAP_DIR:-~/riggu_maps}`. Run it on the machine running slam_toolbox.
- **Set by the launch from `robot.yaml`**, never in `nav2_params.yaml`: costmap `footprint` (chassis + wheels, `riggu_description.robot`), scan `obstacle/raytrace_min_range` (`lidar.range_min`), MPPI `vx_max`, `wz_max`, `ax_max`, `ax_min`, `az_max` and velocity smoother limits (`limits.*`: 0.5 m/s, 2.0 rad/s). MPPI reverses at most 0.25 m/s.
- **cmd_vel:** `controller_server`/`behavior_server` → `/cmd_vel_nav_raw` → `velocity_smoother` → `/cmd_vel_nav` → `twist_mux` (the pad, priority 100, beats Nav2, 10) → `collision_monitor` → `/cmd_vel_safe` (see `riggu_bringup`). Releasing the pad hands control back to Nav2 mid-goal.
- **Startup:** the global costmap waits up to 600 s for `map → odom`, i.e. for a 2D Pose Estimate; Nav2 is active once it has one. Past 600 s (e.g. no scans) the bring-up fails: restart the launch.
- **Lifecycle:** no bonds (`bond_timeout: 0`, nodes `bond_heartbeat_period: 0`): 10 Hz heartbeats from every bond took the Pi from 18 % to 50 % CPU idle. A dead node's command stream stops, and twist_mux / the drive time out to zero.
- **BT server timeout** 200 ms (`default_server_timeout`; Nav2's 20 ms aborted goals on the Pi over zenoh).
- **Pi (2026-11-29):** idle CPU 18 % (AMCL + Nav2) / 22 % (SLAM + Nav2) of 4 cores, with riggu-base; MPPI holds 20 Hz. Room goals cruise at ~0.23 m/s (MPPI), under the 0.5 m/s limit.
- **Low obstacles:** the C1 scans one plane ~14 cm up; anything lower (or matte black, glass) is invisible to the costmaps and the collision monitor.

Tuning: [docs/TUNING.md](../../docs/TUNING.md#nav2). Troubleshooting: [docs/TROUBLESHOOTING.md](../../docs/TROUBLESHOOTING.md#navigation).

## Sim

```bash
ros2 launch riggu_gazebo sim.launch.py rviz:=false
ros2 launch riggu_navigation slam.launch.py use_sim_time:=true rviz:=true
ros2 run teleop_twist_keyboard teleop_twist_keyboard --ros-args \
  -p stamped:=true -p frame_id:=base_footprint -p use_sim_time:=true -r cmd_vel:=/cmd_vel_key   # = riggu teleop
scripts/save_map.sh --dir /tmp house

ros2 launch riggu_navigation localization.launch.py use_sim_time:=true rviz:=true \
  map:=$(ros2 pkg prefix riggu_navigation)/share/riggu_navigation/maps/house.yaml

# Nav2 (instead of the localization launch): 2D Pose Estimate at the spawn, then Goal Pose
ros2 launch riggu_navigation navigation.launch.py use_sim_time:=true rviz:=true \
  map:=$(ros2 pkg prefix riggu_navigation)/share/riggu_navigation/maps/house.yaml
ros2 run riggu_navigation waypoints \
  $(ros2 pkg prefix riggu_navigation)/share/riggu_navigation/config/waypoints_house.yaml \
  --ros-args -p use_sim_time:=true
ros2 launch riggu_navigation navigation.launch.py use_sim_time:=true rviz:=true slam:=true
```

## Real robot

`riggu-base` must be running (lidar, EKF, pad). Drive with the pad.

```bash
# Pi (source scripts/env.sh robot)
ros2 launch riggu_navigation slam.launch.py
scripts/save_map.sh <name>                      # -> ~/riggu_maps/<name>.*
ros2 launch riggu_navigation localization.launch.py map:=$HOME/riggu_maps/<name>.yaml
ros2 launch riggu_navigation navigation.launch.py map:=$HOME/riggu_maps/<name>.yaml   # Nav2; arm with the pad
# from a script/ssh, start it with setsid (a background job ignores SIGINT) and stop it
# with SIGTERM; a node stuck in shutdown may need SIGKILL
ros2 run riggu_navigation waypoints ~/riggu_maps/<tour>.yaml [--loop]

# Laptop, in the container (source scripts/env.sh remote)
rviz2 -d "$(ros2 pkg prefix riggu_navigation)/share/riggu_navigation/rviz/mapping.rviz"
rviz2 -d "$(ros2 pkg prefix riggu_navigation)/share/riggu_navigation/rviz/navigation.rviz"
```
