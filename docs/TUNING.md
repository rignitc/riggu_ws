# Tuning notes

Where each knob lives, what it was set from, and how to re-check it. Physical values live in `src/riggu_description/config/robot.yaml` as `{value, source, note}`; launches read them, so a change needs a relaunch (`sudo systemctl restart riggu-base` on the Pi), not a rebuild (`--symlink-install`).

## Wheels and odometry

| Knob | Where | Current | How |
|---|---|---|---|
| `wheel.radius`, `wheel.separation` | `robot.yaml` | 0.06374 m, 0.3853 m (calibrated 2026-11-28) | `ros2 run riggu_bringup calibrate_wheels straight 2.0`, then `turns 10` (radius first; see `riggu_bringup/README.md`). Target < 2 % error |
| `limits.max_*` | `robot.yaml` | 0.5 m/s, 2.0 rad/s, 1.0 m/s², 3.0 rad/s² | One source for `diff_drive_controller`, MPPI, the velocity smoother and the collision monitor's stop distances |
| `cmd_vel_timeout` | `riggu_bringup/config/controllers.yaml` | 0.5 s | Uses the twist stamp: the commanding host's clock must be in sync |
| Encoder counts | DriveLink board | 7385 / wheel rev | `drivelink-cli`; not a ROS parameter |

Check: `ros2 run riggu_bringup odom_check`: Enter on a floor mark, drive a square or N spins back onto it, Enter. It reports per-source position and yaw residuals.

## EKF and IMU

| Knob | Where | Current | Notes |
|---|---|---|---|
| Heading source | `bringup.launch.py use_imu_orientation:=false\|true` | `false` (gyro only) | Magnetometer heading drifted 3–6° on straights near the motors |
| Gyro scale | `robot.yaml` `imu.gyro_z_scale`, applied by `riggu_bringup/imu_scale` (`/imu` → `/imu/corrected`) | 1.032 (BNO055 reads 3.2 % fast) | Stop-gap until [drivelink_v2#136](https://github.com/taruntom1/drivelink_v2/issues/136). Re-measure: N spins on a mark with `odom_check`, which prints the implied scale |
| IMU mount | `robot.yaml` `imu.yaw` | π (chip yawed 180°) | Check by hand: tilt nose-up, `ros2 topic echo /imu` |
| Inputs | `riggu_bringup/config/ekf.yaml` (+ `ekf_gyro_only.yaml`) | `/wheel/twist` vx, vy (= 0), vyaw; `/imu/corrected` vyaw (+ yaw) | `/wheel/twist` comes from encoder positions, so it keeps flowing while disarmed |

## Collision monitor

`riggu_bringup/config/collision_monitor.yaml`; the launch builds the polygon points (`monitor_polygons()`).

| Knob | Current | Effect |
|---|---|---|
| Speed bins (`linear_min/max`) | turn ±0.02; forward/backward 0–0.15, 0.15–0.3, 0.3+ m/s | Each bin's zone covers the stopping distance at its top speed |
| `riggu_footprint.latency` | 0.35 s | Stop distance `v·latency + v²/2a`: 0.30 m at 0.5 m/s, 0.06 m at ≤ 0.15 m/s |
| `riggu_footprint.margin` | 0.03 m | Around the chassis and wheels, every polygon. In-place turns check only this |
| `slowdown_ahead` / `slowdown_side` | 0.25 / 0.05 m | Slowdown (50 %) zone beyond the stop zone |
| `source_timeout` | 1.0 s | A stale `/scan` stops the robot |

Check in RViz (`navigation.rviz` shows `/collision_monitor_{stop,slowdown}`) and on `/collision_monitor_state`. After raising MPPI's cruise speed, re-test the full-speed stop on the robot and raise `latency` if it overshoots.

## Nav2

`riggu_navigation/config/nav2_params.yaml`. Footprint, scan min range and velocity limits are merged in by `navigation.launch.py` from `robot.yaml`: never write them in the yaml.

| Knob | Current | Notes |
|---|---|---|
| MPPI size | 20 Hz, `batch_size` 1000 × `time_steps` 40 (`model_dt` 0.05 s, 2 s horizon) | Sized for the Pi 5. Check that `controller_server` holds 20 Hz (its log warns on misses) |
| MPPI critics | `PathAlignCritic` 14, `CostCritic` 3.81, `GoalCritic` 5, `PreferForwardCritic` 5 | Cruise in `room1` is ~0.23 m/s (limit 0.5). For more speed: shorten the path-align pull or lengthen the horizon, then re-profile the Pi CPU |
| `vx_min` | −0.25 m/s | Reverse only as a short manoeuvre |
| Inflation | 0.55 m, `cost_scaling_factor` 4.0 (both costmaps) | Narrow doorways (< 0.9 m) need a smaller radius or a higher scaling factor |
| BT `default_server_timeout` | 200 ms | ≥ 200 ms: 20 ms aborted goals on the Pi over zenoh |
| Lifecycle bonds | off | Bonds cost the Pi ~30 % CPU idle; don't re-enable without profiling |

## Exploration

`riggu_exploration/config/explorer.yaml`; pad combo in `riggu_teleop/config/joy_generic.yaml` (`explorer`).

| Knob | Current | Notes |
|---|---|---|
| `min_frontier_size` | 0.3 m | Raise it if the robot chases slivers (scan gaps, chair legs); lower it to finish corners |
| `size_weight` | 0.5 | Score = travel distance − weight · frontier size: higher prefers big open frontiers over near ones |
| `max_cost` | 0 = auto (~99: cost at the footprint's circumscribed radius) | Cells at or above it block the wavefront and can't be goals. Lower keeps goals further from walls; 253 (Nav2's inscribed) lets goals hug walls where the footprint doesn't fit |
| `goal_search_radius` | 0.3 m | Goal = the reachable cell this close to the frontier nearest the robot; keep below the inflation radius |
| `switch_margin` | 1.0 m | Hysteresis: lower switches goals more eagerly (more preemptions) |
| `blacklist_radius` | 0.5 m | Around failed (and reached) goals; too large hides frontiers in small rooms |
| `progress_timeout` | 30 s | Gives up on a goal it doesn't close in on (Nav2's own progress checker also aborts) |
| `time_limit` | 1200 s | Then it returns and saves; `riggu … explore --time-limit` |
| `return_attempts` | 3 | Nav2 goals to the start pose before it saves where it is |
| `max_radius`, `bounds_file` | unbounded | Keep the real robot away from stairs and open doors |

## AMCL and SLAM

| Knob | Current | Notes |
|---|---|---|
| AMCL `alpha1..5` | 0.2 (defaults) | Reported σ stays ~0.2 m while the actual error is ~1 cm on the mark: lower alphas (e.g. 0.05–0.1) if a tighter covariance matters |
| AMCL particles | 500–2000, update every 0.25 m / 0.2 rad | |
| slam_toolbox | 5 cm, map update 2 s (`config/slam_toolbox.yaml`) | Jazzy online-async defaults otherwise |

## Pi CPU budget

Measure with `top` (1 = per core) on the Pi. 2026-11-29 idle: 18 % (AMCL + Nav2), 22 % (SLAM + Nav2) of 4 cores, with `riggu-base`; navigating ~40 % expected (target < 70 %). `riggu-base` needs `LimitRTPRIO=99` (controller manager SCHED_FIFO); loop overruns show in `journalctl -u riggu-base` (`Overrun detected`).

## Sim

`riggu_gazebo/worlds/house.sdf`: physics step 5 ms (`/clock` 200 Hz). At 1 ms every `use_sim_time` node spent ~20 % of a host core on `/clock`. Keep the step a divisor of 10 ms.
