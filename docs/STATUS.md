# Status

Updated 2026-11-29. Next phase: **11** (in review; robot checks pass); `v1.0` tag on the Phase 9 merge still to do. Run a phase with `/implement-phase <n>`.

| # | Phase | State | Branch / PR |
|---|---|---|---|
| 0 | Host tooling and repo | done | `phase/0-host-tooling` · [PR #1](https://github.com/taruntom1/riggu_ws/pull/1) |
| 1 | Workspace, Docker, setup scripts, CI | done | `phase/1-workspace` · [PR #2](https://github.com/taruntom1/riggu_ws/pull/2) |
| 2 | Robot description (URDF) | done | `phase/2-description` · [PR #3](https://github.com/taruntom1/riggu_ws/pull/3) |
| 3 | Simulated drive | done | `phase/3-sim-drive` · [PR #4](https://github.com/taruntom1/riggu_ws/pull/4) |
| 4 | Real base bring-up | done | `phase/4-real-base` · [PR #5](https://github.com/taruntom1/riggu_ws/pull/5) |
| 5 | Joystick, twist_mux, safety | done | `phase/5-teleop-safety` · [PR #6](https://github.com/taruntom1/riggu_ws/pull/6) |
| 6 | EKF fusion | done | `phase/6-ekf` · [PR #8](https://github.com/taruntom1/riggu_ws/pull/8) |
| 7 | Mapping and localisation | done | `phase/7-mapping` · [PR #9](https://github.com/taruntom1/riggu_ws/pull/9) |
| 8 | Navigation | done | `phase/8-navigation` · [PR #10](https://github.com/taruntom1/riggu_ws/pull/10) |
| 9 | Hardening and docs | done | `phase/9-hardening` · [PR #11](https://github.com/taruntom1/riggu_ws/pull/11) |
| 10 | Developer experience | done | `phase/10-dev-experience` · [PR #12](https://github.com/taruntom1/riggu_ws/pull/12) |
| 11 | Autonomous exploration | review | `phase/11-exploration` · [PR #13](https://github.com/taruntom1/riggu_ws/pull/13) |

States: `todo` · `in progress` · `review` (PR open) · `done` (merged) · `blocked`

## Needs from user
- **Phase 11:** review and merge PR #13; say whether the pad override was tried in the `room1` run (not reported); decide whether the 1.5° SLAM frame rotation in one Gazebo run is acceptable for the "within 10 cm" check.
- **Explorer on lidar loss (follow-up):** when `/scan` stops, slam_toolbox stops updating `map → odom`, Nav2 aborts every goal at once, and the explorer reports "no reachable frontier", burns its 3 return attempts in 0.15 s and saves. It should pause on a stale scan/TF instead.
- **Phase 9:** merged (PR #11, `e93ca40`); tagging `v1.0` on it and opening the GitHub release still needs your go-ahead.
- **Phase 8, robot (optional; skipped for v1.0, user's choice):** on `room1`, armed: `ros2 run riggu_navigation waypoints ~/riggu_maps/room1_tour.yaml` (on the Pi, not committed), the pad override mid-goal, and a box pushed into the path (`collision_monitor_state` STOP). Re-measure CPU while driving (`top`; ~40 % expected).
- **Pi power:** `vcgencmd get_throttled` = `0x50000` (under-voltage since boot), still on 2026-11-29 16:15 (`0x0` after the 21:00 boot). The C1 dropped off USB (error −71) when riggu was lifted onto a stand, and twice more on 2026-11-29 evening (moved off the stand at 22:12; the cable came loose at 22:20); each needs `riggu robot restart`. Check the supply and secure the C1 cable.
- **Laptop clock:** Windows ran 0.75 s slow after `w32tm /resync` (WSL follows it). RViz goals still work; for a clean fix point Windows time at a better NTP server.
- **After v1.0:** when drivelink_v2#136 ships, calibrate the gyro scale on the board and drop `imu_scale` (plan, Phase 9).
- **Phase 6, optional:** one fresh square + spin with `odom_check` to confirm the gyro scale out of sample (the replay's spin is in-sample).
- **USB EMI:** both the C1 and the DriveLink USB links dropped once under motor load; secure and shield the cables (ferrites, routing away from motor wiring).
- **Any time:** tape-measure the `source: estimate` values in `src/riggu_description/config/robot.yaml` (chassis, caster, IMU, wheel width) and weigh the robot.

## Known environment facts
- The dev host is WSL2 Ubuntu 26.04 (`resolute`) with ROS **Lyrical** installed, so build in the Jazzy container.
- RTX 4050 + WSLg; systemd running; WSL `networkingMode=Mirrored` (LAN 172.16.32.0/21).
- Docker Engine 29.10.1 with the `nvidia` runtime: `docker run --gpus all` works. The user is in the `docker` group.
- `sudo` is passwordless (sudo-rs).
- GitHub SSH port 22 is blocked. `~/.ssh/config` routes `github.com` through `ssh.github.com:443`.
- Repo: https://github.com/taruntom1/riggu_ws (public). Git author is `taruntom1`, set in the repo-local config.
- Name history: the old repo named `riggu_ws` was renamed to `riggu_ws_old`, and the new repo took the name.
- **Pi network:** user `riggu` on the laptop's Windows mobile hotspot (192.168.137.126). WSL can't reach the hotspot subnet directly.
- **Primary access:** Tailscale. The Pi is the only machine in a dedicated riggu tailnet (tag `tag:robot`, no key expiry) and is shared into the user's personal tailnet.
  - The Windows Tailscale client is visible to WSL through mirrored mode.
  - `~/.ssh/config` maps `riggu`/`riggu.local` to the Pi's tailnet name.
  - The personal tailnet has a stale offline machine also named `riggu`, so always use the full name.
- **Fallback:** `ssh riggu-local` and `tcp/127.0.0.1:17447`, through the Windows portproxy.
- Pi: Ubuntu 24.04.4 aarch64, avahi active, key SSH works, passwordless sudo, Tailscale 1.104.7.
- Pi already has ros-jazzy-ros-base and DriveLink 0.2.1 (agent, cli 0.2.0, bringup). DriveLink board: CH343 `1a86:55d3` → `/dev/ttyACM0`, `/dev/drivelink/5B5E080149`.
- Dev image `riggu_ws:jazzy-dev` (7.1 GB). On WSL, GL is Mesa D3D12 on the RTX 4050 (OpenGL 4.6).
- DriveLink board (2026-11-28): controllers `pid_left`/`pid_right` (velocity mode, cascade PID), encoders 7385 counts/wheel rev, `imu` (`imu.bno055`, NDOF, calibration saved). The BNO055 chip is yawed 180° to `base_link`; its gyro reads 3.2 % fast. Agent on `0.0.0.0:47620`.
- The laptop clock drifted 92 s behind the Pi once; Windows "Sync now" fixed it. Laptop teleop needs synced clocks (`cmd_vel_timeout` uses the stamp).
- Pad: USB "ShanWan" PlayStation-shape pad, enumerates as Xbox 360 (`045e:028e`, xpad) → `/dev/input/js0`. Mapping in `riggu_teleop/config/joy_generic.yaml`.
- DriveLink macro: `drivelink_diff_drive(name agent device token_file token left_joint left_label right_joint right_label imu_label)`.

## Decisions / deviations
- Phase 0: the baseline commit (docs, `.gitignore`) went straight to `main`. The empty git repo in `/home/tarun` was removed, at the user's request.
- Phase 0: host installs are in `scripts/setup_host_tools.sh`, which runs on any Ubuntu.
- **Phase 0, Tailscale:** the Pi is in its own tailnet and shared to people, so it can't reach anyone's tailnet. Collaborators also get shares, not membership.
  - The policy allows only 22, 7447, 47620 and ICMP to the robot.
  - The hotspot port-forward is kept as the offline fallback.
  - The `remote` zenoh profile is client mode.
- **Phase 0, Pi sudo:** passwordless, as the user chose.
- **Phase 1, zenoh:** no `config/zenoh/*.json5`. Profiles are rmw_zenoh defaults plus `ZENOH_CONFIG_OVERRIDE` in `scripts/env.sh` (rmw_zenoh 0.2.13 supports it).
- **Phase 1, lidar:** apt `rplidar_ros` 2.1.0 has no C1 support, so Slamtec `sllidar_ros2` is pinned in `riggu.repos` → `src/external/`.
- **Phase 1, compose:** a single `dev` service (no separate `sim` service); sim is a command in it.
- **Phase 1, CI:** image built with the GHA layer cache, nothing published (user's choice).
- **Phase 2, source data:** the old `riggu_description` URDF is the unmodified articubot_one template, so it is not used. Wheel radius 66.75 mm and separation 390 mm come from the old DriveLink config. Layout (axle at the front, rear ball caster, single deck, lidar over the axle) is from the user. Other sizes are estimates; total mass is an estimate of ~2.5 kg.
- **Phase 2, params:** dimensions live in `riggu_description/config/robot.yaml` (`{value, source}`), loaded by `properties.xacro`. From Phase 3, `diff_drive_controller` takes its wheel params from it too.
- **Phase 2, done-when:** checking the sensor axes against the real IMU and lidar moved to Phase 4 checks 3–4 (Pi unreachable; user's choice).
- **Phase 2, deps:** `drivelink_bringup` is in `package.xml` and rosdep skips it (`--skip-keys`). `rviz2`/`joint_state_publisher_gui` are dev-only (Dockerfile, `setup_local.sh --profile dev`), not in `package.xml`.
- **Phase 2, container shells:** `bash -lc` (docker_run.sh commands, CI) now sources `env.sh sim` through `~/.profile`. Before, it fell back to FastDDS, and RViz on WSLg got no TF.
- **Phase 3, odom TF:** `diff_drive_controller` publishes `odom → base_footprint` (`enable_odom_tf: true`) until the Phase 6 EKF (user's choice). Teleop publishes straight to `/cmd_vel_safe` until Phase 5.
- **Phase 3, world:** hand-written primitive `house.sdf` (10×8 m, 4 rooms), no Fuel models (user's choice). CI runs only the mock launch test; Gazebo is checked locally, headless (user's choice).
- **Phase 3, sim wheels:** sphere collisions in `sim` only. With cylinders, in-place turns ran ~7% faster than odometry.
- **Phase 3, params:** wheel radius/separation and velocity/acceleration limits (new `limits.max_*_accel`, estimates) go from `robot.yaml` to `diff_drive_controller` as spawner `--controller-ros-args`. Sim IMU noise/bias values added to `robot.yaml`.
- **Phase 4, arming:** `mode:=real` loads `diff_drive_controller` inactive (as DriveLink's example does); arming is an explicit `switch_controllers --activate` (user's choice). DriveLink `diagnostics` runs in real mode for fault ack/recover.
- **Phase 4, agent bind:** `0.0.0.0:47620` (token-protected), plus a portproxy `127.0.0.1:47620` rule for the offline path (user's choice). Config template `config/drivelink/agent.json`.
- **Phase 4, IMU:** BNO055 not fitted yet. `bringup.launch.py imu:=false` strips the `imu` sensor from the expanded DriveLink block and skips `imu_sensor_broadcaster`; [drivelink_v2#135](https://github.com/taruntom1/drivelink_v2/issues/135) asks for an optional IMU in the macro (user's choice: both). IMU check 3 waits for the IMU.
- **Phase 4, calibration:** wheel radius 0.06374 m, separation 0.3853 m (`calibrated`); verification 1 % straight, 0.2 % turns. Lidar yaw 0 verified (`measured`).
- **Phase 4, recovery:** `drivelink_diagnostics` `recovery_controllers` excludes `diff_drive_controller`, so `recover` never arms (same rule as launch).
- **Phase 4, IMU check 3:** done in Phase 6 (2026-11-28) by hand tilts: z up, chip yawed 180° (`imu.yaw` π).
- **Phase 5, arming:** the pad arms (deadman LB + Start held 1 s → `diff_drive_controller` active) and disarms (Back) through `riggu_teleop/arm_switch`; boot and launch stay disarmed (user's choice).
- **Phase 5, collision monitor:** baseline is one `approach` polygon (footprint from `robot.yaml` + 3 cm, 1 s horizon); a stale `/scan` stops. Joystick bypass is the launch arg `collision_check_joy:=false` (monitor moves onto `/cmd_vel_nav`). Mock disables the scan timeout.
- **Phase 5, `/estop`:** a 10 Hz heartbeat with a 0.5 s twist_mux lock timeout, so a dead `stop_latch` locks the output. `~/set` (SetBool) latches it from the laptop.
- **Phase 6, IMU heading:** default `use_imu_orientation:=false` (gyro-only). Floor tests with ground truth showed the magnetometer heading drifting 3–6° on straights; the BNO055 gyro reads 3.2 % fast, corrected by a new `imu_scale` node (user's choice), with a firmware fix requested in [drivelink_v2#136](https://github.com/taruntom1/drivelink_v2/issues/136) (Phase 9 to-do). Validated by replaying a rosbag, not a fresh run (user's choice): the spin result is in-sample for the scale.
- **Phase 6, IMU mount:** the chip is yawed 180° (`imu.yaw` π, measured); about 5° tilt at rest is ignored in 2D. `wheel_twist` differences encoder positions: DriveLink's velocity state integrates about 1 % off.
- **Phase 6, EKF inputs:** the wheel input is a new `wheel_twist` node (`/joint_states` → `/wheel/twist`), not `/odom`, which stops while disarmed and made the EKF diverge on the robot (user's choice). It also fuses vy (= 0), as robot_localization recommends for a diff drive; IMU yaw is `imu0_relative` (odom starts at yaw 0). The EKF runs in every mode, and `imu:=false` drops `imu0`. `riggu-base` now starts with the IMU on.
- **Phase 5, pad recovery:** the arm combo calls `/drivelink_diagnostics/recover` first when the hardware isn't active (user's choice), so a link loss is recoverable without a laptop. Seen once: link loss 52 s after a boot ("no fresh sample", no USB disconnect), when Wi-Fi and chrony came up; cause open.
- **Phase 7, launches:** slam_toolbox and map_server + AMCL under nav2 lifecycle managers (bond); laser range from `robot.yaml`. `save_map.sh` also serializes the pose graph. AMCL starts without a pose (RViz 2D Pose Estimate).
- **Phase 7, checks:** sim house map: every occupied cell within 10.7 cm of the world (median 3.9 cm). Sim AMCL from 0.45 m / 15° off → 6 cm / 1.6° after a 2 m drive. Real `room1` (~7.5×6 m): SLAM back on the start mark at 3.4 cm / 1.4° (EKF 9.2 cm); AMCL from 0.37 m / 13° off → 0.5 cm / 0.1° on the mark after a ~5 m loop. AMCL's reported σ stays ~0.2 m (default alphas); tune in Phase 8 if needed.
- **Phase 7, findings:** turning in place in a 0.9 m doorway is blocked by the collision monitor (footprint corners sweep ~0.35 m); a missed lifecycle bond under host CPU starvation shut the collision monitor down once in sim (fail-safe). Both in the plan's risks for Phase 8.
- **Phase 8, collision monitor:** the `approach` polygon is gone (user's choice); `Stop` and `Slowdown` (50 %) are velocity polygons per speed bin, their zone toward the commanded direction = stopping distance at the bin's top speed (`v·0.35 s + v²/2a`: 0.30 m at 0.5 m/s), so backing away and in-place turns are never blocked. The yaml holds the bins; the launch computes the points. Footprint code moved to `riggu_description.robot`, shared with the Nav2 costmaps.
- **Phase 8, Nav2 limits:** MPPI and the velocity smoother take the full `robot.yaml` limits (0.5 m/s, 2.0 rad/s; user's choice) from the launch; MPPI reverses at most 0.25 m/s. `/cmd_vel_nav_raw` (controller, behaviours) → velocity smoother → `/cmd_vel_nav`.
- **Phase 8, startup:** the global costmap waits 600 s (`initial_transform_timeout`) for `map → odom`, i.e. a 2D Pose Estimate; `waypoints` never publishes an initial pose (BasicNavigator's wait would reset AMCL to the map origin).
- **Phase 8, robot (2026-11-29):** wheels off the ground: both wheels forward, goal reached on odometry, Back disarms. `room1` floor: RViz goals of ~5 m succeed (MPPI 20 Hz, cruise ~0.23 m/s); two goals aborted on Nav2's 20 ms BT server timeout → 200 ms. riggu hit objects below the C1 plane (~14 cm): accepted (user's choice). Tour, pad override and obstacle stop not run on the robot (user's choice; sim passed).
- **Phase 8, Pi CPU:** `/bond` (~200 msg/s) took the Pi to 50 % idle; lifecycle bonds are off everywhere (user's choice): idle 18 % (AMCL + Nav2), 22 % (SLAM + Nav2).
- **Phase 8, control loop:** Nav2 start/stop stalled the controller manager (no RT: `LimitRTPRIO=0`), and DriveLink's stale timeout dropped the hardware twice (fail-safe). `riggu-base.service` now has `LimitRTPRIO=99` (installed on the Pi): SCHED_FIFO 50, 0 overruns over 4 start/stop cycles. May explain the Phase 5 boot-time link loss.
- **Phase 8, sim checks:** done headless in Gazebo against ground truth with a scratch harness (not committed). gz shows a spawned box to the lidar ~0.8 s late, so "thrown" obstacles were measured from their first scan. The sim's 1 kHz `/clock` costs every `use_sim_time` node ~20 % of a host core (plan risk).
- **Phase 9, sim clock:** physics step 1 → 5 ms (`/clock` 200 Hz): sim stack ~450 % → ~175 % of a host core, RTF 1.0; spins and straights match ground truth at both steps; Nav2 house tour succeeds at both (81 s vs 72 s wall).
- **Phase 9, smoke test:** `riggu_gazebo/test_sim_smoke` runs only with `RIGGU_SIM_TEST=1`, as its own CI step (user's choice); ground truth from `gz model -m riggu -p` (the bridged `dynamic_pose/info` has no entity names).
- **Phase 9, gyro scale:** deferred past v1.0, drivelink_v2#136 still open (user's choice); `imu_scale` stays.
- **Phase 9, robot:** no motion (user's choice). `/etc/default/riggu-base` removed (2026-11-29): base up disarmed, `/imu` 50 Hz, `/odometry/filtered` 30 Hz, `/scan` 10 Hz; Nav2 on `room1` active from the laptop `remote` profile, stopped cleanly with no link loss. The Pi reaches GitHub over HTTPS again.
- **Phase 9, docs:** quickstarts in the root README; `docs/TUNING.md`, `docs/TROUBLESHOOTING.md`; "USB or Bluetooth gamepad" in REQUIREMENTS (user's OK).
- **Phase 10, scope (user's choices, 2026-11-29):** audience is code contributors. A stdlib Python `riggu` CLI (`./riggu`, on PATH via `env.sh`) detects whether it's in the container, on the host or on the Pi. VS Code tasks call it. Keyboard teleop is a shared twist_mux input, but the CLI allows it in sim only. Robot commands launch on the Pi but never arm. The git hook is an opt-in plain hook. The walkthrough goes in `docs/GETTING_STARTED.md`, and the README stays terse.
- **Phase 10, SSH in the container (user's choice):** `docker_run.sh` mounts the host `~/.ssh` read-only, so `riggu robot …` and VS Code robot tasks work in the devcontainer.
- **Phase 10, Lyrical:** on the dev host `riggu` forwards ROS commands into the container regardless, so a sourced Lyrical only gets a `doctor` warning; where ROS runs directly (native, Pi) it is refused.
- **Phase 10, signals:** `docker exec` passes no signals on; the host `riggu` relays SIGINT/SIGHUP/SIGTERM as a SIGINT to the inner process group, and the inner `riggu` waits for the launch to finish shutting down. Without that, closing a task terminal orphaned `slam_toolbox` in the container.
- **Phase 10, lint:** `ruff.toml` selects ament flake8's plugin rules (builtins, comprehensions, quotes, pep257 with ament's ignores); `src/` was already clean. `.yamllint` checks syntax, keys and indentation only (the repo aligns columns). The scaffold test caught two ament-lint failures in the templates before they shipped.
- **Phase 10, dev image:** adds ruff 0.17.6 (= CI), yamllint, debugpy, `liburdfdom-tools` (rosdep installed `check_urdf` into every throwaway container).
- **Phase 10, host fix:** a stale Docker Desktop `docker-buildx` symlink in `/usr/local/lib/docker/cli-plugins` broke image builds (I/O error); fixed with `~/.docker/cli-plugins/docker-buildx` → docker-ce's plugin, and `riggu doctor` checks for it.
- **Phase 11, requirements (user's choices, 2026-11-29):** custom C++ frontier explorer in `riggu_exploration` on the Pi (wavefront cost − size, blacklist), on Nav2 with `slam:=true`. LB + Y held 1 s toggles it when armed; disarm/estop stop it. Optional `max_radius` and polygon bounds. Ends on no frontiers or a time limit, returns to start, auto-saves map + pose graph. Nav2 speeds unchanged; resuming a saved map is out of scope. Robot check: wheels-up, then `room1`.
- **Phase 11, built:** `max_cost` is computed by the launch (inflation cost at the footprint's circumscribed radius, ~99): Nav2's inscribed radius is 7.5 cm (axle at the front), and goals near walls failed. Goals keep the approach heading (facing the frontier forced turns by walls: 5 stuck goals → 0). Stuck goals are replaced by preemption; a cancel racing it aborted the new goal too. Reached goals are blacklisted too. Goal cells are always below `max_cost`, and the wavefront's escape from an inflated start cell is capped at 0.5 m: uncapped, it ran along a whole inflated band and the mock robot got wedged by a sofa, inside the collision monitor's stop zone (2 of 6 runs). The return is retried (`return_attempts`, 3). `navigation.launch.py` is included scoped (its `params_file` leaked into the explorer's).
- **Phase 11, sim (Gazebo house, headless, scratch harness, 3 runs):** each ended on "no reachable frontier" (239–415 s); 96–98 % of the reference free cells; home 0.01–0.11 m (gz ground truth); map + pose graph saved; the map loads in `localization.launch.py` (map_server, AMCL active). Occupied cells vs the world: ≤ 7.8 cm in 2 runs; in the last run the whole SLAM frame was rotated 1.5° (start heading), 20 cm as-is at the far walls, ≤ 6.5 cm after a rigid fit. `max_radius:=3`: 13 goals, none outside. Mock CI test: bounded to the spawn room (polygon), numpy raycast with 400 beams, 7/7 runs pass after the fixes (84–140 s, ~97 %, home ≤ 0.19 m); the whole house in mock took > 9 min (MPPI loop ~6 Hz there), so it is checked in Gazebo only.
- **Phase 11, robot (2026-11-29, `room1`, `max_radius` 2):** wheels up: LB + Y ignored while disarmed, starts when armed; LB + Y, Back and B each stop it (explorer log). Floor: run 2 came home 90° off: the return goal used the approach heading, now the start heading (mock test checks it, 0.16 rad). Run 3: done in 133 s ("no frontiers left"), home 10 cm forward, 2 cm right, 2° CCW (user's tape); map + pose graph saved as `~/riggu_maps/room1_explore_3`; Pi CPU peak 47 %, `throttled` 0x0. Run 1 ended in 38 s on a loose C1 cable (see Needs from user).
