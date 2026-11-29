# riggu — Implementation Plan

Companion to [REQUIREMENTS.md](REQUIREMENTS.md). Each phase is one feature branch and one PR into `main`, merged after CI is green and the acceptance checks pass. Run a phase with `/implement-phase <n>`; progress lives in [STATUS.md](STATUS.md).

## Working agreements

| Topic | Decision |
|---|---|
| Repo | Public GitHub `taruntom1/riggu_ws`; local `master` renamed to `main` |
| Git flow | `phase/<n>-<name>` branch → PR → CI green → you merge |
| Dev environment | Docker Engine inside WSL (docker-ce + nvidia-container-toolkit), RTX 4050 via WSLg; VS Code devcontainer on the same image |
| Pi deploy | Push → `scripts/deploy.sh` on the Pi (pull, rosdep, colcon build, restart services) |
| Pi access | Key-based SSH from this WSL machine to `riggu.local` |
| Pi address | **Primary: Tailscale.** The Pi (hostname and user `riggu`) is the only machine in a dedicated riggu tailnet, tagged `tag:robot`. It is *shared* to each person, and shared machines can't initiate connections into the recipient's tailnet. The policy is `config/tailscale/riggu-policy.hujson`. Each dev's `~/.ssh/config` maps `riggu.local` to the Pi's riggu-tailnet MagicDNS name. **Fallback (no internet):** the Pi is on the laptop's Windows hotspot; `scripts/windows/riggu_portproxy.ps1` forwards `127.0.0.1:2222 → Pi:22`, `127.0.0.1:17447 → Pi:7447` and `127.0.0.1:47620 → Pi:47620`; SSH alias `riggu-local`. Env: `RIGGU_HOST` (SSH host, default `riggu.local`), `RIGGU_ZENOH_ENDPOINT` (default `tcp/<HostName of RIGGU_HOST from ssh -G>:7447`) |
| Order | Interleaved: every capability is brought up in sim, then on the real robot, before moving on |

## Cross-cutting conventions

- **Frames (REP-105):** `map → odom → base_footprint → base_link → {left_wheel, right_wheel, caster*, laser, imu_link}`. `odom → base_footprint` belongs to the EKF; `map → odom` to slam_toolbox or AMCL.
- **Topics:** no namespace (single robot). `/scan`, `/imu`, `/joint_states`, `/odom` (raw wheel, armed only), `/wheel/twist` (EKF wheel input), `/odometry/filtered` (EKF), `/cmd_vel_joy`, `/cmd_vel_key` (keyboard, sim; Phase 10), `/cmd_vel_nav_raw` (Nav2 controller/behaviours, before the velocity smoother), `/cmd_vel_nav`, `/cmd_vel_mux`, `/cmd_vel_safe` → controller. Exploration (Phase 11): `/explorer/state`, `/explorer/frontiers`.
- **One config for sim and real:** shared `controllers.yaml`, EKF, and Nav2 params; only the ros2_control hardware block and `use_sim_time` differ. Launch arg `mode:=real|sim|mock`.
- **Zenoh profiles:** rmw_zenoh's default configs plus `ZENOH_CONFIG_OVERRIDE`, set by `scripts/env.sh` (no json5 files; see `config/README.md`):
  - `robot` (Pi): router listens on `tcp/[::]:7447`; local sessions connect to it.
  - `remote` (laptop to robot): **client-mode** session connecting to `${RIGGU_ZENOH_ENDPOINT}`. Default: the tailnet name from `ssh -G $RIGGU_HOST`, port 7447; the offline fallback is `tcp/127.0.0.1:17447`. Client mode routes everything through the Pi router, and the Pi never has to connect back to the laptop, which the Tailscale share forbids.
  - `sim` (container): local router only, isolated from the robot.
  - Selected by `source scripts/env.sh <profile>`, which sets `RMW_IMPLEMENTATION=rmw_zenoh_cpp` and the `ZENOH_*_CONFIG_URI` variables.
- **DriveLink:** reuse the installed `drivelink.ros2_control.xacro` macro rather than copying the plugin block, so plugin names stay owned by DriveLink. Agent config `/etc/drivelink/agent.json`, device alias `base`, USB endpoint `serial:///dev/drivelink/<serial>` (from `drivelink-agent --list-ports`). ROS user in the `drivelink` group for the token.
- **Languages:** config-only packages use `ament_cmake`; the few small custom nodes (stop latch, waypoint runner) are Python. Exception: the Phase 11 frontier explorer (`riggu_exploration`) is C++ (user's choice).

---

## Phase 0 — Host tooling and repo (no ROS yet)

Tasks
- Rename `master` → `main`; add `.gitignore`, `README.md`, `LICENSE` (Apache-2.0 unless you choose otherwise).
- **On this WSL machine:** run `sudo scripts/setup_host_tools.sh`. It removes the broken Docker Desktop context and installs docker-ce, the compose plugin, nvidia-container-toolkit, and `gh`.
- **You:** create the public GitHub repo and `gh auth login`. I add `origin` and push.
- **You:** generate an SSH key here and copy it to the Pi; set the Pi's hostname to `riggu`.

Done when: `docker run --gpus all … nvidia-smi` works in WSL, `git push` works, and `ssh riggu.local` works.

## Phase 1 — Workspace skeleton, Docker, setup scripts, CI

Tasks
- `src/` packages with `package.xml` and build files only: `riggu_description`, `riggu_bringup`, `riggu_gazebo`, `riggu_navigation`, `riggu_teleop`.
- `riggu.repos` for source deps, imported into `src/external/` (git-ignored). Apt `rplidar_ros` 2.1.0 lacks C1 support, so it pins Slamtec `sllidar_ros2`.
- `docker/Dockerfile` (amd64) from `osrf/ros:jazzy-desktop-full`. Stages:
  - `base`: rmw_zenoh, Nav2, slam_toolbox, robot_localization, twist_mux, joy, teleop_twist_joy, ros_gz, gz_ros2_control, DriveLink apt repo + `ros-jazzy-drivelink-bringup`.
  - `dev`: tools, non-root user matching host UID.
- `docker/compose.yaml` + `scripts/docker_run.sh`:
  - Display: WSLg (`/mnt/wslg`, `WAYLAND_DISPLAY`), X11, or Wayland.
  - GPU: NVIDIA (`--gpus all`), `/dev/dri`, or `LIBGL_ALWAYS_SOFTWARE`.
  - Mounts the workspace.
- `.devcontainer/devcontainer.json` using the same image and run args.
- `scripts/setup_local.sh --profile robot|dev`. Idempotent; installs:
  - Both profiles: ROS apt, Jazzy, rosdep.
  - `robot`: ros-base, DriveLink agent/cli/bringup, Tailscale (`setup_tailscale.sh --install-only`), udev rules (`/dev/rplidar`), Bluetooth + joystick packages, chrony, avahi, zenoh router systemd unit, groups (`dialout`, `drivelink`, `input`).
  - `dev`: desktop-full, Gazebo Harmonic.
- `scripts/env.sh`, `scripts/deploy.sh`.
- `.github/workflows/ci.yml`: build image (cached), `colcon build`, `colcon test`, ament lint.

Done when: `scripts/docker_run.sh` opens a GPU-accelerated RViz on WSLg, `colcon build` is clean in the container, and CI is green on the PR.

## Phase 2 — Robot description (URDF)

Tasks
- `riggu_description/config/robot.yaml`: every dimension, mass, sensor pose and limit as `{value, source, note}`, measured from tape-friendly datums. `source` (`estimate`, `old_config`, `datasheet`, `user`, `measured`, `calibrated`) shows what still needs correcting.
- `riggu_description/urdf/`:
  - `riggu.urdf.xacro`, plus `properties.xacro`, which loads `robot.yaml` and derives every frame offset.
  - Inertia macros; wheels, caster, `laser`, `imu_link`.
  - Primitives.
- `ros2_control.xacro` selects the hardware by `mode`:
  - `real`: DriveLink macro with velocity command interfaces and IMU sensor.
  - `sim`: `gz_ros2_control/GazeboSimSystem` with the same joints and IMU sensor.
  - `mock`: `mock_components/GenericSystem`, for CI and desk tests.
- `display.launch.py` (robot_state_publisher, joint_state_publisher_gui, RViz).
- Test: xacro expands for all three modes and `check_urdf` passes; interfaces, frames, YAML schema and geometry fit are checked (colcon test).

Done when: the model in RViz matches the physical robot's layout (axle at the front, rear caster, lidar over the axle). The values start from the old DriveLink config plus estimates (no tape measurements yet). Checking the IMU and lidar axes against the real sensors moved to Phase 4 hardware checks 3–4.

## Phase 3 — Simulated drive

Tasks
- `riggu_gazebo`: indoor house world (hand-written primitive SDF, 10×8 m, 4 rooms), `sim.launch.py` (gz sim, spawn, `ros_gz_bridge` for `/clock` and `/scan`).
- Sensors:
  - Lidar: `gpu_lidar` matched to the C1 (10 Hz, 0.72°, 0.05–12 m, Gaussian noise).
  - IMU: through gz_ros2_control, with noise.
- `riggu_bringup/config/controllers.yaml` (shared): `joint_state_broadcaster`, `imu_sensor_broadcaster`, `diff_drive_controller` with velocity interface, limits, `cmd_vel_timeout`. Wheel radius and separation come from `riggu_description/config/robot.yaml` (set by the launch file), not a second copy.
- `riggu_bringup/launch/bringup.launch.py mode:=sim|real|mock`.
- Until Phase 6, `diff_drive_controller` publishes `odom → base_footprint` (`enable_odom_tf: true`). Until Phase 5, keyboard teleop publishes straight to `/cmd_vel_safe`; from Phase 5 to `/cmd_vel_joy`.

Done when: keyboard teleop drives the robot in Gazebo, `/scan`, `/imu`, and `/odom` are sane in RViz, and CI runs a `mock`-mode launch test.

## Phase 4 — Real base bring-up

Tasks
- Run `setup_local.sh --profile robot` on the Pi over SSH. It installs `/etc/drivelink/agent.json` from `config/drivelink/agent.json`: alias `base`, USB endpoint, bind `0.0.0.0:47620` (token-protected; the tailnet policy allows it, and the hotspot portproxy forwards it). Start the zenoh router service.
- `bringup.launch.py mode:=real` on the Pi: robot_state_publisher, `ros2_control_node` with the DriveLink plugin, spawners, lidar driver (`sllidar_ros2`) on `/dev/rplidar`, DriveLink `diagnostics` (fault ack/recover). `diff_drive_controller` is loaded **inactive**; arming is an explicit `ros2 control switch_controllers --activate`.
- Hardware checks (in this order):
  1. Wheel direction and encoder polarity, open loop in the DriveLink app first.
  2. Velocity-mode PID response.
  3. IMU axes against the URDF. *Deferred: the BNO055 isn't fitted yet; `bringup.launch.py imu:=false` until it is. Done when the IMU is fitted, before Phase 6.*
  4. Lidar orientation against the URDF.
- Calibrate wheel radius (2 m straight run) and separation (10 in-place turns) with `ros2 run riggu_bringup calibrate_wheels`; write the values back to `riggu_description/config/robot.yaml` (`source: calibrated`).
- Correct the sensor poses in `robot.yaml` from checks 3–4 (`source: measured`).
- Laptop: `source scripts/env.sh remote` → RViz over zenoh.

Done when: keyboard teleop from the laptop drives the real robot, odometry error is under about 2% on the straight-line and rotation tests, and RViz on the laptop shows the scan and TF live.

## Phase 5 — Joystick, twist_mux, safety chain

Tasks
- Pairing guide for a generic Bluetooth pad on the Pi; `config/joy_generic.yaml` for the mapping, plus a doc on finding indices with `ros2 topic echo /joy`.
- `joy` + `teleop_twist_joy` (deadman button, normal/turbo scale) → `/cmd_vel_joy`.
- `twist_mux`: joy (priority 100) > nav (10). The lock topic `/estop` (priority 255) zeroes output; it is a heartbeat, so a dead stop latch also locks.
- `riggu_teleop/stop_latch.py`: a stop button toggles `/estop` latched until it is pressed again.
- `riggu_teleop/arm_switch.py`: boot stays disarmed; holding deadman (LB) + Start for 1 s activates `diff_drive_controller` (arms), Back deactivates it.
- Chain: `twist_mux → collision_monitor → diff_drive_controller`. The collision monitor is added here so teleop is protected too: one footprint `approach` polygon from `robot.yaml` (Phase 8 tunes stop/slowdown zones). `collision_check_joy:=false` moves it onto the nav input only.
- Loss-of-link layering: joy timeout → twist_mux timeout → `cmd_vel_timeout` → DriveLink watchdog (200 ms).
- `riggu-base.service` (systemd) on the Pi: base bringup + teleop on boot, after the zenoh router and drivelink-agent.

Done when:
- The robot moves only while the deadman is held, and the joystick always beats a published `/cmd_vel_nav`.
- The stop latch holds until it is released.
- Turning the pad off stops the robot within about 0.5 s.
- The robot drives from the pad after a cold boot with no laptop.

## Phase 6 — Sensor fusion (EKF)

Tasks
- BNO055 calibration in the DriveLink app (all four levels at 3, saved), done with the robot in its final configuration.
- Set IMU covariances in the `imu_sensor_broadcaster` params.
- `robot_localization` `ekf_node` (`two_d_mode`, 30 Hz):
  - `twist0`: vx, vy (= 0, non-holonomic) and vyaw from `/wheel/twist` (`riggu_bringup/wheel_twist`, encoder position differences from `/joint_states`). Not `/odom`: `diff_drive_controller` publishes it only while armed.
  - `imu0`: vyaw from `/imu/corrected` (`riggu_bringup/imu_scale`: the BNO055 gyro reads 3.2 % fast; `robot.yaml` `imu.gyro_z_scale`).
  - `use_imu_orientation` (default `false`, chosen from the floor tests) adds the BNO055 absolute yaw.
- `diff_drive_controller` `enable_odom_tf: false` (true since Phase 3, while no EKF exists).
- Sim IMU bias and noise (added in Phase 3, values in `robot.yaml`) are checked against the tuned EKF.
- Magnetic interference check: compare IMU yaw with odometry yaw while spinning the motors in place. Record the result and choose the default.

Done when: after a 4 m square driven by joystick, the EKF ends closer to the start than raw wheel odometry, and the 360° spin error is under 3°.

## Phase 7 — Mapping and localisation

Tasks
- `riggu_navigation`:
  - `slam.launch.py` (slam_toolbox online async, 5 cm resolution, C1 range limits from `robot.yaml`).
  - `localization.launch.py` (map_server + AMCL, diff-drive motion model). Both under nav2 lifecycle managers.
- Map save helper `scripts/save_map.sh <name>`: map (pgm/yaml) plus the slam_toolbox pose graph. Maps go to `~/riggu_maps` on the Pi; the sim reference map is committed under `riggu_navigation/maps/`.
- RViz configs for mapping and navigation.

Done when: clean maps of the sim house and of a real room exist, and AMCL converges from a rough initial pose within one short drive.

## Phase 8 — Autonomous navigation

Tasks
- `nav2_params.yaml`:
  - Planner: Smac 2D. Controller: MPPI (DiffDrive, about 20 Hz, batch sized for the Pi 5).
  - Velocity smoother.
  - Costmaps from `/scan` with inflation sized to the footprint.
  - Recovery behaviours: default BT.
- Collision monitor polygons (stop, slowdown) tuned to the footprint and max speed: velocity polygons per speed bin, the stop zone = stopping distance at the bin's top speed; the Phase 5 `approach` polygon is dropped (user's choice).
- Waypoint following: the Nav2 RViz panel, plus `riggu_navigation/waypoints.py`, which runs a YAML list of poses (optionally looped).
- `navigation.launch.py` (localisation + Nav2) and an `slam:=true` variant that navigates while mapping.
- Pi profiling: CPU and latency under full stack; tune until the controller loop holds its rate.
  - Result: lifecycle bonds off (`/bond` was ~30 % of the Pi idle), BT `default_server_timeout` 200 ms, and `riggu-base` with `LimitRTPRIO` so the controller manager loop runs SCHED_FIFO.

Done when:
- Goal and waypoint runs succeed in sim and on the real robot.
- The collision monitor stops the robot for an obstacle thrown into its path.
- The joystick can override Nav2 at any moment.
- The Pi stays under about 70% CPU.

## Phase 9 — Hardening and docs

Tasks
- CI: headless Gazebo smoke test (spawn, drive, odometry moves): `riggu_gazebo/test/test_sim_smoke.py`, skipped unless `RIGGU_SIM_TEST=1`, its own CI step (software rendering).
- Sim CPU: physics step 1 → 5 ms (`/clock` 200 Hz).
- README quickstarts: Docker sim, native dev, Pi setup, daily robot use.
- Docs: `docs/TUNING.md`, `docs/TROUBLESHOOTING.md` (zenoh connectivity, WSL mDNS, Bluetooth re-pairing, clocks, DriveLink, USB, Nav2).
- Pi: drop the redundant `/etc/default/riggu-base` (`imu:=true`).
- **DriveLink gyro scale (deferred past v1.0, user's choice; #136 still open):** once [drivelink_v2#136](https://github.com/taruntom1/drivelink_v2/issues/136) lands, calibrate the scale on the board, drop `riggu_bringup/imu_scale` and `imu.gyro_z_scale`, and point the EKF's `imu0` back at `/imu`. Re-run the Phase 6 floor replay or square/spin to confirm.
- Tag `v1.0` (annotated, on the merge commit, with a GitHub release) after the PR is merged.

Done when:
- CI is green, including the Gazebo smoke step.
- The sim drive, odometry and the Nav2 house tour behave the same after the step change.
- The quickstarts work: Docker sim in the container; on the Pi, daily use without arming (riggu-base disarmed, Nav2 active on a saved map, laptop `remote` profile).

## Phase 10 — Developer experience

Goal: a new contributor goes from clone to a running sim, a change, a passing test and a PR without memorising commands. Each common task is a `riggu` command. VS Code tasks are a thin layer that calls it.

Tasks
- **`riggu` CLI:** `scripts/riggu` (entry) + `scripts/riggu_cli/` (one module per group: setup, build, sim, robot, dev).
  - **Language and deps:** Python ≥ 3.12, stdlib only (argparse, subprocess), no pip install. It delegates to the existing scripts (`docker_run.sh`, `deploy.sh`, `save_map.sh`, `env.sh`) rather than replacing them.
  - **Invocation:** a `riggu` symlink at the repo root, so `./riggu …` works right after clone. `env.sh` adds `scripts/` to PATH and sources bash completion.
  - **Context auto-detect:**
    - In the container or devcontainer, it runs directly.
    - On the dev host, it re-runs itself in the container: it execs into a running `dev` container, otherwise it goes through `docker_run.sh`.
    - On the Pi (native Jazzy, user `riggu`), it uses the `robot` profile.
    - Where ROS runs directly (native, Pi) it refuses when another ROS (`/opt/ros/lyrical`) is sourced. On the host the commands go to the container anyway, so `doctor` only warns.
    - `docker exec` passes no signals on, so the host side relays SIGINT/SIGHUP/SIGTERM to the inner process group as a SIGINT, and the inner `riggu` waits for its launch to shut down (no orphaned nodes).
  - **ROS environment:** commands that need ROS run as `bash -c 'source scripts/env.sh <profile> && …'`. The profile comes from the context: `sim` in the container, `remote` for `robot …` commands from the laptop, `robot` on the Pi.
  - Every command has `--help`. `riggu` with no arguments lists the commands by group.
- **Setup and first run**
  - `setup`: on the host, `setup_host_tools.sh` (asks for sudo), build the image, then `deps`, `build` and `doctor`.
  - `deps`: `vcs import` into `src/external/`, then rosdep (same keys as CI).
  - `doctor`: checks and prints a fix for each failure:
    - a non-Jazzy ROS sourced;
    - Docker and the `docker` group;
    - GPU and display detection;
    - the image is present;
    - `src/external/` is imported;
    - the workspace is built;
    - `ssh $RIGGU_HOST` works;
    - zenoh at `$RIGGU_ZENOH_ENDPOINT` is reachable.

    The robot checks are skipped with `--no-robot`.
  - `shell`: an interactive container shell.
- **Build and test**
  - `build [pkg…]` (`--symlink-install`, with `--packages-up-to` for named packages) and `clean [pkg…]`.
  - `test [pkg…] [--sim]` runs `colcon test` plus `test-result --verbose`. `--sim` adds `RIGGU_SIM_TEST=1`.
  - `lint [--staged]`: ruff (`ruff.toml`: ament flake8's rules), shellcheck, xmllint and yamllint (`.yamllint`: syntax, keys, indentation) on changed or staged files. Without `--staged` it also runs the ament linters through `colcon test --ctest-args -L linter`.
  - `ci`: the same steps as `.github/workflows/ci.yml` (shellcheck, ruff + pytest for `riggu_cli`, rosdep, build, test, the Gazebo smoke test), with `--display none --gpu software`.
  - `hooks install`: an opt-in plain `pre-commit` hook (`riggu lint --staged`). It needs no new dependency and works in worktrees, because it resolves the hooks dir with `git rev-parse --git-path hooks`.
- **Simulation and navigation (sim profile)**
  - `sim [--headless] [--world W]` runs `sim.launch.py`.
  - `slam` runs SLAM in sim. `nav --map NAME|PATH` runs navigation with a committed map (`house`) or a path.
  - `rviz [nav|slam|model]` opens the matching RViz config.
  - `map save <name>` calls `save_map.sh` into `maps/` (git-ignored), where `--map NAME` also looks.
  - `teleop` runs keyboard driving through `teleop_twist_keyboard` (`stamped:=true`) → `/cmd_vel_key`.
    - It refuses outside the `sim` profile (user's choice). Real driving stays on the pad.
    - Shared `twist_mux.yaml` gets a new `keyboard` input: priority 50 (joy 100 > keyboard > nav 10), timeout 0.5 s. It sits behind the collision monitor in the default wiring.
    - `/cmd_vel_key` is added to the cross-cutting topic list, and `teleop_twist_keyboard` to the dev image only (like `rviz2`).
- **Robot operations (from the laptop over SSH/zenoh, or on the Pi)**
  - `robot deploy` calls `deploy.sh --remote`.
  - `robot ssh`, `robot status`, `robot logs [-f]`, `robot restart` (`riggu-base`).
  - `robot rviz [nav|slam] [--offline]`: the `remote` profile. `--offline` uses `tcp/127.0.0.1:17447`.
  - `robot slam`, `robot nav --map NAME`: they start the launch on the Pi in a detached `tmux` session and ask y/N first. `robot stop` ends it.
  - `robot map list`, `robot map save <name>` (on the Pi), `robot map fetch <name>` (copies `~/riggu_maps/<name>.*` into `maps/`). `robot attach` opens the launch's tmux session.
  - `docker_run.sh` mounts the host `~/.ssh` read-only, so robot commands also work in the devcontainer (user's choice).
  - Nothing arms DriveLink, sends goals or starts waypoint tours. Arming stays on the pad (user's choice).
- **Contributor helpers**
  - `new <pkg> [--python]` scaffolds a package that follows `src/CLAUDE.md`:
    - `ament_cmake`; with `--python`, an example node installed as a script (like `riggu_teleop`) plus a plain-class pytest;
    - a `launch/<pkg>.launch.py` stub that declares `use_sim_time`;
    - `config/<pkg>.yaml`;
    - `ament_lint_auto`;
    - the license header;
    - a terse `README.md` and `CLAUDE.md`.
  - `pr`: refuses on `main` or with a dirty tree, then runs `lint` and `test`, pushes the branch and runs `gh pr create --fill` against `main`. It never merges or pushes to `main`.
- **VS Code (`.vscode/`, committed)**
  - `tasks.json`: one task per common command, each calling `./riggu`. `inputs` pickers for package and map (`riggu _complete @packages|@maps`, via the Tasks Shell Input extension) and RViz config. The default build task is `riggu build` and the default test task is `riggu test`.
  - `launch.json`: debug the current Python file as a ROS node or its pytest (`debugpy`, env from `riggu _env` → `.vscode/ros.env`, devcontainer) and a launch file (`vscode-ros` `"request": "launch"`).
  - `settings.json`: `python.analysis.extraPaths` and C++ include paths for `/opt/ros/jazzy` and `install/`, ruff as the Python formatter, and `files.exclude` for `build/`, `install/` and `log/`.
  - `extensions.json` recommends the same extensions as `.devcontainer/devcontainer.json`, plus ruff.
- **Dev image:** ruff (pinned, same as CI), yamllint, debugpy, `liburdfdom-tools` (`check_urdf`, which rosdep otherwise installs on every run).
- **CI:** a `python` job next to `shellcheck`: ruff on `scripts/riggu_cli/` and `src/`, and pytest for `scripts/riggu_cli/tests/` (argument parsing, context detection, the Lyrical refusal, the profile choice). shellcheck also covers the hook script.
- **Docs**
  - `docs/GETTING_STARTED.md`: a beginner-paced walkthrough of prerequisites → `./riggu setup` → `doctor` → `build` → `sim` + `teleop` → `nav` → make a change (edit a param, add a package with `new`) → `test` / `lint` → `pr`. Each step gives both the `riggu` command and the VS Code task. A short robot section covers deploy, status, logs, remote RViz and the safety rules.
  - The root README stays terse: quickstarts switch to `riggu` commands and link the guide.
  - `scripts/README.md` and `CLAUDE.md` list `riggu`.
  - `riggu_teleop/README.md` covers the keyboard input.

Done when:
- On a fresh clone, from the WSL host, `./riggu setup && ./riggu build && ./riggu sim` brings up Gazebo + RViz. The same tasks run in the devcontainer.
- `./riggu doctor` passes on this machine, and names each failure with its fix when it's broken on purpose: Lyrical sourced, no image, no `src/external/`, Pi unreachable.
- In sim, `riggu teleop` drives the robot. The pad beats the keyboard, the estop lock zeroes it, and a keyboard command toward a wall is stopped by the collision monitor.
- `./riggu ci` passes locally, and the new CI `python` job is green.
- Every VS Code task runs. A breakpoint is hit in a Python node (`stop_latch`) under the debug config.
- `riggu new demo_pkg --python && riggu build demo_pkg && riggu test demo_pkg` passes (scratch, not committed).
- On the robot: `robot deploy`, `status`, `logs`, `rviz`, `map fetch` work, and `robot nav --map room1` starts Nav2 disarmed after its prompt. No motion.
- `docs/GETTING_STARTED.md` can be followed end to end from a fresh clone.

## Phase 11 — Autonomous exploration

Goal: riggu maps an unknown space by itself. The explorer picks frontiers and drives Nav2 to them while slam_toolbox maps. It then returns to its start pose and saves the map. Requirements: [REQUIREMENTS.md, "Autonomous exploration"](REQUIREMENTS.md#autonomous-exploration-agreed-2026-11-29-phase-11).

Tasks
- **Package `riggu_exploration`** (`ament_cmake`, C++17; user's choice, an exception to the Python rule in `src/CLAUDE.md`):
  - `frontier_core`: a ROS-free library, so gtest covers it on synthetic grids.
    - **Frontiers:** free cells of `/map` (slam_toolbox, 5 cm) that border unknown, clustered 8-connected. Clusters under `min_frontier_size` (default 0.3 m) are dropped.
    - **Wavefront:** one Dijkstra from the robot's cell over `/global_costmap/costmap_raw`, through known cells under `max_cost`. It gives every frontier's reachability and travel distance. The goal is the reachable cell within `goal_search_radius` of the frontier nearest the robot, heading along the approach (the C1 sees all around).
    - **`max_cost`** (built): the inflation cost at the padded footprint's circumscribed radius, computed by the launch from `robot.yaml` and the costmap's inflation (~99). Nav2's inscribed cost (253) uses the inscribed radius, only 7.5 cm with the axle at the front, and goals that close to walls failed in MPPI.
    - **Score:** travel distance − `size_weight` · cluster size; lowest wins.
    - **Blacklist:** a failed, aborted or stuck goal, and a reached one (what is still a frontier next to it can't be seen from there), blacklists the cells within `blacklist_radius` of it for the rest of the run.
    - **Bounds:** optional `max_radius` (m from the start pose, 0 = unbounded) and an optional polygon `bounds_file` (YAML `[[x, y], …]`, map frame). Frontier cells and goal cells outside them are ignored.
  - `explorer` node (rclcpp, single-threaded):
    - **State machine:** `idle → exploring → returning → saving → done`. It publishes `~/state` (`std_msgs/String`, transient local).
    - **Goals:** `NavigateToPose` to `bt_navigator`. It re-scores every `replan_period` (default 2 s). It switches goals only if the current frontier is gone (mapped, out of bounds) or a new one beats it by `switch_margin`. A goal with no progress for `progress_timeout` is blacklisted and replaced; the new goal preempts it in `bt_navigator` (a cancel racing the preemption aborted both, so cancels are only sent on stop).
    - **Start/stop:** `~/start` and `~/stop` (`std_srvs/Trigger`). The pad toggles too: it holds `toggle_buttons` (`[4, 3]`, LB + Y) for `toggle_hold` (1.0 s), read from an `explorer` section in `riggu_teleop/config/joy_generic.yaml`, which keeps every button index in one file.
    - **Arming:** start is refused unless `diff_drive_controller` is active (`/controller_manager/list_controllers`, polled at 2 Hz). Disarm, or `/estop` true, stops exploration and cancels the goal. A manual stop neither returns nor saves; `save_map.sh` still works.
    - **Finish:** no reachable frontier left, or `time_limit` (default 20 min) since start. It returns to the start pose, position and heading (built: up to `return_attempts`, 3, Nav2 goals; one abort in a tight spot was common in mock) and then saves, also if the return fails. The map goes through `nav2_map_server` `map_saver` (`/map_saver/save_map`, same thresholds as `save_map.sh`). The pose graph goes through `/slam_toolbox/serialize_map`. Both go to `${RIGGU_MAP_DIR:-~/riggu_maps}/<map_name>`, where `map_name` defaults to `explore_<YYYYmmdd_HHMMSS>`. An existing name is never overwritten.
    - **Saved:** `~/saved_map` (`std_msgs/String`, transient local): the base path of the last save.
    - **RViz:** `~/frontiers` (`MarkerArray`: frontiers coloured by score, blacklisted cells grey, the chosen goal, the bounds).
  - `launch/explore.launch.py`: `navigation.launch.py slam:=true` (scoped: its `params_file` would otherwise replace the explorer's), a `map_saver` server under its own lifecycle manager (no bonds, as in Phase 8), and the explorer. Args: `use_sim_time`, `params_file`, `joy_config`, `nav_params_file`, `robot_config`, `bounds_file`, `max_radius`, `map_name`, `map_dir`, `time_limit`, `rviz`.
  - `config/explorer.yaml`: every parameter above. `rviz/exploration.rviz`: `mapping.rviz` plus the global costmap, the plan, the footprint and the frontier markers.
  - `package.xml` deps: rclcpp, rclcpp_action, nav2_msgs, nav_msgs, geometry_msgs, sensor_msgs, std_msgs, std_srvs, visualization_msgs, controller_manager_msgs, tf2_ros, yaml-cpp, `nav2_map_server`, `riggu_navigation`, `riggu_teleop`. Tests: `ament_cmake_gtest`, `ament_lint_auto` (including cpplint and uncrustify).
- **Pad:** `riggu_teleop/config/joy_generic.yaml` gets the `explorer` section. The `riggu_teleop` README pad table gets LB + Y.
- **`riggu` CLI:**
  - Sim: `riggu explore [--max-radius R] [--bounds FILE] [--name N]` runs `explore.launch.py`; sim must be running. `riggu explore start|stop` calls the services. `riggu rviz explore`.
  - Robot: `riggu robot explore [...]` starts `explore.launch.py` on the Pi in the detached tmux session. It asks y/N first and is stopped by `robot stop`. `riggu robot rviz explore`. Exploration itself starts only from the pad (no `robot explore start`): the Phase 10 rule "robot commands never send goals" holds.
  - The CLI pytest covers the new parsing.
- **Tests (CI):**
  - gtest `frontier_core`: frontier detection and clustering, minimum size, the wavefront (a wall splits reachable from unreachable), scoring, blacklist, radius and polygon bounds, the empty map, and the robot inside an inflated cell.
  - pytest: `explorer.yaml` and launch wiring (bonds off, `slam:=true`, map_saver present), and the `joy_generic.yaml` `explorer` buttons don't collide with arm, disarm or estop.
  - launch_test `test_explore_mock.py` (`mode:=mock imu:=false`, `/scan` raycast on `maps/house` from odometry, as in `test_navigation_mock`; `ROS_DOMAIN_ID` 91): start through the service, bounded to the spawn room by a `bounds_file` polygon (built: the whole house took > 9 min in mock and once ended in a dead end Nav2 couldn't leave; the whole house is checked in Gazebo). Done is reached; the saved map covers ≥ 90 % of the room's reference free cells; the robot ends within 0.3 m of the start. The raycast is numpy, 400 beams (sparser beams leave unknown gaps far out that look like frontiers). Pad toggle and disarm stop are checked on synthetic `/joy` and controller states.
- **Docs:** `riggu_exploration/README.md` and `CLAUDE.md`. Add the package to `src/CLAUDE.md` (with the C++ note) and to the root README layout. Add an exploration section to `docs/GETTING_STARTED.md` (sim, then robot), the explorer parameters to `docs/TUNING.md`, and "no frontiers / stuck / not starting" to `docs/TROUBLESHOOTING.md`. Update `CLAUDE.md` for the new commands.

Done when:
- **CI:** green, including the gtest and the mock exploration test.
- **Sim (Gazebo house, headless, against ground truth):**
  - `riggu explore` from the spawn, then `riggu explore start`: it reaches `done` within the time limit.
  - The saved map covers ≥ 95 % of the free cells of `maps/house`, and every occupied cell is within 10 cm of the world (as in Phase 7).
  - The robot ends within 0.3 m of the start, and the saved map loads in `localization.launch.py`.
  - With `max_radius` set, no goal falls outside it.
- **Robot, wheels off the ground** (asked first):
  - `riggu robot explore` starts disarmed, and LB + Y is ignored while disarmed.
  - Arm, then LB + Y: the wheels turn toward a frontier. LB + Y again stops it. Back, or B, stops it and cancels the goal.
- **Robot, `room1` floor** (from an empty map, supervised with the pad):
  - It explores to `done`, returns to the start mark within 0.3 m, and saves the map and pose graph in `~/riggu_maps`.
  - The pad override works mid-run.
  - The Pi stays under about 70 % CPU while exploring (`top`).

---

## Risks and open checks

| Risk | Mitigation |
|---|---|
| `ros-jazzy-drivelink-*` arm64/amd64 availability, and the macro and plugin names | Phase 1: 0.2.1 on noble amd64 and arm64; macro `drivelink_diff_drive(name agent device token_file token left_joint left_label right_joint right_label imu_label)` in `drivelink_bringup/urdf/drivelink.ros2_control.xacro` |
| RPLIDAR C1 support in apt `rplidar_ros` | Phase 1: apt 2.1.0 has no C1 support; Slamtec `sllidar_ros2` pinned in `riggu.repos` |
| BNO055 yaw disturbed by motor magnets | Phase 6: wheels-up test stayed within 1.5°, but on the floor the heading drifted 3–6° on straights, so the default is gyro-only (`use_imu_orientation:=false`) |
| BNO055 gyro scale 3.2 % fast | `riggu_bringup/imu_scale` stop-gap (kept in v1.0); firmware fix in drivelink_v2#136, then drop the stop-gap |
| Robot reachability and isolation | Tailscale share from a dedicated tailnet (Pi can't reach sharees). Offline fallback: hotspot + Windows `netsh portproxy`; re-run it if the Pi's hotspot IP changes |
| Clock skew between Pi and laptop breaking RViz TF | chrony on the Pi; the laptop only visualises. WSL follows the Windows clock (chrony on `PHC0`), which ran 0.75 s slow on 2026-11-29 even after `w32tm /resync`: RViz goals still work (stamped in the past), zenoh logs rejected timestamps |
| USB drops under motor load (2026-11-28: C1 port "disabled by hub (EMI?)", DriveLink CH343 re-enumerated) | Short shielded cables / ferrites, motor power wiring away from USB; sllidar respawns and `/dev/rplidar` follows; DriveLink link loss → hardware `unconfigured`, `recover` restores it disarmed |
| Collision monitor `approach` polygon in doorways (Phase 7 sim): turning in place sweeps the footprint's rear corners (~0.35 m) into a 0.9 m door frame or a counter, and the monitor stops it | Phase 8: `approach` replaced by direction/speed velocity polygons (turning checks the footprint + 3 cm only); MPPI's `CostCritic` checks the full footprint |
| Sim CPU: gz publishes `/clock` every 1 ms step, and every `use_sim_time` node took ~20 % of a host core for it (Phase 8) | Phase 9: physics step 5 ms (`/clock` 200 Hz): sim stack ~450 % → ~175 % of a core, RTF 1.0, odometry and the Nav2 tour unchanged |
| nav2 lifecycle bond (4 s) drops under host CPU starvation (Phase 7 sim, during a Docker Desktop start): the collision monitor shut down and `/cmd_vel_safe` stopped (fail-safe) | Phase 8: bonds off everywhere (user's choice); they also cost the Pi ~30 % CPU idle. A dead node's command stream stops and the drive times out |
| Pi 5 CPU under SLAM + Nav2 | Phase 8 (2026-11-29): idle 18 % (AMCL) / 22 % (SLAM) of 4 cores after bonds off (was 50 %); navigating was ~70 % with bonds, so ~40 % expected; re-measure while driving |
| Control loop stalls: Nav2/SLAM starting or stopping stalled the 50 Hz controller manager loop (DriveLink read up to 150 ms) and DriveLink's stale timeout dropped the hardware (fail-safe disarm; twice on 2026-11-29) | Phase 8: `riggu-base.service` `LimitRTPRIO=99`, so the loop runs SCHED_FIFO 50: 0 overruns over 4 Nav2 start/stop cycles. Possibly also the Phase 5 boot-time link loss |
| Obstacles below the C1 scan plane (~14 cm): riggu hit low objects in `room1` (Phase 8) | Accepted for now (user's choice); a low-mounted sensor (ToF, depth, bumper) later |
| MPPI cruises at ~0.23 m/s in `room1`, under the 0.5 m/s limit, so the full-speed obstacle stop is untested on the robot | Tune MPPI (critic weights, horizon) if speed matters; re-test the stop zone `latency` then |
| Exploration drives into unknown space, and the C1 misses low, glass and matte-black obstacles (Phase 11) | Supervised runs only, with the pad in hand (twist_mux override, B estop, Back disarm); `max_radius` / `bounds_file` keep it away from stairs and open doors; wheels-up first |
| SLAM loop closures shift the map under the explorer: frontiers jump and goals land in walls (Phase 11) | Re-score every `replan_period` on the latest map and costmap; drop goals whose frontier vanished; blacklist only failed goals, by radius |
| Pi has no HTTPS route to GitHub / packages.ros.org on the hotspot (2026-11-29), so `deploy.sh` can't pull | Push the branch to the Pi over SSH (`git push riggu.local:riggu_ws <branch>`), then build there |
