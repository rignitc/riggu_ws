# riggu_ws

ROS 2 Jazzy workspace for **riggu**, a differential-drive robot:

| Area | Components |
|---|---|
| Compute | Raspberry Pi 5, Ubuntu 24.04 |
| Motors, encoders, IMU | [DriveLink](https://drivelinkorg.github.io/drivelink_v2/) ESP32-S3 (ros2_control), BNO055 |
| Lidar | RPLIDAR C1 |
| Middleware | rmw_zenoh |
| Simulator | Gazebo Harmonic |

**Stack**

| Function | Implementation |
|---|---|
| Odometry | `diff_drive_controller` (velocity mode) fused by a `robot_localization` EKF (wheel + BNO055 gyro; magnetometer yaw optional) |
| Mapping | `slam_toolbox` |
| Localisation | AMCL |
| Navigation | Nav2 (Smac 2D planner, MPPI controller), with collision monitor and waypoint following |
| Manual control | USB or Bluetooth gamepad on the Pi through `twist_mux`, with deadman, latching e-stop and pad arming |

**Complete Documentation & Beginner Guide (GitHub Pages):** [taruntom1.github.io/riggu_ws](https://taruntom1.github.io/riggu_ws/)

Quick local docs: [docs/GETTING_STARTED.md](docs/GETTING_STARTED.md) · [docs/STATUS.md](docs/STATUS.md) · [docs/IMPLEMENTATION_PLAN.md](docs/IMPLEMENTATION_PLAN.md) · [docs/TUNING.md](docs/TUNING.md) · [docs/TROUBLESHOOTING.md](docs/TROUBLESHOOTING.md).

## Layout
| Path | Contents |
|---|---|
| `src/riggu_description` | URDF/xacro; `mode:=real\|sim\|mock` hardware selection |
| `src/riggu_bringup` | Top-level launch, controllers, EKF, collision monitor, systemd |
| `src/riggu_gazebo` | Worlds, sim launch, bridges |
| `src/riggu_navigation` | SLAM, AMCL, Nav2, maps, waypoints |
| `src/riggu_teleop` | Joystick, twist_mux, stop latch |
| `src/riggu_exploration` | Frontier explorer: maps by itself, returns, saves |
| `docker/` | Jazzy + Gazebo dev/sim image, compose |
| `riggu`, `scripts/riggu_cli/` | `riggu` CLI: one command per common task; runs ROS commands in the Jazzy container from the dev host |
| `scripts/` | Setup (robot/dev), env, deploy, docker run |
| `.vscode/` | Tasks (each calls `./riggu`), debug configs, settings |
| `config/` | udev rules, Tailscale policy; zenoh profile notes |
| `riggu.repos` | Source deps (`sllidar_ros2` for the C1) → `src/external/` |

## Quickstart

### Docker sim (any Ubuntu host, WSL2 included)

```bash
./riggu setup                 # once: Docker Engine, NVIDIA toolkit, gh, dev image, riggu.repos, rosdep, build
./riggu doctor                # environment check, with a fix per failure
./riggu build                 # colcon build in the Jazzy container
./riggu sim                   # Gazebo + RViz; --headless for no GUI
./riggu teleop                # 2nd terminal: keyboard -> /cmd_vel_key (sim only)
./riggu nav --map house       # Nav2; RViz: 2D Pose Estimate at the spawn (map origin), then Goal Pose
./riggu explore               # instead of nav: autonomous mapping; then riggu explore start (map -> maps/)
./riggu test [--sim]          # colcon test + results; --sim adds the headless Gazebo smoke test
./riggu ci                    # the CI workflow locally
```

`./riggu` lists every command. From the dev host, ROS commands run in the dev container: `docker exec` into a running one for this checkout, else `scripts/docker_run.sh`. In the container, on native Jazzy and on the Pi they run directly. The plain `colcon`/`ros2` commands still work in `scripts/docker_run.sh` shells. VS Code: *Reopen in Container* (`.devcontainer/`) uses the same image; *Run Task* lists the `riggu` tasks.

### Native dev (Ubuntu 24.04 desktop)

```bash
scripts/setup_local.sh --profile dev        # Jazzy desktop-full, Gazebo Harmonic, Nav2, rosdep
mkdir -p src/external && vcs import --input riggu.repos src/external
source scripts/env.sh sim                   # Jazzy + workspace, local zenoh router
colcon build --symlink-install
```

### Pi setup (Ubuntu 24.04 server, user `riggu`)

```bash
git clone https://github.com/taruntom1/riggu_ws.git ~/riggu_ws && cd ~/riggu_ws
scripts/setup_local.sh --profile robot      # DriveLink board plugged in; log out and back in (groups)
scripts/setup_tailscale.sh                  # join the riggu tailnet (admin login URL)
scripts/deploy.sh                           # vcs import, rosdep, colcon build, restart riggu-base
```

On the laptop, map `riggu.local` to the Pi's tailnet name in `~/.ssh/config` (see `config/README.md`); offline, run `scripts/windows/riggu_portproxy.ps1` as admin and use `ssh riggu-local`. Pair a Bluetooth pad once (`riggu_teleop/README.md`); a USB pad needs nothing.

### Daily robot use

Power on: `riggu-base` starts the drive (**disarmed**), lidar, EKF and pad. Pad: hold LB + Start for 1 s to arm, Back to disarm, B for the stop latch; drive with LB (or RB, turbo) held; LB + Y for 1 s starts or stops exploration.

```bash
# laptop (riggu robot ... runs over SSH; never arms)
./riggu robot deploy                        # Pi pulls its checked-out branch, builds, restarts riggu-base
./riggu robot status                        # services, launch session, power; logs [-f] [--launch]
./riggu robot slam                          # asks, then slam_toolbox on the Pi (tmux riggu-launch); map with the pad
./riggu robot map save room1                # -> Pi ~/riggu_maps/room1.*; map fetch room1 -> maps/
./riggu robot nav --map room1               # asks, then Nav2 on the Pi
./riggu robot explore [--max-radius 4]      # asks, then exploration on the Pi; arm, then LB + Y (1 s) starts/stops it
./riggu robot rviz                          # RViz over zenoh (remote profile; --offline via the hotspot)
./riggu robot stop                          # end the slam/nav/explore launch
ros2 run riggu_navigation waypoints ~/riggu_maps/<tour>.yaml [--loop]   # on the Pi (source scripts/env.sh robot)
```

Arm only with the robot in view; the pad's deadman overrides Nav2 at any time, and the collision monitor sits before the motors. Shut down with `sudo poweroff` on the Pi.
