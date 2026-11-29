# riggu_ws

ROS 2 Jazzy workspace for **riggu**, a differential-drive robot:

| Area | Components |
|---|---|
| Compute | Raspberry Pi 5, Ubuntu 24.04 |
| Motors, encoders, IMU | [DriveLink](https://taruntom1.github.io/drivelink_v2/) ESP32-S3 (ros2_control), BNO055 |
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

Progress: [docs/STATUS.md](docs/STATUS.md). Plan: [docs/IMPLEMENTATION_PLAN.md](docs/IMPLEMENTATION_PLAN.md). Tuning: [docs/TUNING.md](docs/TUNING.md). Troubleshooting: [docs/TROUBLESHOOTING.md](docs/TROUBLESHOOTING.md).

## Layout
| Path | Contents |
|---|---|
| `src/riggu_description` | URDF/xacro; `mode:=real\|sim\|mock` hardware selection |
| `src/riggu_bringup` | Top-level launch, controllers, EKF, collision monitor, systemd |
| `src/riggu_gazebo` | Worlds, sim launch, bridges |
| `src/riggu_navigation` | SLAM, AMCL, Nav2, maps, waypoints |
| `src/riggu_teleop` | Joystick, twist_mux, stop latch |
| `docker/` | Jazzy + Gazebo dev/sim image, compose |
| `scripts/` | Setup (robot/dev), env, deploy, docker run |
| `config/` | udev rules, Tailscale policy; zenoh profile notes |
| `riggu.repos` | Source deps (`sllidar_ros2` for the C1) → `src/external/` |

## Quickstart

### Docker sim (any Ubuntu host, WSL2 included)

```bash
sudo scripts/setup_host_tools.sh            # once: Docker Engine, NVIDIA toolkit, gh
scripts/docker_run.sh                       # shell in the Jazzy image (built on first use; zenoh profile sim)
mkdir -p src/external && vcs import --input riggu.repos src/external
colcon build --symlink-install && source install/setup.bash
ros2 launch riggu_gazebo sim.launch.py      # Gazebo + RViz; headless:=true for no GUI
ros2 launch riggu_navigation navigation.launch.py use_sim_time:=true rviz:=true \
  map:=$(ros2 pkg prefix riggu_navigation)/share/riggu_navigation/maps/house.yaml
# RViz: 2D Pose Estimate at the spawn (map origin), then Goal Pose
colcon test && colcon test-result --verbose
RIGGU_SIM_TEST=1 colcon test --packages-select riggu_gazebo   # headless Gazebo smoke test
```

VS Code: *Reopen in Container* (`.devcontainer/`) uses the same image.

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

Power on: `riggu-base` starts the drive (**disarmed**), lidar, EKF and pad. Pad: hold LB + Start for 1 s to arm, Back to disarm, B for the stop latch; drive with LB (or RB, turbo) held.

```bash
# laptop: update the Pi once main has the change (the Pi pulls its checked-out branch)
scripts/deploy.sh --remote

# Pi (ssh riggu.local; source ~/riggu_ws/scripts/env.sh robot)
systemctl status riggu-base                 # journalctl -u riggu-base -f
ros2 launch riggu_navigation slam.launch.py             # map a room with the pad, then:
scripts/save_map.sh room1                               # -> ~/riggu_maps/room1.*
ros2 launch riggu_navigation navigation.launch.py map:=$HOME/riggu_maps/room1.yaml
ros2 run riggu_navigation waypoints ~/riggu_maps/<tour>.yaml [--loop]

# laptop, in the container: watch and send goals
source scripts/env.sh remote                # offline: RIGGU_ZENOH_ENDPOINT=tcp/127.0.0.1:17447 first
rviz2 -d "$(ros2 pkg prefix riggu_navigation)/share/riggu_navigation/rviz/navigation.rviz"
# 2D Pose Estimate, then Goal Pose or the Navigation 2 panel
```

Arm only with the robot in view; the pad's deadman overrides Nav2 at any time, and the collision monitor sits before the motors. Shut down with `sudo poweroff` on the Pi.
