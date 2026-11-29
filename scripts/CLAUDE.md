# scripts/

- **riggu CLI (`riggu`, `riggu_cli/`):** Python ≥ 3.12, stdlib only, no install step; it must run on the host without ROS. One module per group; each command declares where it runs (`HOST`, or `ROS`: forwarded into the container from the host). Wrap existing scripts rather than duplicating them. Style matches ament flake8 (`ruff.toml`). Cover new behaviour in `riggu_cli/tests/`. Robot commands never arm DriveLink, send goals or start tours; launches on the Pi ask y/N. `riggu teleop` stays sim-only. Keep `.vscode/tasks.json` in sync with the commands.
- **Bash style:** `#!/usr/bin/env bash`, `set -euo pipefail`, shellcheck-clean, and `--help` on every script.
- **Setup and deploy scripts:** they must be idempotent and refuse to run on anything but Ubuntu 24.04 (check `/etc/os-release`). The exception is `setup_host_tools.sh`, which runs on any Ubuntu, because the dev host is 26.04.
- **`setup_local.sh --profile robot|dev`:**
  - `robot` (Pi): no Gazebo.
  - `dev`: desktop-full and Gazebo Harmonic.
  - It installs udev rules from `config/udev/` and systemd units from `src/riggu_bringup/systemd/`.
- **`env.sh <sim|remote|robot>`** is sourced, not executed. It sets `RMW_IMPLEMENTATION=rmw_zenoh_cpp` and the profile's `ZENOH_CONFIG_OVERRIDE` on top of rmw_zenoh's defaults. `sim` starts a local router; switching profile stops the ros2 daemon.
- **`deploy.sh`** runs on the Pi (or `--remote`). It refuses a dirty tree, then pulls, imports `riggu.repos`, runs rosdep, builds (skipping `riggu_gazebo`), and restarts `riggu-base`. It clears the ROS/colcon prefix variables first, so a workspace sourced by the calling shell never ends up chained into `install/setup.sh`.
- **`save_map.sh`** runs where slam_toolbox runs (the Pi for the real robot): the pose graph is written by slam_toolbox on its own filesystem. Real maps stay in `~/riggu_maps`, never in the repo.
- **Package lists:** the ROS apt list in `setup_local.sh` mirrors `docker/Dockerfile`. Change both together.
- **Secrets:** never print, copy, or commit `/etc/drivelink/token`.
