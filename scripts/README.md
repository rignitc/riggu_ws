# scripts/

Host-side tooling.

| Script | Use |
|---|---|
| `riggu` (+ `riggu_cli/`, root symlink `./riggu`) | One CLI for common tasks; `riggu` lists them, `riggu <cmd> --help` for options. See below |
| `setup_host_tools.sh [--no-gpu] [--no-gh]` | Run with sudo on any Ubuntu dev host, including WSL2: Docker Engine + buildx/compose, NVIDIA Container Toolkit (auto-detected), `gh`. On WSL it also strips Docker Desktop's `credsStore` and context from `~/.docker/config.json` (backup kept) |
| `setup_local.sh --profile robot\|dev [--no-tailscale] [--drivelink-port P]` | Native Ubuntu 24.04 install, as your user (uses sudo). Both: ROS apt (`ros2-apt-source`), DriveLink apt (key pinned), Jazzy stack, rosdep for `src/`. `robot` (Pi): ros-base, DriveLink agent/cli, Tailscale (`--install-only`), `config/udev/`, `/etc/drivelink/agent.json` from `config/drivelink/` (port: `--drivelink-port` or the only `/dev/drivelink/*`; restarts the agent only on change), Bluetooth/joystick, chrony, avahi, groups (`dialout`, `drivelink`, `input`, `bluetooth`), units from `src/riggu_bringup/systemd/` (enables `rmw-zenohd`, `drivelink-agent`). `dev`: desktop-full, Gazebo Harmonic |
| `env.sh <sim\|remote\|robot> [--no-router]` | **Source it.** Sources Jazzy and the workspace, sets `RMW_IMPLEMENTATION=rmw_zenoh_cpp` and the profile's `ZENOH_CONFIG_OVERRIDE` (see `config/README.md`). `sim` starts a local `rmw_zenohd` if none is listening |
| `docker_run.sh [--build] [--display M] [--gpu M] [--write-override] [cmd…]` | Runs the dev/sim container with auto-detected display and GPU (see `docker/README.md`) |
| `deploy.sh [--remote] [--ws P] [--no-pull] [--no-restart]` | On the Pi (or `--remote` over SSH, workspace `~/riggu_ws`): refuse a dirty tree, `git pull --ff-only`, rosdep, `colcon build` against Jazzy only (clears inherited prefix paths; skips `riggu_gazebo`), restart `riggu-base` if installed |
| `save_map.sh [--dir D] [--force] <name>` | Run where slam_toolbox runs (the Pi). `map_saver_cli` → `<name>.yaml/.pgm` (for AMCL) and `/slam_toolbox/serialize_map` → `<name>.posegraph/.data`, in `${RIGGU_MAP_DIR:-~/riggu_maps}`. Refuses to overwrite without `--force` |
| `setup_tailscale.sh [--install-only] [--hostname N]` | Pi (Ubuntu 24.04): installs Tailscale from its apt repo and joins as `tag:robot` with routes, DNS and Tailscale SSH off. Interactive URL login as the riggu tailnet admin |
| `windows/riggu_portproxy.ps1 [-Remove]` | Windows, run as admin. Resolves `riggu.local` and adds portproxy rules `127.0.0.1:2222 → Pi:22` and `127.0.0.1:17447 → Pi:7447` and `127.0.0.1:47620 → Pi:47620` (DriveLink app), because WSL mirrored mode can't reach the hotspot subnet. Offline fallback (SSH alias `riggu-local`). Re-run if the Pi's IP changes |

`env.sh` also puts `scripts/` on PATH (so `riggu` works without `./`) and sources `riggu-completion.bash`.

## riggu

Python ≥ 3.12, stdlib only; delegates to the scripts above.

**Context** (`RIGGU_CONTEXT` overrides it):

| Context | Detected by | ROS commands |
|---|---|---|
| `host` | no `/opt/ros/jazzy` (the WSL dev host) | re-run in the dev container: `docker exec` into the running `dev` container whose `/ws` is this checkout (signals relayed), else `docker_run.sh` |
| `container` | `RIGGU_CONTAINER=1` (compose) or `/.dockerenv` | direct, profile `sim` |
| `native` | `/opt/ros/jazzy` | direct, profile `sim`; refuses if another `ROS_DISTRO` is sourced |
| `robot` | aarch64 + `riggu-base.service` or `/etc/drivelink` | direct, profile `robot` |

Host-side commands (`doctor`, `clean`, `hooks`, `new`, `pr`, `robot` except `robot rviz`) run where invoked.

**Commands:**

| Group | Commands |
|---|---|
| Setup | `setup` (host: `setup_host_tools.sh` if Docker/gh missing, image; native: `setup_local.sh --profile dev`; then `deps`, `build`, `doctor`), `deps` (vcs import + rosdep), `doctor [--no-robot]`, `shell` |
| Build and test | `build [PKG…]` (`--packages-up-to`; Jazzy only, like `deploy.sh`), `clean [PKG…]`, `test [PKG…] [--sim] [--no-build]`, `lint [--staged\|--all] [--fix]` (ruff, shellcheck, xmllint, yamllint; without `--staged` also `colcon test -L linter` of touched packages), `ci [--no-deps] [--no-sim]` (`ci.yml` steps, fresh headless container), `hooks install\|uninstall` |
| Simulation | `sim [--headless] [--no-rviz] [--world W]`, `slam`, `nav --map NAME\|PATH [--slam]`, `explore [start\|stop] [--max-radius R] [--bounds F] [--name N] [--time-limit S]` (maps → `maps/`), `teleop [--speed] [--turn]` (→ `/cmd_vel_key`, sim only), `rviz [sim\|nav\|slam\|explore\|model]`, `map save NAME [--force]` (→ `maps/`) |
| Robot | `robot deploy\|ssh\|status\|logs [-f] [--launch]\|restart\|rviz [--offline]\|slam\|nav --map M\|explore [--max-radius R …]\|stop\|attach`, `robot map list\|save\|fetch`. `slam`/`nav`/`explore` ask y/N and run in the Pi's tmux session `riggu-launch` (log `/tmp/riggu-launch.log`). Nothing arms or starts exploration (the pad does: LB + Y) |
| Contributing | `new PKG [--python]`, `pr [--draft] [--no-checks]` |

`--map NAME` looks in `maps/` (git-ignored; `riggu map save`, `riggu robot map fetch`), then `riggu_navigation/maps`. Hidden helpers for VS Code and bash completion: `_complete`, `_env FILE`. Tests: `python3 -m pytest scripts/riggu_cli/tests` (CI job `python`).

All scripts are idempotent and support `--help`. Remote Pi: SSH host `RIGGU_HOST` (default `riggu.local`, mapped by `~/.ssh/config` to the Pi's tailnet name), zenoh `RIGGU_ZENOH_ENDPOINT` (default derived from that `HostName`, port 7447).
