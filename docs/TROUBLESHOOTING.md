# Troubleshooting

Symptom → check → fix. Pi commands assume `source ~/riggu_ws/scripts/env.sh robot`; laptop commands run in the container.

## Zenoh connectivity

| Symptom | Check | Fix |
|---|---|---|
| Laptop sees no topics | `source scripts/env.sh remote` prints the endpoint; `nc -vz <host> 7447` from WSL; on the Pi `systemctl status rmw-zenohd` | Start the router (`sudo systemctl restart rmw-zenohd`). Offline: `export RIGGU_ZENOH_ENDPOINT=tcp/127.0.0.1:17447` before sourcing, and re-run `scripts/windows/riggu_portproxy.ps1` as admin |
| `ros2 topic list` works but `hz`/`echo` print nothing for a few seconds | Normal: a fresh CLI session needs ~5–10 s to discover over zenoh | Give `ros2 topic hz` a 20 s window (`timeout 20 ros2 topic hz -w 20 /scan`) |
| Sim container sees the robot (or the reverse) | `echo $ZENOH_CONFIG_OVERRIDE` | `sim` is isolated: no connect, no multicast. Use one profile per shell |
| Nodes on the Pi can't see each other | `ss -ltn 'sport = :7447'` on the Pi | Every Pi session connects to the local router; `rmw-zenohd` must be up before `riggu-base` (the unit orders it) |
| `Received Data for unknown expr_id` errors | rmw_zenoh log noise when a session joins or leaves mid-stream | Harmless |
| Laptop can't be reached from the Pi | By design: the Tailscale share is one-way | The `remote` profile is client mode; the laptop always connects to the Pi |

## WSL, mDNS and Tailscale names

- WSL doesn't resolve `.local` (no mDNS in the distro). `~/.ssh/config` maps `riggu.local` (and `riggu`) to the Pi's full tailnet name, and `env.sh remote` derives the zenoh endpoint from `ssh -G $RIGGU_HOST`. Use the **full** tailnet name: the personal tailnet may hold a stale machine also called `riggu`.
- Windows resolves `riggu.local` over mDNS on the hotspot (avahi on the Pi). `riggu_portproxy.ps1` uses that. Re-run it when the Pi's hotspot IP changes.
- Tailscale on Windows is visible to WSL through `networkingMode=Mirrored`. If `ssh riggu.local` times out: is the Windows Tailscale client connected? Is the share still accepted? Is the Pi online (`tailscale status` on the Pi over `ssh riggu-local`)?
- The Pi sometimes drops off both paths for a minute (Wi-Fi). Wait, and check `uptime` once it is back: no reboot means it was the network.
- Long SSH commands that run ROS CLIs can hang when the link drops. On the Pi, start long jobs with `setsid nohup … &` and read their output file afterwards.

## Clocks

| Symptom | Check | Fix |
|---|---|---|
| Laptop teleop does nothing; the drive logs `Velocity command timed out` | `date` on both ends (`cmd_vel_timeout` 0.5 s uses the twist stamp) | Windows: Settings → Time → *Sync now*, or point w32time at a better NTP server (WSL follows Windows). The Pi runs chrony |
| RViz TF warnings, zenoh rejects timestamps | Skew of a second or less | RViz goals still work (stamped in the past). Fix the Windows clock as above |

## Gamepad

- **USB pad:** plug it in, `ls /dev/input/js0`, `ros2 topic echo /joy`. The user must be in `input` (`setup_local.sh` adds it; log out and back in).
- **Bluetooth re-pairing:** after a pad reset, or when it pairs but no `js*` appears:
  ```bash
  bluetoothctl remove XX:XX:XX:XX:XX:XX
  bluetoothctl   # power on, agent on, default-agent, scan on, pair, trust, connect (riggu_teleop/README.md)
  ```
  If a clone never creates an input device, set `ClassicBondedOnly=false` in `/etc/bluetooth/input.conf`, then `sudo systemctl restart bluetooth`. `trust` makes it reconnect after a reboot.
- **Wrong buttons:** remap with `ros2 topic echo /joy` (`riggu_teleop/README.md`, *Mapping a new pad*), then restart `riggu-base`.
- **Pad does nothing:** a deadman (LB or RB) must be held; the stop latch (B) may be on (`ros2 topic echo /estop --once`); the drive may be disarmed (LB + Start for 1 s).

## DriveLink and the drive

| Symptom | Check | Fix |
|---|---|---|
| Arm combo does nothing | `ros2 control list_controllers`; `ros2 control list_hardware_components` | Hardware `unconfigured` after a link loss: the arm combo runs `recover` first, or `ros2 service call /drivelink_diagnostics/recover std_srvs/srv/Trigger '{}'` (stays disarmed) |
| Faults on the board | `ros2 topic echo /diagnostics --once` | `ros2 service call /drivelink_diagnostics/ack_fault std_srvs/srv/Trigger '{}'` |
| Link drops when Nav2 or SLAM starts or stops | `journalctl -u riggu-base` (`Overrun`, stale sample); `systemctl show riggu-base -p LimitRTPRIO` | The unit needs `LimitRTPRIO=99`. Re-run `setup_local.sh --profile robot` after a unit change (`deploy.sh` doesn't install units) |
| `riggu-base` fails at start | `journalctl -u riggu-base -b`; `systemctl status drivelink-agent`; `ls /dev/drivelink/` | Board on USB? Token readable (user in `drivelink`)? |

## USB drops and power

- **Symptoms:** C1 `error -71` or "disabled by hub (EMI?)" in `dmesg`, or the DriveLink CH343 re-enumerating under motor load. `sllidar_node` respawns and `/dev/rplidar` follows. A stale `/scan` (> 1 s) makes the collision monitor stop the robot.
- **Fix:** short shielded USB cables with ferrites, and motor power wiring routed away from USB.
- **Power:** `vcgencmd get_throttled` should read `0x0`. `0x50000` means under-voltage since boot: use a proper 5 V / 5 A supply. Under-voltage also drops USB devices.

## Navigation

| Symptom | Cause | Fix |
|---|---|---|
| Nav2 never becomes active | The global costmap waits for `map → odom` (600 s) | RViz *2D Pose Estimate* (AMCL has no initial pose). Past 600 s, restart the launch |
| Goal aborted at once | BT server timeout too short, or no path | Keep `default_server_timeout` ≥ 200 ms; check the planner log and the costmap in RViz |
| Robot stops for no visible reason | `ros2 topic echo /collision_monitor_state` | An obstacle in the Stop zone, or a stale scan. Drive away from it; turning in place checks only the footprint + 3 cm |
| Robot hits low objects | The C1 scans one plane ~14 cm up | Known limitation; anything lower, matte black or glass is invisible |
| A launch started over SSH won't stop | Background jobs ignore SIGINT | Start with `setsid`, stop with SIGTERM to the process group; SIGKILL a node stuck in shutdown |
| Explorer won't start (pad or `explore start`) | Not armed, Nav2 not up yet, or no `map → base_footprint` | Arm first (LB + Start); wait for `bt_navigator` active; `ros2 topic echo /explorer/state`. The launch log says why |
| Exploration stops by itself | Disarm, `/estop`, or LB + Y held again | Re-arm, release the latch, then LB + Y |
| Finishes with rooms unexplored | Their frontiers are under `min_frontier_size`, outside `max_radius`/bounds, behind inflated doorways, or blacklisted after failed goals | RViz *Frontiers* (grey = unreachable, spheres = blacklist); lower `min_frontier_size`, widen the bounds, or drive closer with the pad and restart |
| Same goal tried over and over | Goals keep getting preempted (`switch_margin` too small) | Raise `switch_margin` |

## riggu CLI and the dev container

| Symptom | Check | Fix |
|---|---|---|
| A `riggu` command fails before doing anything | `./riggu doctor` | Follow its `fix:` lines |
| `docker buildx` fails with `input/output error` | `ls -l /usr/local/lib/docker/cli-plugins` (Docker Desktop leftovers pointing at `/mnt/wsl/docker-desktop`) | `ln -s /usr/libexec/docker/cli-plugins/docker-buildx ~/.docker/cli-plugins/docker-buildx` |
| `riggu robot …` fails in the devcontainer with no `~/.ssh` | The container predates the `~/.ssh` mount | Rebuild/restart the container (`scripts/docker_run.sh` writes the mount) |
| A launch keeps running after its terminal closed | `./riggu shell`, `pgrep -af "ros2 launch"` | `pkill -INT -f "ros2 launch"`. `riggu` relays SIGINT/SIGHUP/SIGTERM into `docker exec`, but a killed (`-9`) client can't |
| `riggu` exec'd into the wrong container | It picks the running `dev` container whose `/ws` is this checkout | Stop the other one, or `RIGGU_CONTEXT=container` inside a container |
| A pre-commit hook blocks a commit in an old branch | The hook skips checkouts without `./riggu` | `riggu hooks uninstall` (hooks are shared by all worktrees) |

## Deploy and build

- **Never source `/opt/ros/lyrical`** on the dev host. Build in the container (`scripts/docker_run.sh`).
- **Pi without HTTPS to GitHub** (some hotspots): `git push riggu.local:riggu_ws <branch>` from the laptop, then on the Pi `git checkout <branch> && scripts/deploy.sh --no-pull`. `vcs import` needs GitHub too, so skip it while offline.
- **`deploy.sh` refuses to run:** the Pi checkout is dirty. Commit or discard the changes there first.

## Sim

- **Gazebo hangs on Ctrl-C** (`NodeShared::Publish() Error: Interrupted system call`): kill it with `pkill -9 -f 'gz sim'`.
- **Slow sim:** run `headless:=true` with no RViz. Check the real-time factor with `gz topic -e -n 1 -t /stats | grep real_time_factor`.
- **Two sims collide** (tests, parallel runs): give each its own `GZ_PARTITION` and `ROS_DOMAIN_ID`.
