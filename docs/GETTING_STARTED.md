# Getting started with riggu

This guide takes you from a fresh clone to a running simulation, a change of your own, passing tests and a pull request. The robot comes last. Every step is one `riggu` command, and each has a VS Code task of the same name.

You don't need to know ROS 2 or Docker to follow it. Where something is worth knowing, a short "Why" note explains it.

## Contents
1. [What you need](#1-what-you-need)
2. [Get the code and set up](#2-get-the-code-and-set-up)
3. [Build](#3-build)
4. [Drive the robot in the simulator](#4-drive-the-robot-in-the-simulator)
5. [Make a map and navigate](#5-make-a-map-and-navigate)
6. [Use VS Code](#6-use-vs-code)
7. [Make a change](#7-make-a-change)
8. [Test, lint, open a pull request](#8-test-lint-open-a-pull-request)
9. [Work with the real robot](#9-work-with-the-real-robot)
10. [When something goes wrong](#10-when-something-goes-wrong)

## 1. What you need

- **A Linux shell:** Windows 11 with WSL2 (Ubuntu), or an Ubuntu desktop. Run every command in that shell, from the repo folder.
- **About 15 GB of free disk** for the development image.
- **Git and a GitHub account.** `riggu setup` installs the GitHub CLI (`gh`). Run `gh auth login` once afterwards.
- **VS Code** (optional) with the WSL extension on Windows.
- **For the robot only (section 9):**
  - a Tailscale share of the robot;
  - your SSH key on the Pi;
  - a `riggu.local` entry in `~/.ssh/config` (ask the maintainer; see `config/README.md`).

> **Why a container?** riggu uses ROS 2 **Jazzy**, which runs on Ubuntu 24.04. Your machine may run a different Ubuntu or ROS version. `riggu` does the build-and-run work inside a Docker container that has exactly the right versions. You type commands on your machine as normal, and `riggu` forwards them into the container. Never `source` another ROS installation (for example `/opt/ros/lyrical`) in the shell you use for riggu.

## 2. Get the code and set up

```bash
git clone https://github.com/taruntom1/riggu_ws.git
cd riggu_ws
./riggu setup
```

`setup` does four things:
1. It installs Docker Engine, the NVIDIA container toolkit (if you have an NVIDIA GPU) and `gh`. This step asks for your password once.
2. It builds the development image. The first time takes a while.
3. It downloads the extra source packages (`riggu.repos`) and installs the system dependencies (`rosdep`).
4. It builds the workspace (see section 3).

If `setup` tells you to log out and back in (Docker group membership), do that, then run `./riggu setup` again.

Then check everything:

```bash
./riggu doctor --no-robot
```

Every line should say `ok`. Each `FAIL` or `WARN` line comes with a `fix:` line telling you what to run.

Type `./riggu` on its own at any time to list every command. `./riggu <command> --help` shows that command's options. Inside the container, `riggu` without `./` also works.

## 3. Build

```bash
./riggu build
```

This runs `colcon build` (the ROS 2 build tool) on everything in `src/`. You rebuild after adding files, changing `CMakeLists.txt` or `package.xml`, or pulling new code.

You don't need to rebuild after editing an existing Python file, launch file or `config/*.yaml`: the build symlinks them. Just restart what you were running.

`./riggu build riggu_teleop` builds one package and what it depends on. `./riggu clean` deletes all build output, if you ever need a fresh start.

## 4. Drive the robot in the simulator

```bash
./riggu sim
```

Gazebo (the simulator) opens with a four-room house, and RViz (the ROS visualiser) opens with the robot's laser scan. Leave this terminal running. **Ctrl-C** in it stops the simulation.

In a **second terminal** (also in the repo folder):

```bash
./riggu teleop
```

Keep the teleop terminal focused while you drive:

| Key | Motion |
|---|---|
| `i` / `,` | forward / backward |
| `j` / `l` | turn left / right |
| `u` `o` `m` `.` | curves |
| `k` (or any other key) | stop |
| `q` / `z` | all speeds up / down by 10 % |
| Ctrl-C | quit |

The robot drives only while you press keys: commands time out after half a second. It also refuses to drive into walls. That's the collision monitor, the same safety layer the real robot runs.

> **How the commands flow:** keyboard → `/cmd_vel_key` → `twist_mux`, which picks the highest-priority active input (stop latch > gamepad > keyboard > Nav2) → collision monitor → wheel controller. The simulator and the real robot use the same configuration files.

`./riggu sim --headless` runs without any windows. That's useful on slow machines and in tests.

## 5. Make a map and navigate

With `riggu sim` running:

```bash
./riggu slam                 # terminal 2: mapping; RViz shows the map growing
./riggu teleop               # terminal 3: drive through every room
./riggu map save myhouse     # terminal 4, when the map looks complete
```

Stop `slam` (Ctrl-C), then navigate on your map:

```bash
./riggu nav --map myhouse    # or --map house, the reference map in the repo
```

In RViz:
1. **2D Pose Estimate:** click and drag where the robot is (it starts near the map origin) to tell it where it is.
2. **Goal Pose:** click where it should go. Nav2 plans a path and drives there.

Maps you save go to `maps/` in the repo. That folder is git-ignored, so maps never end up in a commit.

### Let the robot map by itself

Instead of driving with `riggu slam` + `riggu teleop`, the explorer can map the house for you. With `riggu sim` running (and no `slam` or `nav`):

```bash
./riggu explore              # terminal 2: Nav2 + SLAM + the explorer, with RViz
./riggu explore start        # terminal 3, once RViz shows the map
```

The explorer drives to the nearest unexplored edge of the map (a *frontier*: green in RViz) again and again. When nothing reachable is left, it drives back to where it started and saves the map to `maps/explore_<date>_<time>`. `./riggu explore stop` stops it early. Options: `--max-radius 3` keeps it within 3 m of the start, `--name myhouse` names the map.

## 6. Use VS Code

Open the repo folder in VS Code. On Windows, use **WSL: Open Folder in WSL** first. Install the recommended extensions when VS Code offers them.

- **Tasks:** Ctrl+Shift+P → *Tasks: Run Task* lists every `riggu` command (`riggu: sim`, `riggu: teleop (keyboard)`, `riggu robot: status`, …). Ctrl+Shift+B builds. Tasks that need a package or map name show a picker.
- **Dev container (optional):** Ctrl+Shift+P → *Dev Containers: Reopen in Container*. VS Code then runs inside the Jazzy container: Python auto-completion knows the ROS packages, and the debugger works. Tasks behave the same either way.
- **Debugging a node** (dev container):
  1. Open `src/riggu_teleop/riggu_teleop/stop_latch.py`.
  2. Click left of a line number in `publish()` to set a breakpoint.
  3. In *Run and Debug*, pick **Python: current file as a ROS node** and press F5.

  It stops at your breakpoint ten times a second. *ROS: debug a launch file* does the same for a whole launch file.

Formatting is never applied on save (the ROS linters have their own style). Use Shift+Alt+F to format a file with ruff.

## 7. Make a change

**Change a parameter.** Node settings live in each package's `config/*.yaml`. Launch files only wire nodes together. For example, the keyboard's speed limits are `--speed`/`--turn` options (`./riggu teleop --speed 0.3`). The pad's speeds are in `src/riggu_teleop/config/joy_generic.yaml`. Edit a yaml, restart the launch, and see the effect.

**Add your own package:**

```bash
./riggu new riggu_hello --python
./riggu build riggu_hello
./riggu test riggu_hello
```

`riggu new` creates a package that already follows the repo's conventions (`src/CLAUDE.md`):
- a launch file that passes `use_sim_time`;
- parameters in `config/`;
- an example node that publishes `~/hello`;
- a unit test;
- the ROS linters;
- README and CLAUDE.md stubs.

Try it out:

```bash
./riggu shell                                    # a shell in the container
ros2 launch riggu_hello riggu_hello.launch.py    # in that shell
```

Then, in another `./riggu shell`:

```bash
ros2 topic echo /riggu_hello/hello
```

Without `--python`, `riggu new` makes a config/launch-only package, for wiring existing upstream nodes. The repo prefers upstream packages over custom code.

## 8. Test, lint, open a pull request

```bash
./riggu test                 # build, run every package's tests and linters, print the results
./riggu test riggu_hello     # one package
./riggu lint                 # quick style checks on the files you changed
./riggu lint --fix           # let ruff fix what it can
./riggu ci                   # the full CI run (GitHub Actions) locally, including the Gazebo smoke test
```

`./riggu hooks install` (optional, once) runs a fast `riggu lint --staged` before every commit. `git commit --no-verify` skips it once.

**Pull requests.** Never commit to `main`: work on a branch and open a pull request. Plan phases use the branch name `phase/<n>-<slug>`.

```bash
git switch -c my-change
git add -A && git commit -m "riggu_hello: say hello"
./riggu pr                   # lint + test, push the branch, open the PR on GitHub
```

`riggu pr` refuses to run on `main` or with uncommitted changes. If the PR already exists, the push simply updates it. CI runs on every PR, and the maintainer merges.

## 9. Work with the real robot

**Safety first:**
- `riggu` never arms the motors.
- Arming is done on the gamepad, with the robot in view: hold **LB + Start** for one second.
- **Back** disarms, and **B** toggles the stop latch. Both also stop exploration.
- The robot moves only while LB (or RB, turbo) is held, and the pad always overrides Nav2.
- The first run of any new configuration happens with the wheels off the ground.

Check that you can reach the robot:

```bash
./riggu doctor               # adds ssh and zenoh checks against the Pi
./riggu robot status         # services, launch session, power supply
./riggu robot logs -f        # riggu-base log (Ctrl-C to stop following)
```

The Pi starts `riggu-base` on boot, which brings up the drive (**disarmed**), lidar, IMU fusion and the gamepad.

| Task | Command |
|---|---|
| Update the Pi after your change is merged | `./riggu robot deploy` (the Pi pulls the branch it has checked out, normally `main`) |
| Watch the robot from your laptop | `./riggu robot rviz` (offline hotspot: `--offline`) |
| Map a room | `./riggu robot slam`, drive with the pad, then `./riggu robot map save room2` |
| Navigate on a saved map | `./riggu robot nav --map room2`, then 2D Pose Estimate and Goal Pose in `./riggu robot rviz` |
| Let it map a room by itself | `./riggu robot explore --max-radius 4`, arm, then hold **LB + Y** for one second (again to stop). It returns to its start and saves `~/riggu_maps/explore_<date>_<time>`. Watch with `./riggu robot rviz explore`, pad in hand |
| See or stop the running slam/nav/explore | `./riggu robot logs --launch -f`, `./riggu robot stop` |
| Copy a map to your laptop | `./riggu robot map fetch room2` (lands in `maps/`; usable with `./riggu nav --map room2` in sim) |
| Restart the base | `./riggu robot restart` (it comes back disarmed) |
| A shell on the Pi | `./riggu robot ssh` |

`robot slam`, `robot nav` and `robot explore` ask before starting. They keep running on the Pi in the background (a `tmux` session), so closing your laptop doesn't stop them; `robot stop` does. Keyboard teleop is simulator-only: on the robot, drive with the pad.

Shut the Pi down with `./riggu robot ssh sudo poweroff` before cutting power.

## 10. When something goes wrong

1. Run `./riggu doctor`. It names the problem and the fix.
2. Look up the symptom in [docs/TROUBLESHOOTING.md](TROUBLESHOOTING.md): zenoh connectivity, WSL names, clocks, the gamepad, DriveLink, USB, Nav2.
3. Common cases:
   - *Another ROS is sourced in this shell:* open a new terminal, without `source /opt/ros/<other>/setup.bash` in it.
   - *`docker buildx` broken:* Docker Desktop leftovers; `doctor` prints the one-line fix.
   - *No windows appear (Gazebo/RViz):* `doctor` reports the display. On WSL, update WSL (`wsl --update` in Windows) for WSLg.
   - *Robot commands fail inside the dev container:* the container was created before it mounted your `~/.ssh`. Rebuild or restart it.
   - *Something is still running after you closed its terminal:* `./riggu shell`, then `pkill -f "ros2 launch"`.

More detail: [README.md](../README.md) (overview and expert quickstarts), [docs/TUNING.md](TUNING.md) (every tunable value and where it comes from), [scripts/README.md](../scripts/README.md) (all scripts and `riggu` commands).
