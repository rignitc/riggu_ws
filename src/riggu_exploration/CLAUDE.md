# riggu_exploration

- **C++ by the user's choice** (Phase 11), the one exception to "custom code in Python" (`src/CLAUDE.md`). Keep the search logic in `frontier_core` (no ROS): gtest covers it on synthetic grids. The node only wires ROS to it.
- **Never arms.** Start needs `diff_drive_controller` active (`require_armed`); a disarm or `/estop` true stops it and cancels the goal. Arming stays with `riggu_teleop/arm_switch`. `riggu robot …` may launch the explorer but never calls `~/start` (Phase 10 rule).
- **Pad buttons** live in `riggu_teleop/config/joy_generic.yaml` (`explorer` section), which `explore.launch.py` loads as a second params file; no indices here (`test_exploration_config` checks the yaml keys match the node).
- **Inputs:** `/map` (slam_toolbox) for frontiers; `/global_costmap/costmap_raw` (raw costs) for the wavefront. The global costmap must keep `track_unknown_space: true`, or unknown space looks free and the wavefront walks into it.
- **`max_cost` comes from the footprint:** yaml `0` → the launch sets the inflation cost at the circumscribed radius (robot.yaml + nav2 inflation). Never use 253: Nav2's inscribed radius on riggu is 7.5 cm (axle at the front), and goals that close to walls fail in MPPI. Goal cells are always below `max_cost`, and the wavefront's escape from an inflated start cell is capped (`escape_distance`): uncapped, it ran along a whole inflated band and sent the robot next to a sofa, where the collision monitor blocked every recovery.
- **Nav2 only:** goals go to `navigate_to_pose`; the explorer never publishes velocities. The pad override and collision monitor are unchanged.
- **Saving** goes through a `map_saver` server (this launch) and `/slam_toolbox/serialize_map` on the machine that runs them (the Pi). Thresholds match `scripts/save_map.sh`; existing names are never overwritten.
- **Lifecycle:** `lifecycle_manager_exploration` (map_saver) has no bond, like the rest of Nav2 here.
- **Style:** C++17, ament_uncrustify/cpplint (`ament_uncrustify --reformat src/riggu_exploration`).
- **Mock test** (`test_explore_mock.py`, `ROS_DOMAIN_ID` 91) explores only the spawn room (bounds polygon), in real time (~2 min); keep its `TIMEOUT` above `TIME_LIMIT` + return. The whole-house run is a Gazebo check: the mock MPPI loop runs slower and once drove into the 0.85 m dead end by the kitchen table, and Nav2 couldn't recover.
