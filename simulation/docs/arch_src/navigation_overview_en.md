# Navigation package (src/navigation) — Overview

This file describes which nodes, parameters and signals (topics, services, actions) are used by the `src/navigation` package. It also includes an overview diagram showing the main flows and the most important parameters.

## Brief summary

The `navigation` package uses the Nav2 framework (ROS2 Navigation Stack v2). It provides launch files, configuration files and composable nodes to start navigation (localization, planning, costmaps, controllers, behaviors, BT-based navigation).

Important directories:
- `launch/` — top-level and included launch files (e.g. `bringup.launch.py`, `navigation.launch.py`).
- `config/` — Nav2 parameter files: `nav2_params.yaml`, `nav2_controller_dwb.yaml`, `nav2_controller_teb.yaml`.
- `navigation/` — Python package (currently empty).


## Which nodes are launched

The launch files load multiple composable nodes into a `nav2_container` (rclcpp component container).
The main nodes (components) are:

- `map_server` (package: `nav2_map_server::MapServer`) — provides the map (loads map yaml).
- `amcl` (package: `nav2_amcl::AmclNode`) — AMCL localization (particle filter).
- `controller_server` (package: `nav2_controller::ControllerServer`) — local planner / controller (DWB or TEB plugin).
- `smoother_server` (package: `nav2_smoother::SmootherServer`) — path smoothing.
- `planner_server` (package: `nav2_planner::PlannerServer`) — global path planning (Navfn or other grid-based planners).
- `behavior_server` (package: `nav2_behaviors::BehaviorServer`) — behaviors (spin, backup, wait, ...).
- `bt_navigator` (package: `nav2_bt_navigator::BtNavigator`) — behavior tree + actions (navigate_to_pose, etc.).
- `waypoint_follower` (package: `nav2_waypoint_follower::WaypointFollower`) — follows waypoints.
- `velocity_smoother` (package: `nav2_velocity_smoother::VelocitySmoother`) — smooths `cmd_vel`.
- `lifecycle_manager_localization` / `lifecycle_manager_navigation` (package: `nav2_lifecycle_manager::LifecycleManager`) — manages lifecycle nodes (bringup / autostart).


## Important topics, services and actions (signal lines)

The launch and config files reveal these central topics/remappings:

- TF
  - `/tf`, `/tf_static` (remapped to `tf` / `tf_static` inside the namespace)
- LaserScan
  - `scan_raw` or `/scan_raw` — laser sensor topic, used by costmap/amcl
- Odometry
  - `odom` or `/odom` — odometry topic, used by planner/controller
- cmd_vel
  - `cmd_vel_nav` (internal remap for ControllerServer)
  - `cmd_vel` (final velocity topic, remapped by velocity_smoother)
- costmaps
  - `local_costmap/costmap_raw` — raw costmap topic (used by behavior_server parameter)
  - `local_costmap/published_footprint` — footprint topic
- map
  - `map` — topic for the global occupancy grid (map_server)

Services/Actions (important for Nav2):
- Nav2 Actions (via BT navigator / action servers):
  - `navigate_to_pose` (action)
  - `navigate_through_poses` (action)
  - Planner/controller services (clear costmap, get plan, etc.)

Remappings and composition:
- ControllerServer remapped: `cmd_vel` -> `cmd_vel_nav` (so velocity_smoother can listen on `cmd_vel_nav` and publish `cmd_vel`)
- VelocitySmoother remaps: `cmd_vel` -> `cmd_vel_nav` and `cmd_vel_smoothed` -> `cmd_vel`


## Important parameters (excerpt from `config/nav2_params.yaml`)

Note: Only the most important parameters are listed here; the full file contains many parameters per node.

- amcl:
  - `base_frame_id`: base_footprint
  - `global_frame_id`: map
  - `scan_topic`: scan_raw
  - `min_particles`, `max_particles`, `resample_interval` — particle filter settings
  - `initial_pose` — initial pose (x, y, yaw)

- local_costmap / global_costmap:
  - `update_frequency`, `publish_frequency`
  - `global_frame`, `robot_base_frame`
  - `rolling_window`, `width`, `height`, `resolution`
  - Plugins: `voxel_layer`, `inflation_layer`, `obstacle_layer`, `static_layer`
  - observation_sources -> `scan` (topic `/scan_raw`)

- planner_server:
  - `planner_plugins`: ["GridBased"]
  - GridBased.plugin: `nav2_navfn_planner/NavfnPlanner`
  - `tolerance`: 0.5

- controller_server (DWB/TEB in separate controller config files):
  - DWB (`nav2_controller_dwb.yaml`) — `max_vel_x`, `max_vel_theta`, `acc_lim_x`, `sim_time`, `critics` (PathAlign, GoalAlign, BaseObstacle, ...)
  - TEB (`nav2_controller_teb.yaml`) — `max_vel_x`, `max_vel_theta`, `acc_lim_x`, `optimization` weights, `teb_autosize`, `obstacle` params

- bt_navigator:
  - `global_frame`: map
  - `robot_base_frame`: base_footprint
  - `bt_loop_duration`, `default_server_timeout`
  - `plugin_lib_names`: list of BT nodes (actions/conditions used by Nav2 BT)

- velocity_smoother:
  - `smoothing_frequency`, `max_velocity`, `min_velocity`, `max_accel`, `max_decel`, `odom_topic`


## Overview diagram (signal flow)

The following diagram shows the main topics and parameter dependencies. It is drawn in ASCII/PlantUML-like style so it renders easily in Markdown.

```
                         +----------------+                 +----------------+
                         |   map_server   | --(map)------> | planner_server  |
                         | (nav2_map_srv) |                 | (Planner)       |
                         +----------------+                 +--------+-------+
                                   ^                                    |
                                   |                                    v
                                (yaml)                            (global plan)
                                   |                                    |
+-----------+    scan_raw   +------------+      cmd_vel_nav   +----------+---------+
| Laser    | -------------> | local_cost | -----------------> | controller_server  |
| /scan_raw|                | map plugin |                    | (DWB or TEB)       |
+-----------+               +------------+                    +----------+---------+
       |                           ^                                    |
       |                           |                                    v
       |                           |                               cmd_vel_smoothed --> (final cmd_vel)
       |                           |                                    |
       v                           |                                    v
+---------------+                  |                              +----------------+
|   amcl        | <--- odom ------ |                              | velocity_smoother|
| (localization)|                  |                              | (cmd_vel_nav -> cmd_vel)
+---------------+                  |                              +----------------+
                                    
Legend: -> topic flow, (param) config

```

Diagram notes:
- `map_server` provides the map (`map`) to the `planner_server`.
- `amcl` uses `scan_raw` and `odom` for localization and publishes /tf and pose in the `map` frame.
- `local_costmap` and `global_costmap` subscribe to `scan_raw` (observation_sources) to add obstacles to costmaps.
- `planner_server` creates a global plan that is consumed by `bt_navigator`/`controller_server`.
- `controller_server` (DWB or TEB) produces `cmd_vel_nav`. `velocity_smoother` reads `cmd_vel_nav` and publishes the smoothed `cmd_vel`.


## Parameter mapping (short mapping)

- `scan_raw` -> used in: `amcl.scan_topic`, `local_costmap.*.scan.topic`, `global_costmap.*.scan.topic`
- `map` -> `map_server` parameter `yaml_filename` (loaded via launch)
- `cmd_vel_nav` -> controller_server output (remapped `cmd_vel`), input for `velocity_smoother`
- `cmd_vel` -> robot base driver (final velocity command)


## Notes / Recommendations

- If you switch between DWB and TEB, set the `use_teb` launch argument accordingly. `navigation_base.launch.py` chooses the appropriate controller parameter file (`nav2_controller_teb.yaml` or `nav2_controller_dwb.yaml`).
- Make sure `scan_raw`, `odom` and TF are published correctly (names and frame-IDs in `nav2_params.yaml` should match your robot).
- `map_server` needs `yaml_filename` passed via launch arguments; the current launch configuration passes the path through the `map` argument.


## Files in the package (short listing)

- `launch/navigation.launch.py` — top-level launch, includes `slam/robot.launch` and `navigation/include/bringup.launch.py`.
- `launch/include/bringup.launch.py` — starts `nav2_container`, loads localization and navigation_base includes.
- `launch/include/localization.launch.py` — loads `map_server`, `amcl`, and `lifecycle_manager_localization` as composable nodes.
- `launch/include/navigation_base.launch.py` — loads controller, planner, behavior, BT navigator etc. into `nav2_container`.
- `config/nav2_params.yaml` — central parameters file for almost all nav2 components.
- `config/nav2_controller_teb.yaml` & `config/nav2_controller_dwb.yaml` — controller-specific parameter files.


## Changes / further work

- If you want, I can create the diagram as a PlantUML file (`.puml`) and/or render a graphic (SVG/PNG).
- I can also produce a detailed table of all parameters (the full `nav2_params.yaml`) if desired.


---

Document created from launch and config files under `src/navigation` on 21.10.2025.
