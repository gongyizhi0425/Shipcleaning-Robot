# Navigation package (src/navigation) — Überblick

Diese Datei beschreibt, welche Nodes, Parameter und Signale (Topics, Services, Actions) im `src/navigation`-Paket verwendet werden. Zusätzlich gibt es ein Übersichtsdiagramm, das die Hauptflüsse und die wichtigsten Parameter zeigt.

## Kurze Zusammenfassung

Das `navigation`-Paket verwendet das Nav2-Framework (ROS2 Navigation Stack v2). Es stellt Launch-Dateien, Konfigurationsdateien und Kompositionen (composable nodes) bereit, um die Navigation (Lokalisierung, Planung, Kostenkarten, Controller, Verhalten, BT-Navigation) zu starten.

Wichtige Verzeichnisse:
- `launch/` — Top-level Launch- und Include-Launch-Dateien (z. B. `bringup.launch.py`, `navigation.launch.py`).
- `config/` — Nav2-Parameterdateien: `nav2_params.yaml`, `nav2_controller_dwb.yaml`, `nav2_controller_teb.yaml`.
- `navigation/` — Python package (aktuell leer, Paketmodul).


## Welche Nodes werden gestartet

Die Launch-Dateien laden mehrere composable nodes in einen `nav2_container` (RCLCPP component container).
Die wichtigsten Nodes (Komponenten) sind:

- `map_server` (package: `nav2_map_server::MapServer`) — stellt die Karte bereit (map yaml wird geladen).
- `amcl` (package: `nav2_amcl::AmclNode`) — AMCL-Localization (Particle Filter).
- `controller_server` (package: `nav2_controller::ControllerServer`) — lokalere Planung / Controller (DWB oder TEB plugin).
- `smoother_server` (package: `nav2_smoother::SmootherServer`) — smoothing von Pfaden.
- `planner_server` (package: `nav2_planner::PlannerServer`) — globale Pfadplanung (Navfn oder andere Grid-based planner).
- `behavior_server` (package: `nav2_behaviors::BehaviorServer`) — Verhalten (Spin, Backup, Wait, ...).
- `bt_navigator` (package: `nav2_bt_navigator::BtNavigator`) — Verhaltensbaum + Aktionen (navigate_to_pose, etc.).
- `waypoint_follower` (package: `nav2_waypoint_follower::WaypointFollower`) — folgt Wegpunkten.
- `velocity_smoother` (package: `nav2_velocity_smoother::VelocitySmoother`) — glättet cmd_vel.
- `lifecycle_manager_localization` / `lifecycle_manager_navigation` (package: `nav2_lifecycle_manager::LifecycleManager`) — verwaltet Lifecycle nodes (bringup / autostart).


## Wichtige Topics, Services und Actions (Signalfüsse)

Die Launch- und Config-Dateien zeigen folgende zentrale Topics/Remappings:

- TF
  - `/tf`, `/tf_static` (remapped to `tf` / `tf_static` inside namespace)
- LaserScan
  - `scan_raw` bzw. `/scan_raw` — Laser-Sensor Topic, benutzt von Costmap/AMCL
- Odometry
  - `odom` bzw. `/odom` — Odom-Topic, benutzt von planner/controller
- cmd_vel
  - `cmd_vel_nav` (interner remap für ControllerServer)
  - `cmd_vel` (final velocity topic, remapped by velocity_smoother)
- costmaps
  - `local_costmap/costmap_raw` — rohes costmap topic (used by behavior_server parameter)
  - `local_costmap/published_footprint` — footprint topic
- map
  - `map` — topic for the global occupancy grid (map_server)

Services/Actions (wichtig für Nav2):
- Nav2 Actions (über BT navigator / action servers):
  - `navigate_to_pose` (action)
  - `navigate_through_poses` (action)
  - Planner/Controller services (clear costmap, get plan, etc.)

Remappings und Composition:
- ControllerServer remapped: `cmd_vel` -> `cmd_vel_nav` (so dass velocity_smoother kann auf `cmd_vel_nav` hören und `cmd_vel` veröffentlichen)
- VelocitySmoother remaps: `cmd_vel` -> `cmd_vel_nav` and `cmd_vel_smoothed` -> `cmd_vel`


## Wichtige Parameter (Auszug aus `config/nav2_params.yaml`)

Hinweis: Nur die wichtigsten Parameter sind hier aufgeführt; vollständige Datei enthält viele Parameter pro Node.

- amcl:
  - `base_frame_id`: base_footprint
  - `global_frame_id`: map
  - `scan_topic`: scan_raw
  - `min_particles`, `max_particles`, `resample_interval` — PF-Einstellungen
  - `initial_pose` — Startpose (x,y,yaw)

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
  - `plugin_lib_names`: Liste von BT-Nodes (actions/conditions used by Nav2 BT)

- velocity_smoother:
  - `smoothing_frequency`, `max_velocity`, `min_velocity`, `max_accel`, `max_decel`, `odom_topic`


## Übersichtsdiagramm (Signalfluss)

Das folgende Diagramm zeigt die wichtigsten Topics und Parameterabhängigkeiten. Es ist als ASCII/PlantUML-ähnliche Darstellung gehalten, damit es leicht im Markdown gerendert werden kann.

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

Diagramm Hinweise:
- `map_server` liefert die Karte (`map`) an den `planner_server`.
- `amcl` nutzt `scan_raw` und `odom` zur Lokalisierung und veröffentlicht /tf und pose im `map` frame.
- `local_costmap` und `global_costmap` abonnieren `scan_raw` (observation_sources) um Hindernisse in Costmaps einzutragen.
- `planner_server` erzeugt einen globalen Pfad, der an `bt_navigator`/`controller_server` weitergegeben wird.
- `controller_server` (DWB oder TEB) erzeugt `cmd_vel_nav`. `velocity_smoother` liest `cmd_vel_nav` und veröffentlicht geglättete `cmd_vel`.


## Parameter-Mapping (kurze Tabelle)

- `scan_raw` -> verwendet in: `amcl.scan_topic`, `local_costmap.*.scan.topic`, `global_costmap.*.scan.topic`
- `map` -> `map_server` parameter `yaml_filename` (geladen via launch)
- `cmd_vel_nav` -> `controller_server` Ausgabe (remapped `cmd_vel`), Input für `velocity_smoother`
- `cmd_vel` -> robot base driver (final velocity command)


## Hinweise / Empfehlungen

- Wenn du zwischen DWB und TEB wechselst, stelle `use_teb` Launch-Argument entsprechend ein. Die `navigation_base.launch.py` wählt die passende Controller-Parameterdatei (`nav2_controller_teb.yaml` oder `nav2_controller_dwb.yaml`).
- Stelle sicher, dass `scan_raw`, `odom` und TF korrekt veröffentlicht werden (Namen und Frame-IDs in `nav2_params.yaml` sollten zum Robot passen).
- `map_server` benötigt `yaml_filename` in launch-Argumenten; aktuell ist der Launch so konfiguriert, dass der Pfad über `map` übergeben wird.


## Dateien im Paket (kurzer Überblick)

- `launch/navigation.launch.py` — Top-level launch, inkludiert `slam/robot.launch` und `navigation/include/bringup.launch.py`.
- `launch/include/bringup.launch.py` — startet `nav2_container`, lädt Localization + navigation_base includes.
- `launch/include/localization.launch.py` — lädt `map_server`, `amcl` und `lifecycle_manager_localization` als composable nodes.
- `launch/include/navigation_base.launch.py` — lädt Controller, Planner, Behavior, BT Navigator etc. in `nav2_container`.
- `config/nav2_params.yaml` — zentrale Parameterdatei für nahezu alle nav2 Komponenten.
- `config/nav2_controller_teb.yaml` & `config/nav2_controller_dwb.yaml` — controller-spezifische Parameter.


## Änderungen / Weiteres

- Wenn du möchtest, kann ich das Diagramm noch als PlantUML-Datei (`.puml`) erstellen und/oder eine Grafik (SVG/PNG) rendern.
- Ich kann zusätzlich eine detaillierte Liste aller Parameter (vollständige `nav2_params.yaml`) in tabellarischer Form erzeugen.


---

Dokument erstellt aus Launch- und Config-Dateien unter `src/navigation` am 21.10.2025.
