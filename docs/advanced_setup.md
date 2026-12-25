# Advanced setup

How to run without Docker, and reference for the layout file, the manual installation and the ROS 2 interfaces. For the Docker quick start, see the [README](../README.md).

## Repository layout

- `models/vehicles.yaml`: catalog of the vehicle types a layout can use (`x500`, `r1_rover`, ...) and the template each one is generated from
- `models/uwb_meshes/`: UWB tag/anchor meshes added to the generated models
- `models/custom_models/`: auto-generated per-robot UAV and UGV models with the desired UWB transceiver layouts
- `ROS2/px4_sim_offboard/`: ROS 2 package for the PX4/Gazebo bridge and offboard-side nodes
- `ROS2/px4_sim_offboard/config/uwb_bridge.yaml`: generated GZ-to-ROS 2 bridge topics for all anchor-tag pairs, in both TWR and TDOA. Setup writes it from the chosen layout, so it isn't tracked in git.
- `config/`: layout YAML files used for model generation and simulator spawning
- `setup_simulator.sh`: guided setup script (models, plugin, plugin parameters, optional world, optional PX4 rebuild, ROS 2 workspace checks)
- `simulator_launcher.sh`: tmux-based PX4 SITL launcher
- `uwb_gazebo_plugin/`: custom Gazebo system plugin source
- `uwb_gazebo_plugin/presets/`: named plugin-parameter presets (e.g. `eliko_twr`, `lps_tdoa`); `setup_simulator.sh` applies the one you pick
- `worlds/`: Gazebo worlds
- `tools/`: helper scripts for sensor layout and mesh generation

## Running without Docker

### Prerequisites

This repository is intended for the PX4/Gazebo SITL workflow. The simulation side has been tested with **Ubuntu 24.04 LTS**, **ROS 2 Jazzy** and **Gazebo Harmonic**:

Before using `UWBPX4Sim`, make sure the following are installed:

- [ROS 2 Jazzy](https://docs.ros.org/en/jazzy/index.html)
- [Gazebo Harmonic](https://gazebosim.org/docs/harmonic/ros_installation/)
- [PX4 toolchain](https://docs.px4.io/main/en/dev_setup/dev_env_linux_ubuntu.html)
- [Micro XRCE-DDS Agent and Client](https://docs.px4.io/main/en/ros2/user_guide.html#setup-micro-xrce-dds-agent-client)
- [tmux](https://github.com/tmux/tmux/wiki/Installing)
- The `eliko_messages` ROS 2 package from [`eliko_ros`](https://github.com/robotics-upo/eliko_ros), required by the UGV offboard node to publish aggregated UWB range messages.

If you are unsure whether your PX4/ROS 2/Gazebo setup is healthy, it is worth first testing the PX4 [multi-vehicle](https://docs.px4.io/main/en/sim_gazebo_gz/multi_vehicle_simulation) Gazebo example before trying out this plugin.

Check out this repository and `eliko_ros` under your ROS 2 workspace and build them (see [ROS 2 workspace](#ros-2-workspace)).

### Automated setup

`setup_simulator.sh` automates everything in [Layout files](#layout-files) and [Installing the plugin by hand](#installing-the-plugin-by-hand): generating models and the ROS 2 bridge config from a layout YAML, copying the models and plugin into your PX4 checkout, registering the plugin in PX4's build and `server.config` (with parameters synced from a preset under `uwb_gazebo_plugin/presets/`), optionally installing a custom world, optionally rebuilding PX4, and checking the ROS 2 workspace side. It is safe to re-run any time: re-running never duplicates entries and only touches files that actually changed.

From the repository root:

```bash
./setup_simulator.sh
```

Run with no arguments, it walks you through everything interactively: if you don't pass `--layout`, it lists the YAML files in `config/` and asks you to pick one; the world to use comes from that layout's own `world:` field, or `--world`, or, if neither is set, it lists the `.sdf` files in `worlds/` and asks you to pick one (plus a "none" option); and it asks before doing anything slow or destructive, like rebuilding PX4 (`make px4_sitl`) or running `colcon build`.

Every `.sdf` file under `worlds/` is copied into PX4 on every run regardless of which one ends up selected, so any of them, and any world PX4 already ships (e.g. `baylands`), can be named by `world:`/`--world`; an unrecognized name falls back to PX4's default world with a warning.

Common options:

```bash
./setup_simulator.sh --layout config/demo_nlos.yaml                        # use a specific layout, skip the picker
./setup_simulator.sh --params lps_tdoa                                     # use a specific plugin-parameter preset, skip the picker
./setup_simulator.sh --px4-dir /path/to/PX4-Autopilot --ros-ws /path/to/ros_ws   # non-default locations
./setup_simulator.sh -y                                                     # non-interactive, safe defaults (skips optional world/rebuild unless also given --build/--world)
./setup_simulator.sh -n                                                     # dry run: print what would happen, change nothing
./setup_simulator.sh --help                                                 # full flag reference
```

Re-run it whenever you:

- change the layout YAML (add/remove robots, move sensors)
- edit or switch plugin-parameter presets to retune the plugin's model
- point it at a freshly cloned PX4 checkout that doesn't have the plugin yet

After it finishes, it prints the exact `export` commands and the `./simulator_launcher.sh` invocation to launch the simulation.

### Running the simulation

`simulator_launcher.sh` reads the layout YAML for robot spawn poses, and the ROS 2 offboard launch reads the same file to derive the node parameters. The launcher does not generate models or the bridge config for you, so run `./setup_simulator.sh` first. By default it uses `config/demo_nlos.yaml`. You can point it to a different layout file with:

```bash
export UWB_LAYOUT_FILE=/path/to/your_layout.yaml
```

The world used is that layout's own `world:` field if it names one already installed under PX4. Otherwise it falls back to PX4's default (empty) world. Override either one with:

```bash
export GZ_WORLD=<your-world-name>
```

**NOTE**: however a custom world is named, make sure it has been copied into `PX4-Autopilot`'s worlds folder first (`setup_simulator.sh` does this for every file under `worlds/`) so that PX4 can find it.

`simulator_launcher.sh` also makes the following assumptions:

- the ROS 2 workspace directory is at `<path_to_UWBPX4Sim>/../..`, i.e. this repository is cloned directly under `<ros_ws>/src/`. That's also where it goes when used together with [mr-radio-localization](https://github.com/amartinezsilva/mr-radio-localization): both repositories side by side under the same `src/`. (`<path_to_UWBPX4Sim>/../../..` is also tried, for older checkouts that had UWBPX4Sim nested inside mr-radio-localization.)
- PX4 lives at `~/PX4-Autopilot`

If your setup differs, override the paths before launching:

```bash
export ROS_WS=/path/to/your_ws
export PX4_DIR=/path/to/PX4-Autopilot
```

Then launch the simulation:

```bash
./simulator_launcher.sh
```

RViz opens in its own tmux window with every robot, its tags (red) and anchors (blue), a line from each tag to each anchor that stays bright while measurements arrive and fades while they drop out, and each robot's path. It's built from the layout, so it works for any experiment: `ROS2/px4_sim_offboard/scripts/uwb_viz.py` publishes everything on `/uwb_viz/markers`, and `ROS2/px4_sim_offboard/rviz/uwbpx4sim.rviz` displays it.

No ground station is needed: the offboard nodes arm and fly the vehicles, and the launcher turns off PX4's ground-station check on every instance for the run. You can still connect QGroundControl yourself to monitor them.

| Option | Effect |
| --- | --- |
| `--headless` | Run Gazebo without its GUI, and don't open RViz |
| `--detach` | Don't attach to the tmux session; stop it with `tmux kill-session -t <session>` |

### Troubleshooting

#### The Micro XRCE-DDS Agent doesn't connect to PX4 (Ubuntu 24.04 / ROS 2 Jazzy)

On Ubuntu 24.04 with ROS 2 Jazzy, there is a [previously reported issue](https://discuss.px4.io/t/dds-faild-to-connect-ros2-jazzy/47966/3) that prevents the Micro XRCE-DDS Agent from connecting to the PX4 topics, so the PX4 topics never show up in ROS 2. Building the Agent from source also builds its own copies of the FastDDS/FastCDR libraries, and these can conflict with the versions that ROS 2 Jazzy installs under `/opt/ros`.

The most straightforward workaround is to make your shell look in the Agent's build folders before the ROS ones, by putting them at the beginning of `LD_LIBRARY_PATH`. First, find where those libraries are (replace `<path>` with the directory where you cloned Micro-XRCE-DDS-Agent):

```bash
find <path>/Micro-XRCE-DDS-Agent/build -name "libfastrtps.so*" | grep temp_install
find <path>/Micro-XRCE-DDS-Agent/build -name "libfastcdr.so*" | grep temp_install
```

Note the directories that contain these files (they usually end in `/lib`). Then add a line like this to your `.bashrc` or `.zshrc`, using the paths you found:

```bash
export LD_LIBRARY_PATH=/home/YOUR_USER/Micro-XRCE-DDS-Agent/build/temp_install/fastrtps-2.14/lib:/home/YOUR_USER/Micro-XRCE-DDS-Agent/build/temp_install/fastcdr-2.2.0/lib:$LD_LIBRARY_PATH
```

Open a new terminal (or `source` the file) to apply it. The Agent should then connect and the PX4 topics appear in ROS 2.

The Docker image doesn't have this problem, so it's the easiest way to avoid it entirely (see [Getting started](../README.md#getting-started)).

## Layout files

We provide a tool to set up all PX4 and ROS2 simulation assets from a single `yaml` configuration file in the `config` folder. 
The experiment layout YAML is used to tell the simulator:

- number of robots (UGVs and UAVs) and spawning position of each in the world coordinates
- the number and positions of anchors and tags mounted on each robot
- the offboard control parameters used for each robot

From the repository root:

```bash
python3 tools/configure_uwb_layout.py --layout config/demo_nlos.yaml --px4-dir ~/PX4-Autopilot   # --px4-dir defaults to $PX4_DIR or ~/PX4-Autopilot
```

This generates:

- one model per robot, under `models/custom_models/<type>_<id>/` (e.g. `x500_0`, `r1_rover_0`), where `<type>` is the robot's vehicle type
- The GZ/ROS2 bridge description file for your customized setup in `ROS2/px4_sim_offboard/config/uwb_bridge.yaml`

The script must be executed in order to 1) create a layout for the first time, 2) modify the sensor layout in any of the robots, or 3) add or remove robots from the simulation.

### Vehicle types

The vehicle types a layout can use are listed in [`models/vehicles.yaml`](../models/vehicles.yaml):

| Type | Role | Template |
| --- | --- | --- |
| `x500` | `uav` | PX4's `x500_base`, plus the `<plugin>` blocks of PX4's `x500` |
| `r1_rover` | `ugv` | PX4's `r1_rover` |

Templates are normally taken from your PX4 checkout (`<PX4-Autopilot>/Tools/simulation/gz/models`, via `px4_model`), so each robot's sensors and noise always match the PX4/Gazebo version installed. Only the UWB links and meshes are added on top.

To add a vehicle type, add an entry to `models/vehicles.yaml` with its `role` (`uav` or `ugv`), its PX4 airframe (`autostart`), and either `px4_model` (a model PX4 ships) or `template_dir` (your own model directory in this repo, e.g. `models/templates/my_rover`, for vehicles PX4 doesn't ship). Then pick it per robot with `model:` in the layout, or from the setup GUI. Nothing else needs changing: the UWB plugin finds tags and anchors by their link names (`uwb_tag_<id>` / `uwb_anchor_<id>`), not by model name. A new *role* (anything that is neither a `uav` nor a `ugv`) would also need its own offboard node.

Besides `uavs`, `ugvs` and `static_anchors`, the layout also accepts a top-level `world` field naming the Gazebo world to use -- either a custom one from `worlds/*.sdf`, or one PX4 already ships (e.g. `baylands`). `setup_simulator.sh` resolves it by name against PX4's own worlds directory after copying every custom world there (see [Quick start: automated setup](#automated-setup)); an unrecognized name, or omitting the field, falls back to PX4's default world. `--world` overrides it.

```yaml
world: walls_nlos
uavs:
  - id: 0
    ...
```

The layout YAML is structured robot-by-robot. Each vehicle entry contains:

- `spawn_pose`: a 6-vector `[x, y, z, roll, pitch, yaw]` in world coordinates
- `offboard`: the ROS/offboard parameters for that specific robot
- `tags` and/or `anchors`: the sensor placement relative to the robot body. Any robot can carry either, or both.

Any tag or anchor, including static ones, can also take an optional `bias_cm`: its fixed range offset in cm, for example measured with a short line-of-sight distance test of your own hardware:

```yaml
    anchors:
      - id: 1
        position: [-0.32, 0.3, 0.875]
        bias_cm: -9.7
```

In TWR, a pair's offset is the anchor's plus the tag's (a missing one counts as 0); in TDOA, only the anchors' matter, since the tag's cancels. A pair or anchor with no `bias_cm` keeps the preset's random draw. Set offsets apply even with `apply_pair_bias: false`, which only turns the random draw on or off. The setup GUI has a "bias cm" field for each transceiver; leave it empty for the random draw. See [Measurement model: TWR measurement](measurement_model.md#twr-measurement).

Anchors can also be fixed in the world instead of mounted on a robot, with the top-level `static_anchors` list:

```yaml
static_anchors:
  - id: 5
    position: [4.0, 2.0, 2.5]   # world coordinates, same frame as spawn_pose
```

They can be combined with mounted anchors, and anchor ids must be unique across both. `uavs` and `ugvs` may each be empty or omitted, as long as the layout has at least one tag on a robot and one anchor. Setup generates a single static model, `uwb_static_anchors`, using the same anchor mesh and a vertical pole down to the ground, and the launcher spawns it into the world without a PX4 instance. No vehicle body loss applies to these anchors. Keep wall-mounted anchors a few centimetres off the wall, since a link from inside a wall counts as crossing it.

Static anchors publish the same `aItJ` pair topics as any other anchor, plus a TF `map -> static_anchors/a<id>`. Like anchors mounted on a UAV, they are not included in the aggregated `/ugv_<id>/eliko/Distances` list, which only holds that UGV's own anchors.

This same YAML is used both:

- by `configure_uwb_layout.py` to generate models and the bridge config
- by `offboard_launch.py` to derive the ROS 2 node parameters at launch time

For example, the following four-robot layout assigns the same per-vehicle sensor geometry to two UAVs and two UGVs, while keeping anchor and tag ids globally unique:

```yaml
uavs:
  - id: 0
    spawn_pose: [3.0, 0.0, 0.0, 0.0, 0.0, 1.57079632679]
    offboard:
      trajectory_csv_file: trajectory_lemniscate_uav.csv
      lookahead_distance: 2.0
      cruise_speed: 0.5
      odom_error_position: 0.0
      odom_error_angle: 0.0
    tags:
      - id: 1
        position: [-0.24, -0.24, -0.06]
      - id: 2
        position: [0.24, 0.24, -0.06]

  - id: 1
    spawn_pose: [3.0, -5.0, 0.0, 0.0, 0.0, 1.57079632679]
    offboard:
      trajectory_csv_file: trajectory_lemniscate_uav.csv
      lookahead_distance: 2.0
      cruise_speed: 0.5
      odom_error_position: 0.0
      odom_error_angle: 0.0
    tags:
      - id: 3
        position: [-0.24, -0.24, -0.06]
      - id: 4
        position: [0.24, 0.24, -0.06]

ugvs:
  - id: 0
    spawn_pose: [0.0, 0.0, 0.0, 0.0, 0.0, 1.57079632679]
    offboard:
      trajectory_csv_file: trajectory_lemniscate_agv.csv
      lookahead_distance: 2.0
      cruise_speed: 0.52
      odom_error_position: 0.0
      odom_error_angle: 0.0
    anchors:
      - id: 1
        position: [-0.32, 0.3, 0.875]
      - id: 2
        position: [0.32, -0.3, 0.875]
      - id: 3
        position: [0.32, 0.3, 0.33]
      - id: 4
        position: [-0.32, -0.3, 0.33]

  - id: 1
    spawn_pose: [0.0, -5.0, 0.0, 0.0, 0.0, 1.57079632679]
    offboard:
      trajectory_csv_file: trajectory_lemniscate_agv.csv
      lookahead_distance: 2.0
      cruise_speed: 0.52
      odom_error_position: 0.0
      odom_error_angle: 0.0
    anchors:
      - id: 5
        position: [-0.32, 0.3, 0.875]
      - id: 6
        position: [0.32, -0.3, 0.875]
      - id: 7
        position: [0.32, 0.3, 0.33]
      - id: 8
        position: [-0.32, -0.3, 0.33]
```

Rules:

- UAV and UGV ids are integers matching the Gazebo/PX4 model suffix (`x500_0`, `r1_rover_0`, ...). They must be unique among UAVs and among UGVs, whatever their vehicle type.
- `spawn_pose` is expressed as `[x, y, z, roll, pitch, yaw]` in world coordinates and is used by `simulator_launcher.sh`.
- Anchor ids are globally unique across all robots and static anchors, and Tag ids are globally unique across all robots.
- Pair topics appear encoded as `aItJ` for anchor I and tag J, so `a1t2` is globally unique by construction. TDOA topics use `aIaKtJ`, where `I` is the lowest anchor id in the layout (the reference).
- The bridge carries both the TWR and TDOA topics whichever preset is used. Only the active mode's topics receive data.

### Layout parameters description

| Key | Meaning |
| --- | --- |
| `uavs` | List of UAV definitions. Each entry generates one `<type>_<id>` model (`x500_<id>` by default) and one `uav_offboard_control_<id>` node. |
| `ugvs` | List of UGV definitions. Each entry generates one `<type>_<id>` model (`r1_rover_<id>` by default) and one `agv_offboard_control_<id>` node. |
| `static_anchors` | Optional list of anchors fixed in the world, with `id` and `position` in world coordinates. |
| `id` | Integer robot id. It becomes part of the model name, frame prefix, and node name. Example: `id: 0` produces `x500_0` or `r1_rover_0`. |
| `model` | Optional. Vehicle type from [`models/vehicles.yaml`](../models/vehicles.yaml) with the matching role. Defaults to the first type listed for that role (`x500` for UAVs, `r1_rover` for UGVs). |
| `spawn_pose` | World-frame robot spawn pose as `[x, y, z, roll, pitch, yaw]`. The launcher uses this to spawn the robot in Gazebo. The offboard nodes also use it as the origin that maps local trajectory coordinates into world coordinates. |
| `tags` | List of UWB tags mounted on the robot. |
| `anchors` | List of UWB anchors mounted on the robot. |
| `offboard` | Per-robot ROS 2 / PX4 offboard control parameters. See below for a full description.|

Each entry under `tags:` or `anchors:` has the same structure:

- `id` : Global integer sensor id. Tag ids must be unique across all robots, and anchor ids must be unique across all robots and static anchors.
- `position` : Sensor position relative to the robot `base_link`, as `[x, y, z]` in the robot model frame.

### Offboard parameters

These keys are accepted for both UAVs and UGVs.

| Key | Meaning | Default |
| --- | --- | --- |
| `trajectory_csv_file` | CSV trajectory file name under `ROS2/px4_sim_offboard/trajectories/`. The controller loads this path and tracks it. | `trajectory_lemniscate_uav.csv` for UAVs, `trajectory_lemniscate_agv.csv` for UGVs |
| `lookahead_distance` | Lookahead distance in meters used to pick a future target point on the trajectory. | `2.0` |
| `cruise_speed` | Nominal tracking speed in m/s used by the offboard controller. | `0.5` for UAVs, `0.52` for UGVs |
| `odom_error_position` | Systematic odometry drift, in percent of the distance travelled. Each run draws a scale error of plus or minus this percentage (random sign) and applies it to every translation step, like a miscalibrated wheel encoder: `1.0` means about 1 m of error per 100 m travelled. The node logs every drawn value at startup. | `0.0` |
| `odom_error_angle` | Systematic heading drift, in percent of the net rotation: a per-run scale error of plus or minus this percentage on every heading step, like a gyro scale factor. `1.0` means about 1° per 100° of net turning; turns in opposite directions cancel. | `0.0` |
| `odom_noise_position` | Position random walk, in m per √m travelled: every step gets Gaussian noise with a standard deviation of this value times the square root of the step length, so the error grows with the square root of the distance whatever the update rate. `0.03` gives about 0.3 m (1σ, per axis) after 100 m. | `0.0` |
| `odom_noise_angle` | Heading random walk, in degrees per √degree turned (wheel slip while turning). `0.3` gives about 3° after 100° of turning. | `0.0` |
| `odom_gyro_bias` | Gyro bias, in °/s (random sign per run): a heading drift that grows with time, also while the robot stands still. | `0.0` |
| `enabled` | `false` spawns the vehicle without an offboard node: PX4 is never armed. A UGV whose trajectory doesn't move (e.g. `trajectory_los_agv.csv`) is also never armed, but keeps its node, so it still publishes its pose and UWB topics. A UGV stops and disarms at the end of its path. | `true` |
| `ros_odometry_topic` | ROS topic where the node publishes noisy odometry. | `/<frame_prefix>/odom` |
| `ros_gt_topic` | ROS topic where the node publishes ground-truth pose. | `/<frame_prefix>/gt` |
| `frame_prefix` | Prefix used for ROS TF frames and default ROS topic naming. | `uav_<id>` or `ugv_<id>` |
| `marker_array_topic` | ROS topic for the ground-truth marker trail. | `/<frame_prefix>/gt_marker_array` |
| `world_frame_id` | Name of the world/map frame used for GT pose and TF publishing. | `map` |
| `wait_for_topic` | Ground-truth pose topic (`geometry_msgs/PoseStamped`) of the robot this one waits for at its [hold points](#hold-points). Required when the trajectory has hold points. | empty |

### Eliko aggregated measurements

The UGV additionally publishes an aggregated list of UWB ranges using `eliko_messages/msg/DistancesList` from the [`eliko_ros`](https://github.com/robotics-upo/eliko_ros) repository. This is done for integration in the use case scenario of "Radio-based Multi-Robot Odometry and Relative Localization" where the UGV hosts the UWB server, in order to be consistent with the real experiment setup. If you are not going to use this setup, you can ignore this topic and use the generic pair topics.

| Key | Meaning | Default |
| --- | --- | --- |
| `distances_list_topic` | Aggregated UWB range-list topic published by the UGV node. | `/<frame_prefix>/eliko/Distances` |

## Installing the plugin by hand

**Note**: `setup_simulator.sh` automates every step below (including syncing plugin parameters from the selected preset under `uwb_gazebo_plugin/presets/`, idempotently) as part of the [automated setup](#automated-setup). Read on if you want to do it by hand, or to understand what the script is doing.

1. Copy the generated model folders from `models/custom_models/` into:

```text
<PX4-Autopilot>/Tools/simulation/gz/models/
```

2. Copy `uwb_gazebo_plugin/` into:

```text
<PX4-Autopilot>/src/modules/simulation/gz_plugins/
```

**NOTE**: `COLCON_IGNORE` only tells ROS 2 / `colcon` not to treat the PX4 Gazebo plugin as a ROS package.
PX4 does not use this file, so copying it into PX4 is harmless, but excluding it keeps the PX4 tree cleaner.

3. Register the plugin in the PX4 top-level `CMakeLists.txt`:

```cmake
add_subdirectory(uwb_gazebo_plugin)
add_custom_target(px4_gz_plugins ALL DEPENDS OpticalFlowSystem MovingPlatformController TemplatePlugin GenericMotorModelPlugin BuoyancySystemPlugin SpacecraftThrusterModelPlugin UWBGazeboPlugin)
```

4. Add the plugin instance to:

```text
<PX4-Autopilot>/src/modules/simulation/gz_bridge/server.config
```

The parameter values inside the block come from the selected preset under `uwb_gazebo_plugin/presets/` -- edit or pick a preset (see [Parameter reference](measurement_model.md#parameter-reference)) rather than hand-editing this block, since `setup_simulator.sh` overwrites it from that preset on every run. The block below shows the current defaults, for reference / manual setup:

```xml
<plugin entity_name="*" entity_type="world" filename="libUWBGazeboPlugin.so" name="custom::UWBGazeboSystem">
  <uwb_mode>twr</uwb_mode>
  <topic>/uwb_gz_simulator/distances</topic>
  <ground_truth_topic>/uwb_gz_simulator/distances_ground_truth</ground_truth_topic>
  <tdoa_topic>/uwb_gz_simulator/tdoa</tdoa_topic>
  <tdoa_ground_truth_topic>/uwb_gz_simulator/tdoa_ground_truth</tdoa_ground_truth_topic>
  <update_rate_hz>10.0</update_rate_hz>

  <path_loss_exponent>2.0</path_loss_exponent>
  <max_link_loss_db>37.5</max_link_loss_db>

  <min_noise_stddev_cm>12.0</min_noise_stddev_cm>
  <max_noise_stddev_cm>50.0</max_noise_stddev_cm>
  <noise_start_loss_db>23.5</noise_start_loss_db>
  <noise_end_loss_db>37.5</noise_end_loss_db>

  <min_dropout_probability>0.02</min_dropout_probability>
  <dropout_center_loss_db>35.5</dropout_center_loss_db>
  <dropout_width_db>1.4</dropout_width_db>
  <enable_nlos_dropout>true</enable_nlos_dropout>

  <nlos_endpoint_margin_m>0.02</nlos_endpoint_margin_m>
  <nlos_min_loss_db>3.0</nlos_min_loss_db>
  <body_shadow_probability_per_db>0.0</body_shadow_probability_per_db>
  <body_shadow_mean_cm>0.0</body_shadow_mean_cm>

  <enable_material_attenuation>false</enable_material_attenuation>
  <carrier_frequency_ghz>4.0</carrier_frequency_ghz>
  <material_metal_detour_loss_db>20.0</material_metal_detour_loss_db>
  <enable_dielectric_delay>false</enable_dielectric_delay>
  <!-- Optional custom materials (see "Custom materials" in the measurement model), e.g.: -->
  <!-- <material_brick_permittivity>4.0</material_brick_permittivity> -->
  <!-- <material_brick_loss_tangent>0.02</material_brick_loss_tangent> -->

  <gaussian_noise_mean_cm>0.0</gaussian_noise_mean_cm>
  <apply_pair_bias>false</apply_pair_bias>
  <bias_min_cm>-27.0</bias_min_cm>
  <bias_max_cm>20.0</bias_max_cm>
</plugin>
```

5. (**OPTIONAL**) If you want to run the experiment with a custom world instead of the ones provided by PX4 (such as the ``walls_nlos.sdf`` file available in this repository in the ``worlds`` folder), make sure to copy your ``.sdf`` file to the following path (`setup_simulator.sh` does this for every file under `worlds/` automatically -- see [Quick start: automated setup](#automated-setup) -- so this manual copy is only needed if you're doing this step by hand):

```text
<PX4-Autopilot>/Tools/simulation/gz/worlds/
```

6. Rebuild PX4:

```bash
cd <PX4-Autopilot>
make px4_sitl
```

### How to spawn the robots?

`spawn_pose` tells Gazebo where to spawn the robot. Its position is also the origin of that robot's trajectory file: trajectory points are offsets from the spawn position, along the world axes.

For example, if a UAV uses:

```yaml
spawn_pose: [3.0, 0.0, 0.0, 0.0, 0.0, 1.57079632679]
```

and the first trajectory CSV point is:

```text
x=0.5, y=-0.5, z=2.0
```

then the robot flies to world point `(3.5, -0.5, 2.0)`. The spawn roll, pitch and yaw only set the initial attitude and don't rotate the trajectory, because PX4's local frame keeps the world axes.

### Hold points

A trajectory CSV starts with a header row naming its columns: `x,y,z,yaw` are required. Three optional columns, `wait_x,wait_y,wait_r`, make a row a hold point: the robot follows its path up to that row, stops there, and waits until the other robot (its ground truth on `wait_for_topic`) is within `wait_r` metres, horizontally, of `(wait_x, wait_y)`. Then it goes on along its path. `wait_x` and `wait_y` are offsets from this robot's spawn position, like `x` and `y`. Rows without a hold leave the three cells empty:

```text
x,y,z,yaw,wait_x,wait_y,wait_r
15.300,-0.100,0.000,2.4981,16.000,6.700,1.50
15.200,-0.050,0.000,2.4981,,,
```

A UAV hovers at a hold point, and a UGV stands still there. This keeps robots in step, for example one waiting for the other to reach a place, whatever their speeds. [`demo_hallway.yaml`](../config/demo_hallway.yaml) uses it in both directions.

## ROS 2 workspace

**Note**: `setup_simulator.sh` checks this for you (verifying `eliko_ros` is present and offering to `colcon build` `px4_sim_offboard`) as part of the [automated setup](#automated-setup), as long as `UWBPX4Sim` is checked out under your ROS 2 workspace's `src/`.

The `ROS2/` folder contains both:

- `ROS2/px4_sim_offboard/`: the ROS 2 package
- `ROS2/px4_sim_offboard/config/uwb_bridge.yaml`: the bridge configuration generated from the current layout

`px4_sim_offboard` must be present in your ROS 2 workspace and built before you launch the ROS-side nodes. If you clone the full `UWBPX4Sim` repository into your workspace `src/` directory, `colcon` will find `ROS2/px4_sim_offboard` automatically.

The package also depends on `eliko_messages` from [`eliko_ros`](https://github.com/robotics-upo/eliko_ros), because the UGV node publishes aggregated UWB measurements on `/<ugv_frame_prefix>/eliko/Distances`.

Example:

```bash
cd <ros_ws>/src
git clone https://github.com/amartinezsilva/UWBPX4Sim.git
git clone https://github.com/robotics-upo/eliko_ros.git

cd <ros_ws>
colcon build --packages-up-to px4_sim_offboard
source install/setup.bash
```

After that, ROS 2 should be able to discover:

- `px4_sim_offboard`
- `ros2 launch px4_sim_offboard offboard_launch.py`
- `ros2 launch px4_sim_offboard uwb_bridge_launch.py`

## Offboard nodes and ROS interfaces

`offboard_launch.py` reads the  `offboard:` blocks in the layout YAML and launches:

- one `uav_offboard_control_<id>` node per UAV
- one `agv_offboard_control_<id>` node per UGV
- one `clock_publisher` node

These nodes use the ROS 2 parameters derived directly from the layout YAML.

### PX4 instance mapping

Robots are assigned PX4 instances in the same order used by the launcher:

- `uav 0` -> `px4_1`
- `ugv 0` -> `px4_2`
- `uav 1` -> `px4_3`
- `ugv 1` -> `px4_4`

In general, vehicles are interleaved by robot id. For a given robot id, the UAV is assigned first and the UGV second.

### UAV node interface

For UAV `id = N`, the launched node is:

```text
uav_offboard_control_N
```

By default it uses `frame_prefix = uav_N`, so the ROS-side topics are namespaced consistently under `/uav_N/...`.

Publishers:

- `/px4_<instance>/fmu/in/offboard_control_mode`
  - `px4_msgs/msg/OffboardControlMode`
- `/px4_<instance>/fmu/in/trajectory_setpoint`
  - `px4_msgs/msg/TrajectorySetpoint`
- `/px4_<instance>/fmu/in/vehicle_command`
  - `px4_msgs/msg/VehicleCommand`
- `/uav_<id>/odom`
  - `nav_msgs/msg/Odometry`
  - noisy odometry derived from PX4 odometry with the configured drift model
- `/uav_<id>/gt`
  - `geometry_msgs/msg/PoseStamped`
  - ground-truth world pose
- `/uav_<id>/gt_marker_array`
  - `visualization_msgs/msg/MarkerArray`
  - visualization trail of the UAV ground-truth pose
- TF:
  - dynamic transform `map -> uav_<id>/base_link`
  - static transforms `uav_<id>/base_link -> uav_<id>/t<tag_id>` and `uav_<id>/a<anchor_id>` for every tag and anchor mounted on that UAV

Subscribers:

- `/px4_<instance>/fmu/out/vehicle_odometry`
  - `px4_msgs/msg/VehicleOdometry`
- `/px4_<instance>/fmu/out/vehicle_local_position_v1`
  - `px4_msgs/msg/VehicleLocalPosition`

### UGV node interface

For UGV `id = N`, the launched node is:

```text
agv_offboard_control_N
```

By default it uses `frame_prefix = ugv_N`, so the ROS-side topics are namespaced consistently under `/ugv_N/...`.

Publishers:

- `/px4_<instance>/fmu/in/offboard_control_mode`
  - `px4_msgs/msg/OffboardControlMode`
- `/px4_<instance>/fmu/in/trajectory_setpoint`
  - `px4_msgs/msg/TrajectorySetpoint`
- `/px4_<instance>/fmu/in/vehicle_command`
  - `px4_msgs/msg/VehicleCommand`
- `/ugv_<id>/odom`
  - `nav_msgs/msg/Odometry`
  - noisy odometry derived from PX4 odometry with the configured drift model
- `/ugv_<id>/gt`
  - `geometry_msgs/msg/PoseStamped`
  - ground-truth world pose
- `/ugv_<id>/gt_marker_array`
  - `visualization_msgs/msg/MarkerArray`
  - visualization trail of the UGV ground-truth pose
- `/ugv_<id>/eliko/Distances`
  - `eliko_messages/msg/DistancesList`
  - aggregated UWB range list built from the bridged pair topics
- TF:
  - dynamic transform `map -> ugv_<id>/base_link`
  - static transforms `ugv_<id>/base_link -> ugv_<id>/a<anchor_id>` and `ugv_<id>/t<tag_id>` for every anchor and tag mounted on that UGV

Subscribers:

- `/px4_<instance>/fmu/out/vehicle_odometry`
  - `px4_msgs/msg/VehicleOdometry`
- `/px4_<instance>/fmu/out/vehicle_local_position_v1`
  - `px4_msgs/msg/VehicleLocalPosition`
- `/uwb_gz_simulator/distances/aItJ`
  - `std_msgs/msg/Float64`
  - one subscription per local anchor `aI` on that UGV and per global tag `tJ` in the fleet

For example, if `ugv_0` carries anchors `a1..a4` and the fleet contains tags `t1..t4`, then `agv_offboard_control_0` subscribes to:

- `/uwb_gz_simulator/distances/a1t1`
- `/uwb_gz_simulator/distances/a1t2`
- `...`
- `/uwb_gz_simulator/distances/a4t4`

### Bridge node

`uwb_bridge_launch.py` starts a single:

```text
ros_gz_parameter_bridge
```

It bridges the GZ topics generated by the UWB Gazebo plugin into ROS 2 using:

- `ROS2/px4_sim_offboard/config/uwb_bridge.yaml`

That file contains:

- `/uwb_gz_simulator/distances/aItJ`
- `/uwb_gz_simulator/distances_ground_truth/aItJ`

for every anchor-tag pair defined by the current layout.
