# UWBPX4Sim

:pushpin: This work has been presented at the [1st Workshop on Robot Meets GNSS and Ranging for Seamless Autonomy](https://robotmeetsranging.tech/) during ICRA 2026!

:pushpin: This work has been featured in the [ROSCon Spain 2026](https://roscon.org.es/roscon2026/ROSConES2026.html) official program!

![](images/Logo.png)

A ready-to-use Ultra-Wideband simulator for relative localization of multi-robot teams integrated with ROS 2, Gazebo Harmonic and PX4 SITL. This is a standalone repo that is complementary to the work [Radio-based Multi-Robot Odometry and Relative Localization](https://github.com/amartinezsilva/mr-radio-localization?tab=readme-ov-file), containing all simulation-based tools used in the main work.

![](images/SimExtendedDiagram.drawio.png)

## Features

- **UWB measurement plugin** for Gazebo: two-way ranging (TWR) or time difference of arrival (TDOA), with noise, dropout and bias driven by distance. See [Measurement model](docs/measurement_model.md).
- **LOS and NLOS links**: obstacles between a tag and an anchor are detected from the world geometry, and the loss through them puts each link in line of sight (LOS) or one of two non-line-of-sight (NLOS) regimes: soft NLOS (biased) or hard NLOS (biased and noisier). Obstacles never drop measurements; only distance does. Obstacles can be tagged with a material (concrete, plasterboard, wood, glass, plastic, cardboard, foam or metal), each with its own attenuation; see the [Material table](docs/measurement_model.md#material-table). You can also define [custom materials](docs/measurement_model.md#custom-materials) of your own (uncalibrated).
- **Seven calibrated presets**, one per system and mode, each from a real dataset (see [Calibration datasets](#calibration-datasets) for which to start from). Tune one and save your own from the setup GUI, or [get one from your own data](#a-preset-from-your-own-data-beta).
- **Multi-robot layouts** from one YAML file: UAVs and UGVs carrying any mix of tags and anchors, plus anchors fixed in the world. Vehicle models and the ROS 2 bridge are generated from it.
- **Guided setup** with a browser GUI, a one-command **launcher**, and **RViz** showing the robots, transceivers and live UWB links for any layout.
- **ROS 2 offboard nodes** that fly the UAVs and drive the UGVs along CSV trajectories.

## Calibration datasets

Each preset is one system, calibrated on one real dataset (details and validation in [Preset calibration and validation](docs/validation.md#calibration)):

| Preset | UWB system | Mode | Dataset: environment | Validated | Assumed (not in the data) |
| --- | --- | --- | --- | --- | --- |
| `eliko_twr` | Eliko KIO RTLS | TWR | Eliko [1]: UGV with anchors, UAV with tags, under 10 m apart | Ground and flight, LOS | Obstacles; beyond 10 m (from Eliko's documentation) |
| `lps_tdoa` | Bitcraze Loco Positioning (DWM1000, channel 2) | TDOA | UTIL [2]: indoor arena, static tests and flights, with obstacles | Static and flight, LOS and NLOS, up to 6.5 m | Long range |
| `lps_twr` | Bitcraze Loco Positioning (DWM1000, channel 2) | TWR | Pfeiffer et al. [3]: indoor flights | Flight, LOS, up to 10 m | Obstacles, long range, dropout |
| `dws1000_twr` | Qorvo DWS1000 (DW1000, channel 5) | TWR | Santamaria-Pedrón et al. [4]: office lab and 60 m corridor, static | Static LOS, dropout, out to 60 m | Motion, obstacles |
| `dwm1001dev_twr` | Qorvo DWM1001-DEV (DW1000, channel 5) | TWR | TIERS [5]: one pair out to 50 m, ground robots | Static and slow ground motion, LOS | Flight, obstacles, dropout beyond 10 m |
| `dwm1000_twr` | Custom DWM1000 boards (channel not stated) | TWR | MILUV [6]: 6.5 x 7 m arena, three quadcopters, tags on their legs | Flight, LOS, the drone's own body on the line | Obstacles, long range, dropout |
| `dwm3000evb_twr` | Qorvo DWM3000EVB (DW3000, channel 5) | TWR | Santamaria-Pedrón et al. [4]: as `dws1000_twr` | Static LOS, out to 60 m; *preliminary* | Motion, obstacles |

**Which preset to start from:**

1. **Your hardware is in the table:** use its preset, whatever your environment. The radio sets most of the behaviour (noise floor, power bias, offsets), and it differs between systems on the same chip. Then refit the environment parameters [from your own data](#a-preset-from-your-own-data-beta) (the *Kind* column in the [parameter reference](docs/measurement_model.md#parameter-reference)).
2. **TDOA:** `lps_tdoa`, the only TDOA preset, and the only one with measured obstacles.
3. **TWR, flying:** `lps_twr`; `dwm1000_twr` if the tags sit where the drone's own body blocks lines to the anchors.
4. **TWR, static or ground robots:** `dwm1001dev_twr` or `dws1000_twr` (channel 5); `dws1000_twr` for long links (measured out to 60 m).
5. **DW3000:** `dwm3000evb_twr`, preliminary.
6. **Not sure:** `lps_twr` (TWR) or `lps_tdoa` (TDOA), the most validated: flights, a second installation, and checks on other datasets.

Pfeiffer et al.'s TDoA flights [3] were also used to test the Loco Positioning TDOA preset on a second installation.

1. A. Martínez-Silva, D. Alejo, L. Merino, F. Caballero, "Radio-based Multi-Robot Odometry and Relative Localization", *IEEE ICRA*, 2026, pp. 17557–17564. [Paper](https://doi.org/10.1109/ICRA57385.2026.11696767), [preprint](https://arxiv.org/abs/2509.26558), [data](https://dataverse.harvard.edu/dataset.xhtml?persistentId=doi:10.7910/DVN/KNKWMJ).
2. W. Zhao, A. Goudar, X. Qiao, A. P. Schoellig, "UTIL: An Ultra-wideband Time-difference-of-arrival Indoor Localization Dataset", *IJRR*, 2024. [Paper](https://arxiv.org/abs/2203.14471), [data](https://github.com/utiasDSL/util-uwb-dataset).
3. S. Pfeiffer, C. de Wagter, G. C. H. E. de Croon, "A Computationally Efficient Moving Horizon Estimator for Ultra-Wideband Localization on Small Quadrotors", *IEEE RA-L*, 2021. [Paper](https://doi.org/10.1109/LRA.2021.3095519), [data](https://doi.org/10.4121/14827680).
4. J. C. Santamaria-Pedrón, R. Berkvens, C. Reaño, J. J. Pérez-Solano, J. Torres-Sospedra, "Performance Evaluation of UWB in Indoor Environments: CIR and Coverage Analysis", *IEEE SENSORS*, 2026 (to appear). [Data](https://doi.org/10.5281/zenodo.21099647).
5. P. Torrico Morón, S. Salimpour, L. Fu, X. Yu, J. Peña Queralta, T. Westerlund, "Benchmarking UWB-Based Infrastructure-Free Positioning and Multi-Robot Relative Localization: Dataset and Characterization", *IEEE Sensors Applications Symposium (SAS)*, 2023. [Paper](https://ieeexplore.ieee.org/document/10254018/), [data](https://github.com/TIERS/uwb-relative-localization-dataset).
6. M. A. Shalaby, S. S. Ahmed, N. Dahdah, C. C. Cossette, J. Le Ny, J. R. Forbes, "MILUV: A Multi-UAV Indoor Localization dataset with UWB and Vision", *IJRR*, vol. 45, no. 11, 2026. [Paper](https://journals.sagepub.com/doi/full/10.1177/02783649251405898), [website](https://www.decar.ca/miluv/), [data](https://doi.org/10.25452/figshare.plus.28386041.v1).

### A preset from your own data (beta)

The [auto-tuner](tools/autotune/README.md) turns a recording of UWB measurements (TWR or TDOA, in line of sight) with ground truth into a starting preset for your system, to fine-tune from there. It also tests it on data left out of the fit:

```bash
python3 tools/autotune/autotune.py my_recording --base lps_twr --name my_system
```

See its [instructions](tools/autotune/README.md#how-to-use-it) for what to record and how to run it in the container.

## Getting started

A `docker/` folder is provided with a ready-to-use image (Ubuntu 24.04, ROS 2 Jazzy, Gazebo Harmonic, PX4, and this repo's plugin/bridge pre-built) as an alternative to setting everything up natively. It requires [Docker](https://docs.docker.com/engine/install/) and the [Docker Compose plugin](https://docs.docker.com/compose/install/).

```bash
cd <ros_ws>/src
git clone --recurse-submodules https://github.com/amartinezsilva/UWBPX4Sim.git
cd UWBPX4Sim/docker
./setup.sh
```

The first build compiles the PX4 toolchain and the full ROS 2 workspace, so it can take a while (15-30 minutes depending on your machine); subsequent runs reuse the cached image and start instantly. `setup.sh` then starts a **persistent** container in the background and drops you into its guided menu:

1. **Run UWBPX4Sim setup** (`setup_simulator.sh`): configure the PX4/Gazebo plugin, models, and layout inside the container. Opens a browser-based GUI (prints the URL, default `http://localhost:5050`) to build the robot layout and tune plugin parameters, then shows setup's progress there, including the optional PX4 re-compile; falls back to terminal prompts if the GUI isn't available.
2. **Launch simulation** (ticks once setup has been run): launches PX4 SITL, Gazebo, and the UWB bridge/offboard nodes via `simulator_launcher.sh`.
3. **Open a shell**: skip the menu and get a plain shell in the container.
4. **Exit**: stops the container, and asks whether to remove it completely instead (default just stops it) -- everything else, including closing your terminal, leaves it running with your configuration intact. Run `./setup.sh` again any time to get back to this same menu.

<table>
  <tr>
    <td width="50%"><img src="docs/images/gui_settings.gif" alt="The setup GUI: loading a demo layout, editing its robots and transceivers, and browsing the plugin parameters"></td>
    <td width="50%"><img src="docs/images/gui_setup_build.gif" alt="The setup GUI: loading demo_util_nlos, selecting the lps_tdoa preset and running setup with the PX4 build until it finishes"></td>
  </tr>
  <tr>
    <td><em>Building a layout and tuning the plugin parameters (3x speed).</em></td>
    <td><em>Loading <code>demo_util_nlos</code>, selecting the <code>lps_tdoa</code> preset and running setup with the PX4 build (sped up).</em></td>
  </tr>
</table>

`docker-compose.yml` bind-mounts the whole repository (plus `ROS2/px4_sim_offboard/trajectories/` onto its installed path) from the host into the container, so editing a layout, a plugin-parameter preset, a custom world, a trajectory CSV, or the plugin source on the host takes effect the next time setup (or the simulation) runs -- no image rebuild needed.

This image is also the base of [mr-radio-localization](https://github.com/amartinezsilva/mr-radio-localization)'s SITL Docker image (`./setup.sh --sim` in that repo's `docker/`), which builds `FROM` it and adds the radar/localization stack on top, building this image first if it's missing. mr-radio-localization also has a standalone image that runs the localization on recorded bags without this simulator.

To run without Docker, see [Running without Docker](docs/advanced_setup.md#running-without-docker).

## Configuring an experiment

A layout YAML in `config/` defines the robots, their spawn poses, the UWB sensors they carry and their trajectories:

```yaml
world: walls_nlos          # optional: a file from worlds/, or a world PX4 ships
uavs:
  - id: 0
    spawn_pose: [3.0, 0.0, 0.0, 0.0, 0.0, 1.57079632679]   # x, y, z, roll, pitch, yaw
    offboard:
      trajectory_csv_file: trajectory_lemniscate_uav.csv
    tags:
      - id: 1
        position: [-0.24, -0.24, -0.06]                    # relative to the robot
ugvs:
  - id: 0
    spawn_pose: [0.0, 0.0, 0.0, 0.0, 0.0, 1.57079632679]
    offboard:
      trajectory_csv_file: trajectory_lemniscate_agv.csv
    anchors:
      - id: 1
        position: [-0.32, 0.3, 0.875]
static_anchors:                                            # optional, not on a robot
  - id: 5
    position: [4.0, 2.0, 2.5]                              # in world coordinates
```

Any robot can carry `tags`, `anchors` or both. Tag ids must be unique across the layout, and so must anchor ids. `uavs` and `ugvs` are optional, as long as there is at least one tag and one anchor. See [`config/`](config/) for complete examples. Build layouts from the setup GUI or edit the files directly, then run setup again.

### Demos

Five ready-made experiments ship in [`config/`](config/). The first two are the LOS and NLOS experiments of the UWBPX4Sim paper (Robot Meets Ranging workshop, ICRA 2026), with a UGV-UAV team carrying anchors and tags; the third takes that team indoors; the last two reproduce real flights with the Loco Positioning presets:

| Layout | Scenario | Preset |
| --- | --- | --- |
| [`demo_los.yaml`](config/demo_los.yaml) | A UGV with four anchors and a UAV with two tags, in open space. The UAV flies 80 m away and back, so noise and dropout grow with distance until the link closes. | `eliko_twr` |
| [`demo_nlos.yaml`](config/demo_nlos.yaml) | The same team side by side past walls of increasing thickness ([`worlds/walls_nlos.sdf`](worlds/walls_nlos.sdf)): a 25 cm wall, a 75 cm corner and a 120 cm section, all hard NLOS, with noise 1.1, 1.6 and 2.2 times the line-of-sight value. | `eliko_twr` |
| [`demo_hallway.yaml`](config/demo_hallway.yaml) | The same team in a building ([`worlds/hallway_rooms.sdf`](worlds/hallway_rooms.sdf)): a hallway with three rooms on each side, plasterboard inside, concrete outside and on the roof, and windows at the end of the hallway and in the two middle rooms. The UGV starts in a room, turned 60° from the UAV, which waits in front of the door in line of sight. The UGV visits three rooms while the UAV flies along the hallway, then parks by the window. The UAV flies out of the window, and once it is outside the UGV visits the other three rooms while the UAV flies around the building, coming back in through a middle room's window to land in the hallway. The robots keep in step with [hold points](docs/advanced_setup.md#hold-points), and both odometries drift, with systematic scale errors, random walks and a gyro bias. | `eliko_twr` |
| [`demo_util_nlos.yaml`](config/demo_util_nlos.yaml) | One of the [UTIL](https://utiasdsl.github.io/util-uwb-dataset/) dataset's real NLOS flights [2]: its eight surveyed anchors, a metal and three wooden cabinets blocking four of them ([`worlds/util_nlos.sdf`](worlds/util_nlos.sdf)), and the recorded path flown by an x500. | `lps_tdoa` |
| [`demo_lps_twr.yaml`](config/demo_lps_twr.yaml) | One of Pfeiffer et al.'s real TWR flights [3]: the eight surveyed Loco Positioning anchors of the TU Delft Cyberzoo, and the recorded star-shaped path flown by an x500, in line of sight. | `lps_twr` |

<table>
  <tr>
    <td width="50%"><img src="docs/images/demo_util_nlos.gif" alt="The UTIL NLOS demo in RViz: the drone flies its recorded loops among the eight anchors, with links fading when a measurement drops and the cabinets blocking four anchors"></td>
    <td width="50%"><img src="docs/images/demo_nlos.gif" alt="The NLOS demo in RViz: the UGV drives along the wall and stops at its corner while the UAV flies around the corner, so their links cross the wall"></td>
  </tr>
  <tr>
    <td><em><code>demo_util_nlos</code> (6x speed): the recorded path, the eight anchors and the live links, with the metal (grey) and wooden (brown) cabinets.</em></td>
    <td><em><code>demo_nlos</code> (8x speed, camera following the UAV): the UGV and the UAV, each carrying its own transceivers, move along the wall until the corner puts it between them.</em></td>
  </tr>
</table>

Run one with its preset, for example:

```bash
./setup_simulator.sh --layout config/demo_util_nlos.yaml --params lps_tdoa
```

To mark an obstacle's material, add a `<uwb:material>` element to its model (or to one of its collisions), and declare the `uwb` prefix on the world's `<sdf>` root:

```xml
<sdf version="1.9" xmlns:uwb="https://github.com/amartinezsilva/UWBPX4Sim">
  ...
  <model name="wall_1">
    <uwb:material>concrete</uwb:material>
```

A `__material_<name>` suffix on the model name, e.g. `wall_1__material_concrete`, also still works. See the [measurement model](docs/measurement_model.md#link-geometry) for details. To use a material that isn't built in, define it in the preset first: see [Custom materials](docs/measurement_model.md#custom-materials).

## Output topics

| Mode | Measurements | Ground truth |
| --- | --- | --- |
| TWR | `/uwb_gz_simulator/distances/aItJ` | `/uwb_gz_simulator/distances_ground_truth/aItJ` |
| TDOA | `/uwb_gz_simulator/tdoa/aIaKtJ` | `/uwb_gz_simulator/tdoa_ground_truth/aIaKtJ` |

`I` and `K` are anchor ids (`I` is the TDOA reference, the lowest anchor id) and `J` is the tag id. All of these topics are bridged to ROS 2, but only the active mode publishes. Each robot also publishes `/<prefix>/odom` and `/<prefix>/gt`, with prefix `uav_<id>` or `ugv_<id>`.

## Using the plugin on its own

The Gazebo plugin also works without PX4 or ROS 2, in your own Gazebo Harmonic world with your own robots. See [`examples/barebones/`](examples/barebones/).

## Documentation

- [UWB basics](docs/uwb_basics.md): a short introduction to UWB ranging, TWR and TDoA, and common setups, for readers new to UWB.
- [Measurement model](docs/measurement_model.md): equations, materials and all plugin parameters.
- [Preset calibration and validation](docs/validation.md): how each preset was calibrated, how it is evaluated, and its results.
- [Auto-tuner (beta)](tools/autotune/README.md): how to get a preset from your own recording.
- [Advanced setup](docs/advanced_setup.md): running without Docker, full layout reference, adding vehicle types, manual installation and ROS 2 interfaces.

## Cite this work

UWBPX4Sim is the simulation environment of the following work. If you use it in your research, please cite:

> A. Martínez-Silva, D. Alejo, L. Merino and F. Caballero, "Radio-based Multi-Robot Odometry and Relative Localization," *2026 IEEE International Conference on Robotics and Automation (ICRA)*, Vienna, Austria, 2026, pp. 17557–17564, doi: [10.1109/ICRA57385.2026.11696767](https://doi.org/10.1109/ICRA57385.2026.11696767).

```bibtex
@inproceedings{martinezsilva2026radio,
  author    = {Mart{\'i}nez-Silva, Andr{\'e}s and Alejo, David and Merino, Luis and Caballero, Fernando},
  title     = {Radio-based Multi-Robot Odometry and Relative Localization},
  booktitle = {2026 IEEE International Conference on Robotics and Automation (ICRA)},
  address   = {Vienna, Austria},
  year      = {2026},
  pages     = {17557--17564},
  doi       = {10.1109/ICRA57385.2026.11696767}
}
```
