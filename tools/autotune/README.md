# Auto-tuner (beta)

Turns a recording of UWB ranges (TWR) or TDOA values with ground truth into a preset, in line of sight. The preset is a **starting point**: check it against your data and fine-tune it for your system. How it works and how well: [design](DESIGN.md).

## How to use it

You need the simulator's container running (see [Getting started](../../README.md#getting-started)). Run everything on the host, from the repository's root.

**1. Prepare the recording.** Put `ranges.csv` (or `tdoa.csv`) and `poses.csv` in a folder inside the repository, here `my_recording/` (see [What it needs](#what-it-needs)). Let the container write in it:

```bash
chmod a+w my_recording
```

**2. Build the replay harness**, once. It tests the preset at the end:

```bash
bash tools/calibration/plugin_replay/build.sh
```

**3. Check the recording.** This prints what it can show, whether the ground truth is good enough, and the estimates. It writes nothing:

```bash
docker exec -w /home/jazzy/ros2_ws/src/UWBPX4Sim uwbpx4sim \
  python3 tools/autotune/autotune.py my_recording
```

**4. Write the preset.** `--base` is the preset closest to your hardware ([which one](../../README.md#calibration-datasets)): it gives the values a recording can't show, such as obstacles and dropout. For TDOA, that's `lps_tdoa`. `--name` is yours to choose:

```bash
docker exec -w /home/jazzy/ros2_ws/src/UWBPX4Sim uwbpx4sim \
  python3 tools/autotune/autotune.py my_recording --base lps_twr --name my_system
```

It fits on the first 70 % of the recording and tests on the rest. If you have a second recording, add `--test other_recording`: it fits on all of the first and tests on the second.

**5. Read `my_recording/my_system_report.md`.** It compares the real errors with the simulated ones, for the new preset and the base. Use the new preset if its noise and total error W1 are lower than the base's; if not, the base fits your system as well.

**6. Use the preset.** Copy it to the presets folder:

```bash
cp my_recording/my_system.yaml uwb_gazebo_plugin/presets/
```

It then shows under *Custom presets* in the setup GUI, or run setup with `./setup_simulator.sh --params my_system`. In the file, each value says if it was measured, with its 90 % interval, or comes from the base.

## What it needs

A folder with two CSV files, on the **same clock**, in seconds and metres:

`ranges.csv`, one row per range:

| t | anchor | tag | range |
| --- | --- | --- | --- |
| 12.310 | A1 | T1 | 4.52 |

For TDOA, `tdoa.csv` instead: the distance to anchor B minus the distance to anchor A.

| t | anchor_a | anchor_b | tag | tdoa |
| --- | --- | --- | --- | --- |
| 12.310 | A1 | A2 | T1 | -0.83 |

`poses.csv`, the true position of each **antenna** (not of the robot's centre):

| t | id | x | y | z |
| --- | --- | --- | --- | --- |
| 0 | A1 | 0.00 | 0.00 | 2.10 |
| 12.300 | T1 | 3.95 | 1.20 | 1.05 |

- **Ids** are any text, the same in both files.
- **Fixed devices** need one row; moving ones a track, with gaps of 0.5 s at most.
- **Extra columns** are ignored.
- **Fast recordings** are thinned to about 20 values per second and pair.
- **Antenna position** from the robot's: `robot position + rotation x antenna's offset on the robot`.
- **Rosbags** aren't read yet: export the ranges and poses to these files.

What to record: movement through the space you'll simulate, near and far from the anchors, with about 30 s standing still. The longer, the better.

## What it tells you

- **What the recording can show:** which parameters can be estimated from it, and what is missing for the others.
- **Whether the ground truth is good enough.** Its errors would end up in the preset as UWB noise:

| Check | Finds |
| --- | --- |
| Clock offset | Ranges and positions out of step, up to 1 s |
| Tag antenna position | A tag's antenna that isn't where `poses.csv` says, by about 50 cm (often 30 cm). Needs 500 s of ranges |
| Drifting ground truth | Positions that wander by about 5 cm or more, or the robot's own body in the way of several links |

If a check fails, the tool stops; `--force` goes on.

**Check the anchors' positions yourself:** the tool can't tell a misplaced anchor from multipath.

- **The estimates**, each with a 90 % interval:

| Parameter | Estimated from | Needs |
| --- | --- | --- |
| `receiver_noise_stddev_cm` | Change between consecutive ranges, standing still | 10 s still; imprecise without |
| `multipath_stddev_cm`, `multipath_length_m` | How much the error differs between two positions, against how far apart they are | 50 m travelled |
| `undetected_path_probability`, `undetected_path_mean_cm` | The long tail of the error | 50 m travelled |
| `power_bias_cm_per_db` | Slope of the error against distance loss, within each pair | Distances that change 2-fold |
| `bias_min_cm`, `bias_max_cm` | Spread of the pairs' typical errors (in TDOA, of the anchors') | 6 pairs (in TDOA, 6 anchors) |

A term that can't be told from zero is switched off, unless the fit gets clearly worse without it. It assumes line of sight: leave out ranges taken through obstacles, **including the robot's own body** (on a drone, the anchors on the far side of it from the tag).
