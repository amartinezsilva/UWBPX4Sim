# `dwm1001dev_twr` calibration (in progress)

Scripts for a preset for Qorvo's DWM1001-DEV boards (DW1000) running TIERS's ToF firmware, from Morón et al.'s dataset (IEEE SAS 2023; [TIERS/uwb-relative-localization-dataset](https://github.com/TIERS/uwb-relative-localization-dataset), MIT licence). The data isn't in the repo: put `case_1/final_data.csv` at `~/datasets/tiers_uwb/final_data.csv` and the ROS 2 bags of `case_3/ros2/` under `~/datasets/tiers_uwb/case_3/`, or pass the path as the first argument. The Case III scripts run in the simulator's container (ROS 2), with the data copied to the same place in its home.

| Script | What it does |
| --- | --- |
| `dataset.py` | Loads Case I (one static pair, 1-50 m, 12 orientations) |
| `01_case1_sanity.py` | Settings and ranges per setting, OptiTrack against nominal distance, error and noise facing each other. No fitting. Standard library only |
| `02_case1_noise_bias.py` | Facing each other: noise per distance (quantisation removed) and bias against 20 log10 d (least squares, Theil-Sen), fitted on 1-16 m and checked on 18-50 m |
| `bags.py` | Reads the ROS 2 bags (Cases II-IV): ranges per pair (decoded by hand, see the file), OptiTrack poses |
| `03_case3_sanity.py` | Case III: robot positions, and per pair the distance, number of ranges, median error and noise, per layout. No fitting |
| `04_case3_joint_fit.py` | Case III: received-power slope and one offset per radio, fitted jointly on all 84 pair medians (least squares and Huber), with each layout left out in turn |

## Decisions and findings

- **Radio settings from the authors' public firmware** ([TIERS/dynamic-uwb-firmware](https://github.com/TIERS/dynamic-uwb-firmware), `Dynamic/TOF`), assumed to be the one used: the dataset's topic names match its ROS package, and the paper only says "custom firmware for ToF ranging". Channel 5, 64 MHz PRF, 128-symbol preamble, 6.8 Mbps; SS-TWR with drift correction from the carrier integrator; fixed antenna delays on every unit; TX power at the chip's default.
- **Quantised ranges, not repeated rows.** Ranges come in 18.76 mm steps (the firmware's float32 time of flight), so a setting has only 5-10 distinct values. Equal neighbours occur barely more often than chance (21.7 % against 19.2 %), so every row counts as a measurement.
- **Noise needs an estimator that handles the 18.76 mm step:** the median absolute deviation is usually one step, so the robust sd reads 2.8 cm almost everywhere.
- **Noise, facing each other: 2.2-3.1 cm at most distances, with no growth out to 50 m.** Some distances reach 4 cm, and 14 m is an anomalous spot (12 cm, 9 % gross outliers).
- **Received-power bias, facing each other: +1.03 cm/dB** (Theil-Sen over 1-16 m; least squares +1.09, r = 0.63), +11 cm at 1 m, like `lps_twr` and UTIL's DW1000 data (0.98-0.99). Beyond 16 m the bias grows more slowly than the line (median -9 cm below it, -26 to +5 cm): consistent with the bias saturating (APS011's curve does), but within reach of the nominal distances' error, so not established.
- **Nominal distances are within about ±9 cm:** OptiTrack differs from the nominal distance by -7.3 to +9.1 cm over 1-16 m. Beyond 16 m only the nominal distance exists, so biases there carry that uncertainty.
- **Case III's ranges** are rounded to 1 cm, and each pair is published twice (both directions, same ranges), so 28 pairs per layout. The robots stood still to within 4 mm. True distances are between the robots' OptiTrack origins: how each node sits on its robot isn't documented, so per-pair errors include a few cm of mounting geometry.
- **Case III joint fit (Huber): k_P +0.94 cm/dB** (least squares +1.04; 0.79-1.04 with a layout left out), agreeing with Case I's +1.03. **Radio offsets at 2 m: +8.8 to +23.7 cm, mean +14.5 cm, sd 5.7 cm**; a pair's offset is the sum of two radios', so pairs average +29 cm at 2 m (Case I's single pair: +17 cm) and spread with sd 8.0 cm once the mean is removed. Each radio's offset moves by at most 2.2 cm with a layout left out. What slope and offsets don't explain: 5.8 cm robust sd (8.3 cm sd), the per-position error also left unmodelled in the Valencia presets.
- **Offsets centred on zero**, like every preset (a calibrated system): the uncalibrated mean (+29 cm per pair at 2 m in Case III) is documented, not simulated; the preset keeps the spread between pairs (sd 8.0 cm).
