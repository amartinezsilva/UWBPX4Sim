# Preset calibration and validation

How each preset was calibrated from real data, and how well it reproduces that data. The model the presets parameterise, with every equation and parameter, is described in [Measurement model](measurement_model.md).

## Contents

- [Method](#method)
- [Calibration](#calibration)
  - [Eliko TWR preset (`eliko_twr`)](#eliko-twr-preset-eliko_twr)
  - [Loco Positioning TDOA preset (`lps_tdoa`)](#loco-positioning-tdoa-preset-lps_tdoa)
  - [Loco Positioning TWR preset (`lps_twr`)](#loco-positioning-twr-preset-lps_twr)
  - [DWM3000EVB TWR preset (`dwm3000evb_twr`)](#dwm3000evb-twr-preset-dwm3000evb_twr)
  - [DWS1000 TWR preset (`dws1000_twr`)](#dws1000-twr-preset-dws1000_twr)
  - [DWM1001-DEV TWR preset (`dwm1001dev_twr`)](#dwm1001-dev-twr-preset-dwm1001dev_twr)
  - [DWM1000 TWR preset (`dwm1000_twr`)](#dwm1000-twr-preset-dwm1000_twr)
- [Known limits](#known-limits)
- [Reproducing the results](#reproducing-the-results)
- [References](#references)

## Method

Every preset is checked the same way. The dataset's geometry is replayed through the plugin's own code ([replay harness](../tools/calibration/plugin_replay/README.md)): the real `Configure` and `PreUpdate`, with the preset, at its rate, and the transceivers exactly where the data had them. The simulated errors are then compared with the real ones. This tests the measurement model given the true geometry; a full simulation adds physics and controllers on top (see [Demos](#demos)).

### Data preparation

- **Links:** the unit of comparison is one tag-anchor pair at one position (static data) or along a 0.5 m segment of true distance (moving data).
- **Offsets:** presets centre the offsets on zero, so the real data's mean offset is removed first.
- **Corrupted exchanges** are excluded by a rule stated per dataset; **quantised** data has the simulated ranges rounded to the same resolution.
- **Weighting:** every link counts equally. Gross outliers (1 m or more; with obstacles, 3 m or more) are excluded from the distribution metrics and reported apart.
- **Replicates:** 20, each with its own seed, offsets and multipath error. Simulated values are the median [5-95 % range].
- **In-sample or held-out:** each preset says whether the data shown was used to fit it.

### Metrics

Noise is each link's error with its median removed; the total error keeps the offsets.

| Metric | Definition | Tests |
| --- | --- | --- |
| Noise W1, total W1 | Wasserstein-1 distance between the real and simulated distributions, cm; 0 is a perfect match | Noise level and shape; with the offsets |
| KS | Kolmogorov-Smirnov statistic, scale-free | Shape |
| 95th percentile | Of the absolute total error | Tails |
| Noise robust sd | 1.4826 x median absolute deviation | $`\sigma`$ |
| Short-term noise | Robust sd of consecutive differences / $`\sqrt{2}`$ | Receiver noise |
| Tails, still / moving | Share beyond 5 x the real robust sd, with both ends still or either moving | Undetected direct path |
| Gross errors | Share 1 m or more from the link's median | Failures (not modelled) |
| Asymmetry | $`(p_{95} + p_5 - 2p_{50})/(p_{95} - p_5)`$ of the noise: positive when long errors outweigh short ones [12, 13] | Undetected direct path |
| Correlation at 0.1 / 0.3 / 1 m | Of a link's error between ranges that far apart along the path [14] | Multipath error |
| Spread between positions | Robust sd of the link medians within an anchor | Multipath error, offsets |
| Error against $`L`$ | Slope of the link median error against $`L = 20\log_{10} d`$ within an anchor, cm/dB [6, 15] | Power bias |
| Packet reception | Share of attempts that give a range, per bin of loss [16] | Dropout curve |
| NLOS shift, spread change | Per obstacle: change of the median and of the robust sd against the same geometry in LOS | Materials, hard NLOS |

### Reporting

Per preset and experiment: one table (real value, simulated median and its 5-95 % range) and one figure, real in blue, simulated in orange, from the same code for every preset ([`plugin_replay/compare.py`](../tools/calibration/plugin_replay/compare.py)). How to read the figure's panels:

- **Error CDF:** the share of measurements with an error below each value. Offsets, noise and undetected-path excesses all show here; the closer the curves, the more the simulated errors look like the real ones overall.
- **Noise:** each link's typical error (its median) removed, so only the scatter around it remains. The width is the noise level, the wings mostly the ranges where the direct path wasn't detected.
- **Error against L:** each dot is the typical error of a group of links against their loss, both relative to their anchor's mean. The slope is the received-power bias: weaker signals read longer.
- **Packet reception** (only where the real reception drops): the share of attempts that give a range, against the distance loss. It shows where links start to fail.

### Demos

A replay leaves out what a full simulation adds: the robots' physics and controllers (hover jitter, tracking error) and Gazebo building the entities. Each dataset gets a demo in [`config/`](../config/), run end to end as a user would. Three exist: `demo_los` (Eliko), `demo_util_nlos` (UTIL), `demo_lps_twr` (Pfeiffer et al.). Not yet done: demos for Santamaria-Pedrón et al., TIERS and MILUV, and comparing a demo's own recorded poses, replayed, against the demo.

## Calibration

Each preset is evaluated with the protocol in [Method](#method): its tables give the real value, the simulated median and 5-95 % range over 20 replicates, and a real-against-real reference where the data has one. Results from the earlier evaluation, where some remain, are marked as such.

In every preset's table, values marked *Assumption* aren't measured on that system's data: they're borrowed from another preset or a datasheet, or are defaults, and the Origin column says which. The preset files mark the same values `ASSUMPTION`.

### Eliko TWR preset (`eliko_twr`)

**Data:** the Eliko dataset [8], run `experiment1_gt_v2`: four anchors on a UGV ranging to two tags hanging under a DJI Matrice M210, LOS, under 10 m apart, for about 3 min (the UAV on the ground while the UGV drives, then flying up to 5 m). Both robots are located by LiDAR, not motion capture: in flight the ground truth's own error moves every pair together by up to ±20 cm, so the flight is also compared with that shared error removed. **Covers** ground and flight in LOS. **Not covered:** obstacles (*Assumption:* as `lps_tdoa`), ranges beyond 10 m (*Assumption:* dropout from Eliko's documentation [7], 2 % at 10 m to 90 % at 70 m, none beyond 75 m), packet reception (the driver's gaps aren't the radio's). Scripts: [`tools/calibration/eliko/`](../tools/calibration/eliko/).

| Parameter | Value | From |
| --- | --- | --- |
| `receiver_noise_stddev_cm` | 12 | Eliko's range errors [7]: sd 9-12.6 cm per pair. The total: this data doesn't separate the multipath error |
| `bias_min_cm`, `bias_max_cm` | -21, 21 | Pair offsets, sd 12.2 cm, one per anchor and one per tag; mean removed |
| `update_rate_hz` | 10 | Eliko's documentation [3] (this run: 2-3.5 Hz per pair) |
| Multipath error, undetected direct path, power bias | off | No evidence on this data (below) |

Replayed with both robots along their recorded paths, 20 replicates:

| Metric | Ground, real | Ground, simulated | Flight, real | Flight, simulated |
| --- | ---: | ---: | ---: | ---: |
| Total error W1 (cm) | | 7.29 [3.47, 10.5] | | 6.00 [3.17, 10.2] |
| Noise W1 (cm) | | 1.46 [1.14, 1.94] | | 1.13 [0.96, 1.33] |
| 95th percentile of \|error\| (cm) | 44.0 | 33.3 [28.5, 36.0] | 43.8 | 32.7 [27.9, 37.1] |
| Noise robust sd (cm) | 5.75 | 8.18 [6.77, 9.23] | 8.36 | 9.06 [8.42, 10.2] |
| Short-term noise (cm) | 8.32 | 11.7 [10.1, 13.2] | 8.59 | 11.9 [10.8, 13.0] |
| Spread between positions (cm) | 11.1 | 8.5 [5.0, 13.9] | 16.8 | 8.3 [4.5, 12.5] |
| Tails (%) | 3.9 | 1.6 [0.5, 2.5] | 1.0 | 0.05 [0, 0.13] |

Flight: shared ground-truth error removed.

![Eliko run: error CDF, noise, error against L](images/eliko_twr.png)

*Figure 1: Eliko's run, ground and flight, as recorded. The noise matches; the real total error is wider, from the ground truth's own drift in flight, which also tilts the real power-bias slope (-2.9 cm/dB). The spike at zero in the noise panel, real and simulated alike, comes from links with few ranges, whose median is one of them.*

- **Reproduced:** the noise distribution (noise W1 1.1-1.5 cm), with the 12 cm floor from Eliko's own characterisation.
- **Limits:** the total error is wider in reality (95th percentile 44 against 33 cm) and so are the real tails; the real error is correlated in time (0.53 at 0.1 m in flight) and the simulated one isn't. The multipath error reproduces the correlation, but every setting tried lost noise W1, and the correlation is clearest in flight, where the LiDAR ground truth's error is slow too: the data can't tell the radio's from the ground truth's, so the multipath error stays off.
- **No power bias:** the slope changes sign between ground and flight (+1.6 against -1.7 cm/dB).
- **No shadowing:** the tags hang under the M210 and their lines to the anchors point down, away from the body.

### Loco Positioning TDOA preset (`lps_tdoa`)

**Data:** UTIL [1], Bitcraze Loco Positioning (DW1000, channel 2): 61 static tests of one minute (25 LOS at 1-6.5 m, 36 with one of six objects on a leg) and 30 TDoA2 flights of a Crazyflie with 8 anchors (21 LOS in four constellations, 9 with static wooden and metal boxes), Vicon ground truth. **Covers** static and flight, LOS and NLOS. **Not covered:** long range (*Assumption:* link budget and dropout as `eliko_twr`). Everything here is in-sample except the wooden-box flights. Scripts: [`tools/calibration/lps_tdoa/`](../tools/calibration/lps_tdoa/).

| Parameter | Value | From |
| --- | --- | --- |
| `receiver_noise_stddev_cm`, `multipath_stddev_cm`, `multipath_length_m` | 3.21, 4.47, 0.65 | Per leg: static noise, and flight noise (5.5 cm in total); length as `lps_twr` |
| `power_bias_cm_per_db` | 0.98 | LOS distance test |
| `bias_min_cm`, `bias_max_cm` | -3.6, 3.6 | Offsets of the distance test |
| `undetected_path_probability`, `undetected_path_mean_cm` | 0.05, 25 | Flight tails |
| `hard_nlos_loss_db`, `nlos_noise_doubling_db`, `material_metal_detour_loss_db` | 4, 29, 30 | Static obstacle tests: each object's shift and change of spread |
| `shadowing_probability_per_db`, `shadowing_mean_cm` | 0.035, 100 | Metal flights (trials 3 and 4) |
| `tdoa_pairing` | `consecutive` | TDoA2 pairs the anchors in a ring |
| Plastic, cardboard, foam | built in | *Assumption:* not from a standard, tested only on these objects |

#### Static data

Each test replayed with its obstacle as a box from UTIL's markers, 20 replicates; each replicate is one room (one multipath error field) for all tests, as UTIL's radios stayed in place.

| LOS | Real | Simulated |
| --- | ---: | ---: |
| Total error W1 (cm) | | 5.02 [1.15, 18.9] |
| Noise W1 (cm) | | 0.28 [0.27, 0.30] |
| 95th percentile of \|error\| (cm) | 13.9 | 20.2 [14.2, 45.1] |
| Noise robust sd (cm) | 4.53 | 4.53 [4.43, 4.59] |
| Short-term noise (cm) | 3.01 | 4.55 [4.44, 4.57] |
| Spread between positions (cm) | 5.69 | 5.60 [3.63, 8.00] |
| Error against $`L_B - L_A`$ (cm/dB) | 1.07 | 1.09 [0.03, 1.52] |

![UTIL static LOS tests: error CDF, noise, error against L](images/lps_tdoa_static.png)

*Figure 2: UTIL's static LOS tests. Noise, persistent error per position and power bias all match; the wide range of the total error comes from each simulated room drawing new offsets and a new field for the two radios.*

| Obstacle on the leg | Shift, real (cm) | Shift, simulated | Spread change, real (cm) | Simulated |
| --- | ---: | ---: | ---: | ---: |
| Cardboard | +0.7 | -1.0 [-1.9, +0.1] | -0.2 | 0.0 |
| Foam | -0.5 | -0.1 [-1.2, +1.0] | -0.1 | -0.1 |
| Plastic | -3.5 | -4.3 [-5.2, -4.0] | +0.2 | +0.1 |
| Wooden shelf | -11.2 | -6.5 [-7.4, -6.0] | -0.2 | +0.4 |
| Wooden cabinet | -4.5 | -9.9 [-11.2, -8.7] | +1.2 | +0.4 |
| Metal | -28.1 | -27.9 [-33.7, -22.0] | +1.9 | +2.3 |

![UTIL static NLOS tests: shift of the error by material](images/lps_tdoa_static_shift.png)

*Figure 3: How much each object shifts the error, against the LOS reference. Heavier objects shift it more, in reality and in the simulation; metal and plastic match, wood is off both ways.*

#### Flight data

Each flight replayed along its Vicon path, the boxes fitted to UTIL's surveyed corners, 20 replicates.

| LOS | Real | Simulated |
| --- | ---: | ---: |
| Total error W1 (cm) | | 1.12 [0.91, 1.52] |
| Noise W1 (cm) | | 0.36 [0.27, 0.59] |
| 95th percentile of \|error\| (cm) | 26.4 | 23.7 [21.7, 25.3] |
| Noise robust sd (cm), all | 7.10 | 7.11 [6.99, 7.24] |
| Noise robust sd (cm), constellation 1 / 2 / 3 / 4 | 6.0 / 6.3 / 9.5 / 7.7 | 7.1 / 7.2 / 7.2 / 7.0 |
| Tails (%), constellation 1 / 2 / 3 / 4 | 0.08 / 0.13 / 5.5 / 1.6 | 2.6 / 2.5 / 1.1 / 1.6 |
| Tails (%), still / moving | 1.65 / 2.44 | 1.67 / 2.04 |
| Correlation at 0.1 / 0.3 / 1 m | 0.34 / 0.23 / 0.10 | 0.54 / 0.32 / 0.07 |
| Spread between positions (cm), constellations 1-4 | 2.4-3.7 | 4.5-4.9 |
| Error against $`L_B - L_A`$ (cm/dB) | 0.92 | 0.96 [0.80, 1.07] |

![UTIL LOS flights: error CDF, noise, error against L](images/lps_tdoa_flights_los.png)

*Figure 4: UTIL's LOS flights, all constellations. The error distribution, the noise and the power bias match when pooled.*

| NLOS, by trial | Wooden box (2) | Metal box (3) | Metal and wooden boxes (4) |
| --- | ---: | ---: | ---: |
| Noise robust sd (cm), real / simulated | 8.0 / 7.2 | 9.6 / 8.9 | 11.7 / 10.0 |
| 95th percentile of \|error\| (cm) | 29.8 / 24.0 | 171 / 126 | 167 / 131 |
| Tails (%) | 2.0 / 1.3 | 7.7 / 7.6 | 7.1 / 6.6 |
| Gross errors, 1 m or more (%) | 0.12 / 0.01 | 4.4 / 2.6 | 3.7 / 2.8 |
| Error against $`L_B - L_A`$ (cm/dB) | 0.64 / 0.96 | 0.18 / 1.55 | -0.35 / 0.72 |
| Total error W1 (cm), simulated | 3.84 | 7.00 | 7.33 |

![UTIL NLOS flights: error CDF, noise, error against L](images/lps_tdoa_flights_nlos.png)

*Figure 5: UTIL's NLOS flights, trials 2-4 pooled. Behind metal the real error jumps by 1-2 m in runs; shadowing reproduces most of these tails.*

- **Reproduced:** static and flight noise, the persistent error per position (static), the power bias in LOS, the metal and plastic shifts and metal's wider spread, the flight tails pooled, still and moving, and behind metal (7.6 against 7.7 %). Blocked links keep measuring (78-99 % of their rate), as the model assumes.
- **Limits:**
  - Wood as a solid box: the hollow cabinet's shift is over-predicted (-9.9 against -4.5 cm), the shelf's under-predicted (-6.5 against -11.2 cm).
  - Noise level and outlier rate belong to the installation: one preset gives the quiet constellations 1 and 2 too much noise and too many tails, and constellation 3 too few.
  - In flight the correlation starts too high and the spread between positions overshoots (see [Multipath error](measurement_model.md#direct-path-detected-multipath-error)).
  - Static short-term noise is too high (4.6 against 3.0 cm): real values 25 ms apart share part of their error.
  - Behind obstacles in flight the real power bias vanishes (0.18 cm/dB behind metal against 1.55 simulated), and gross errors behind metal are under-produced (2.6 against 4.4 %).

#### A second installation

Pfeiffer et al.'s TDoA flights [2] (same hardware, another arena) are about three times noisier (robust sd 21.3 against 6.5 cm), because of a few low anchors that are noisy in that arena's TWR flights too: the noise belongs to the installation. Its TDOA legs are also noisier than its TWR ranges (`lps_twr` run in TDOA mode is 25 % too narrow), so each mode has its own preset. From an earlier evaluation whose scripts weren't kept, these values reproduced its held-out flights (W1 1.59 cm, each pair's median removed); start from `lps_tdoa` and set them to simulate a noisier installation:

| Parameter | Value |
| --- | --- |
| `receiver_noise_stddev_cm`, `multipath_stddev_cm` | 5.19, 7.23 |
| `undetected_path_probability`, `undetected_path_mean_cm` | 0.45, 22.7 |
| `power_bias_cm_per_db` | 1.27 |
| `bias_min_cm`, `bias_max_cm` | -14.0, 14.0 |
| `update_rate_hz` | 5 |

### Loco Positioning TWR preset (`lps_twr`)

**Data:** Pfeiffer et al. [2], a Crazyflie 2.1 ranging to 8 Loco Positioning anchors (DWM1000, channel 2), LOS flights, OptiTrack ground truth. Six trajectories flown twice: one flight of each fits, the other validates. **Covers** flight in LOS. **Not covered:** obstacles, long range, dropout (*Assumption:* as `lps_tdoa`).

| Parameter | Value | From |
| --- | --- | --- |
| `receiver_noise_stddev_cm`, `multipath_stddev_cm`, `multipath_length_m` | 2.60, 7.04, 0.65 | Short-term noise; noise against speed (7.5 cm in total) |
| `undetected_path_probability`, `undetected_path_mean_cm` | 0.2, 20 | Tails; long readings come in runs and repeat in place |
| `power_bias_cm_per_db`, `power_bias_ref_loss_db` | 0.99, 16.6 | Error against $`L`$ within each anchor; $`L_P`$ the flights' mean loss |
| `bias_min_cm`, `bias_max_cm` | -12, 12 | Anchor offsets, sd 6.9 cm; mean -22.5 cm removed |
| `update_rate_hz` | 30 | Ranges per second per anchor |

Held-out flights replayed along their OptiTrack paths, 20 replicates. Scripts: [`tools/calibration/lps_twr/`](../tools/calibration/lps_twr/).

| Metric | Real | Simulated |
| --- | ---: | ---: |
| Total error W1 (cm) | | 1.66 [0.90, 6.11] |
| Noise W1 (cm) | | 0.80 [0.60, 1.02] |
| 95th percentile of \|error\| (cm) | 33.8 | 30.4 [28.3, 36.9] |
| Noise robust sd (cm) | 5.74 | 5.82 [5.68, 6.13] |
| Short-term noise (cm) | 2.67 | 3.20 [3.14, 3.31] |
| Correlation at 0.1 / 0.3 / 1 m | 0.71 / 0.51 / 0.17 | 0.71 / 0.45 / 0.11 |
| Spread between positions (cm) | 6.87 | 6.20 [5.67, 6.81] |
| Tails (%), all / still / moving | 3.7 / 1.6 / 4.2 | 2.9 / 1.0 / 3.2 |
| Error against $`L`$ (cm/dB) | 0.74 | 0.82 [0.49, 1.23] |

![Loco Positioning TWR flights: error CDF, noise, error against L and packet reception ratio](images/lps_twr_flights.png)

*Figure 6: Loco TWR flights (held-out and fitting) against the plugin. The two error distributions nearly coincide, and so does the slope of the power bias.*

- **Reproduced:** the error distribution, the noise level and its structure in space (an error fixed in place that the tag sweeps through, repeating between flights), and the power bias (0.99 cm/dB, as UTIL's 0.98 on the same radio).
- **Limits:** short-term noise 0.5 cm high; tails slightly low; real gross errors (1 m or more, 0.04 %) aren't produced.
- **Offsets:** TWR reads 22.5 cm short on average, and each anchor's offset repeats between flights (0.99). The preset keeps only the spread; shift both bounds by -22.5 cm for uncalibrated hardware.

### DWM3000EVB TWR preset (`dwm3000evb_twr`)

**Preliminary.** This is the only DW3000 data available, one campaign whose logged ranges had to be rebuilt (below). The preset is kept as fitted, pending more conclusive data; its mismatches aren't tuned away.

**Data:** Santamaria-Pedrón et al. [9], Qorvo DWM3000EVB modules (DW3000, channel 5, 6.8 Mbps, EU maximum power) on tripods at 1.5 m, static, LOS: an office lab (46 points, 4 anchors, up to 10 m) and a 60 m corridor (47 points). A firmware bug corrupts the anchor's last timestamp, so ranges were rebuilt as drift-corrected SS-TWR from the intact ones (checked on the DW1000 half, where it matches DS-TWR within 0.05 cm per link), and 3.8 % of exchanges reading metres short were excluded. **Covers** static LOS, out to 60 m. **Not covered:** motion, obstacles (*Assumption:* as `lps_tdoa` at 6.5 GHz). Scripts: [`tools/calibration/dwm3000evb/`](../tools/calibration/dwm3000evb/).

| Parameter | Value | From |
| --- | --- | --- |
| `carrier_frequency_ghz`, `path_loss_exponent` | 6.5, 2.0 | Channel 5; received power falls with $`\gamma`$ = 1.9-2.2 |
| `receiver_noise_stddev_cm`, `multipath_stddev_cm`, `multipath_length_m` | 3.00, 9.01, 0.65 | Noise within a link; error per position; *Assumption:* the length, as `lps_twr`'s |
| `max_link_loss_db`, `dropout_center_loss_db`, `dropout_width_db`, `min_dropout_probability` | 35, 37.5, 4.33, 0.0041 | Success rate against $`L`$, lab and corridor |
| `power_bias_cm_per_db`, `power_bias_ref_loss_db` | 0.6, 6.0 | Slope within each environment; offsets measured at 2 m |
| `bias_min_cm`, `bias_max_cm` | -5.4, 5.4 | Anchor offsets at 2 m, sd 3.1 cm; mean -1.2 cm removed |

Same geometry replayed, 20 replicates, each anchor keeping one offset:

| Metric | Real | Simulated |
| --- | ---: | ---: |
| Total error W1 (cm) | | 13.1 [12.0, 15.3] |
| Noise W1 (cm) | | 0.88 [0.86, 0.90] |
| 95th percentile of \|error\| (cm) | 38.6 | 26.7 [23.3, 30.0] |
| Noise robust sd (cm) | 2.09 | 2.90 [2.86, 2.96] |
| Spread between positions (cm), lab / corridor | 7.9 / 12.7 | 9.1 / 10.4 |
| Tails (%) | 2.5 | 0.05 |
| Error against $`L`$ (cm/dB) | 0.66 | 0.58 [0.43, 0.71] |

![DW3000 static data: error CDF, noise, error against L, packet reception](images/dw3000_static.png)

*Figure 7: DW3000 static data, lab and corridor. The persistent error per position and the power bias match; the corridor carries the signal farther than free space, so reception stays at 20-70 % out to 60 m.*

- **Reproduced:** the error per position (from the multipath error: without it, 2.0 and 4.3 cm), the power bias, reception up to about 24 dB (16 m).
- **Limits:** the noise core is too wide (2.9 against 2.1 cm); the real tails (2.5 %) aren't produced; the total error is off by more than its range (W1 13.1 cm), and is closer without the power bias, a sign the offsets aren't centred right. The corridor guides the signal ($`n \approx`$ 1.5), so reception is over-predicted at 24-33 dB and under-predicted beyond: the preset describes free space.

### DWS1000 TWR preset (`dws1000_twr`)

**Data:** the DW1000 half of the same campaign [9]: Qorvo DWS1000 shields (DW1000, channel 5, same settings), same lab, corridor and points, with clean DS-TWR timestamps. Every range reads about +81 cm long (antenna delays at their defaults), and one of the four anchors is three times noisier than the others; the noise is fitted on the other three. **Covers** static LOS, out to 60 m. **Not covered:** motion, obstacles (*Assumption:* as `lps_tdoa` at 6.5 GHz). Scripts: [`tools/calibration/dws1000/`](../tools/calibration/dws1000/).

| Parameter | Value | From |
| --- | --- | --- |
| `carrier_frequency_ghz`, `path_loss_exponent` | 6.5, 2.0 | Channel 5; received power falls with $`\gamma`$ = 1.9 |
| `receiver_noise_stddev_cm`, `multipath_stddev_cm`, `multipath_length_m` | 1.99, 9.49, 0.65 | Noise within a link (three anchors); error per position; *Assumption:* the length, as `lps_twr`'s |
| `max_link_loss_db`, `dropout_center_loss_db`, `dropout_width_db`, `min_dropout_probability` | 30.5, 25.2, 2.14, 0 | Success rate against $`L`$; the lab lost none of 3680 exchanges |
| `power_bias_cm_per_db`, `power_bias_ref_loss_db` | 0, 6.0 | No slope within anchors (-0.15 lab, +0.02 corridor) |
| `bias_min_cm`, `bias_max_cm` | -18.9, 18.9 | Anchor offsets at 2 m, sd 10.9 cm; mean +81 cm removed |

Same geometry replayed, 20 replicates, each anchor keeping one offset:

| Metric | Real | Simulated |
| --- | ---: | ---: |
| Total error W1 (cm) | | 5.22 [2.78, 12.6] |
| Noise W1 (cm), all anchors / without the noisy one | | 1.37 / 0.75 |
| 95th percentile of \|error\| (cm) | 37.8 | 28.7 [21.5, 31.1] |
| Noise robust sd (cm), without the noisy anchor | 1.94 | 1.94 [1.89, 1.97] |
| Spread between positions (cm), lab / corridor | 8.8 / 10.9 | 9.3 / 8.9 |
| Tails (%) | 3.6 | 0 |
| Error against $`L`$ (cm/dB) | 0.04 | -0.03 [-0.14, 0.09] |

![DWS1000 static data: error CDF, noise, error against L, packet reception](images/dws1000_static.png)

*Figure 8: DWS1000 static data, lab and corridor. The noise of a typical unit and the error per position match; links start failing in the corridor beyond 20 dB (10 m), a little earlier in reality than in the simulation.*

- **Reproduced:** the noise of a typical unit, the error per position (0.2-0.3 cm without the multipath error), the absence of a power bias (unlike the DWM3000EVB and Loco on the same kind of data: the bias belongs to the system, not the chip), reception in the lab and its drop in the corridor.
- **Limits:**
  - The real tails (3.6 % beyond 5 sd) aren't produced.
  - The real noise grows mildly with distance (robust sd 1.6 cm below 3 dB, 2.3-2.6 cm beyond 12 dB); the preset keeps it flat.
  - Reception falls later than in reality (at 21-27 dB, 69 and 39 % simulated against 51 and 20 % real).
  - A short-range bias isn't modelled: face to face, -8.8 cm at 0.5 m to +6.5 cm at 1.5-2 m.

### DWM1001-DEV TWR preset (`dwm1001dev_twr`)

**Data:** Morón et al. [10], Qorvo DWM1001-DEV boards (DW1000, channel 5, SS-TWR with drift correction, the same fixed antenna delays on every unit), ranges only (no timestamps or received power), OptiTrack ground truth. Case I: one pair, static, 1-50 m; Case III: eight static Turtlebots ranging all with all, 1-8 m; Cases II and IV (moving) inform the noise and outliers. **Covers** static and slow ground motion in LOS. **Not covered:** flight, obstacles (*Assumption:* as `lps_tdoa` at 6.5 GHz), reception beyond 10 m (*Assumption:* `dws1000_twr`'s curve, moved to blackout at 50 m). Scripts: [`tools/calibration/dwm1001dev/`](../tools/calibration/dwm1001dev/).

| Parameter | Value | From |
| --- | --- | --- |
| `carrier_frequency_ghz`, `path_loss_exponent` | 6.5, 2.0 | Channel 5 (firmware); *Assumption:* free space, no received power in the data |
| `receiver_noise_stddev_cm` | 2.6 | Flat from 1 to 50 m, static and moving |
| `min_dropout_probability`, `max_link_loss_db` | 0.02, 35 | 1-3.5 % of rounds missed up to 10 m; ranges still arrive at 50 m |
| `power_bias_cm_per_db`, `power_bias_ref_loss_db` | 1.0, 6.0 | Case I +1.03, Case III +0.94 |
| `bias_min_cm`, `bias_max_cm` | -13.9, 13.9 | Pair offsets, sd 8.0 cm; mean +29 cm removed |
| `undetected_path_probability` | 0 | About 2 % of ranges read long, as often standing still, only with something moving nearby: not tied to the tag's motion |

Cases I and III replayed, 20 replicates, rounded to the data's resolution:

| Metric | Real | Simulated |
| --- | ---: | ---: |
| Total error W1 (cm) | | 2.24 [1.33, 3.15] |
| Noise W1 (cm) | | 0.58 [0.57, 0.60] |
| 95th percentile of \|error\| (cm) | 30.5 | 25.8 [23.1, 28.9] |
| Noise robust sd (cm) | 2.79 | 2.63 [2.58, 2.67] |
| Short-term noise (cm) | 2.55 | 2.67 [2.61, 2.71] |
| Spread between positions (cm), Case I / III | 10.4 / 8.4 | 12.9 / 9.0 |
| Tails (%) | 1.0 | 0 |
| Error against $`L`$ (cm/dB), Case I / III | 0.72 / 1.10 | 1.11 / 1.06 |

![DWM1001-DEV static data: error CDF, noise, error against L](images/dwm1001dev_static.png)

*Figure 9: DWM1001-DEV static data (Cases I and III). Noise and offsets match; the power bias follows the real one up to 16 m and then grows faster than it.*

- **Reproduced:** the noise, the offsets' spread, the power bias across eight radios (Case III), reception where measured (97-98 % up to 8 m).
- **Limits:** the real tails (1 %) aren't produced; beyond 16 m the real power bias grows more slowly than the line (Case I: 9 cm below it on average), perhaps saturating as APS011's curve does [6]; orientation isn't modelled (tilting a board 90 degrees adds 20-24 cm).

### DWM1000 TWR preset (`dwm1000_twr`)

**Data:** MILUV [11], custom DWM1000 boards (channel not stated), DS-TWR, on three quadcopters with two tags each (on opposite legs, 0.22 m from the centre), 6 anchors, Vicon ground truth, 26 flights, links of 1-9 m; raw ranges. **Covers** flight in LOS, including the drone's own body on the line. **Not covered:** obstacles, long range, dropout (*Assumption:* as `lps_tdoa`). Everything is fitted on these flights. Scripts: [`tools/calibration/miluv/`](../tools/calibration/miluv/).

| Parameter | Value | From |
| --- | --- | --- |
| `receiver_noise_stddev_cm`, `multipath_stddev_cm`, `multipath_length_m` | 2.00, 6.71, 0.65 | A still tag's noise; clear links (drone behind the tag; 7.0 cm in total); length as `lps_twr`'s |
| `undetected_path_probability`, `undetected_path_mean_cm` | 0.2, 20 | As `lps_twr`'s; checked on the clear links' tails |
| `shadowing_probability_per_db`, `shadowing_mean_cm` | 0.045, 40 | Flying links whose line crosses the drone's body; *Assumption:* the body is the x500's `base_link` box, as MILUV's airframe isn't documented |
| `power_bias_cm_per_db` | 0 | No slope within pairs on the clear links (+0.01 cm/dB) |
| `bias_min_cm`, `bias_max_cm` | -7.8, 7.8 | Radio offsets, sd 4.5 cm per pair; mean removed |
| `update_rate_hz` | 5.8 | Ranges per second per pair with one drone |

Each tag replayed along its Vicon path and attitude, riding on the body box, 20 replicates:

| Metric | Real, clear links | Simulated, clear links | Real, all | Simulated, all |
| --- | ---: | ---: | ---: | ---: |
| Total error W1 (cm) | | 3.25 [1.84, 5.63] | | 4.67 [3.76, 5.77] |
| Noise W1 (cm) | | 0.83 [0.73, 0.99] | | 4.58 [3.80, 5.19] |
| 95th percentile of \|error\| (cm) | 29.8 | 33.5 [26.1, 40.0] | 74.6 | 58.6 [54.3, 63.4] |
| Noise robust sd (cm) | 4.60 | 4.75 [4.45, 5.07] | 10.7 | 7.53 [7.13, 8.13] |
| Short-term noise (cm) | 4.60 | 5.22 [4.93, 5.59] | 6.74 | 5.82 [5.50, 6.19] |
| Correlation at 0.1 / 0.3 / 1 m | 0.43 / 0.31 / 0.12 | 0.57 / 0.39 / 0.08 | 0.42 / 0.30 / 0.15 | 0.64 / 0.44 / 0.14 |
| Tails (%) | 4.2 | 4.7 [3.8, 5.8] | 6.9 | 3.1 [2.8, 3.5] |
| Gross errors, 1 m or more (%) | 0.16 | 0.04 | 1.22 | 0.50 |

Share of flying ranges more than 30 cm long, lines crossing the drone's body (where shadowing applies):

| Distance | 1-2 m | 2-3 m | 3-4 m | 4-5 m | 5-6 m | 6-9 m |
| --- | ---: | ---: | ---: | ---: | ---: | ---: |
| Real (%) | 6.6 | 15.5 | 31.2 | 41.5 | 42.0 | 42.9 |
| Simulated (%) | 14.7 | 22.7 | 28.3 | 38.4 | 41.8 | 47.2 |

![DWM1000 TWR flights: error CDF, noise, error against L](images/dwm1000_twr_flights.png)

*Figure 10: MILUV's flights, all links. The clear links match; with the drone on the line the real error has a long tail of late readings, which shadowing reproduces only where the line crosses the body box.*

- **Reproduced:** the clear links (noise, tails), and the growth of shadowing with distance on lines through the body, within the replicates' range in every distance bin.
- **Limits:**
  - The real effect is wider than the body: drone-side lines that miss the box read long 26 % of the time, against 4.6 % simulated, and steep lines through it are over-predicted. So all links together are too narrow (robust sd 7.5 against 10.7 cm, tails 3.1 against 6.9 %).
  - In flight the correlation starts too high (see [Multipath error](measurement_model.md#direct-path-detected-multipath-error)).
  - Drone-to-drone links weren't checked.
- **Out of sample:** `lps_twr` run on these flights gives noise W1 8.2 cm on all links (this preset 4.6), and no late readings (tails 0.5 %).

## Known limits

What the simulator gets wrong or leaves out, from [Calibration](#calibration). Test estimators with more noise and outliers than the simulation produces, and recalibrate at the target site: a short LOS distance test for the offsets and the power bias, and a short flight for the noise.

**Approximate:**
- **Noise level and outlier rate belong to the installation.** One preset fits one pool: UTIL's anchor layouts range from 0.1 to 5.5 % tails in the same room, and Pfeiffer et al.'s TDoA arena is three times noisier than UTIL's with the same hardware.
- **The multipath error is a statistical room**, not the dataset's map: each seed is a new room. In flight its correlation starts too high and the spread between positions overshoots (UTIL, MILUV).
- **Obstacles:** the right links and signs, but wood as a solid box is off both ways, the real power bias vanishes behind obstacles in flight, and metal's 1-3 m gross errors are under-produced. The plastic, cardboard, foam and metal detour values are assumptions, tested only on UTIL's objects.
- **Shadowing** applies only where the line crosses a vehicle's body box or metal. On MILUV the real effect is wider (drone-side lines that miss the body read long too), so about half of it is reproduced.
- **Tails in static data** (1-3.6 % beyond 5 sd on Santamaria-Pedrón et al.'s and TIERS's data) aren't produced, nor are short outliers (a first path detected early).
- **Each run draws new offsets and a new room**, which can move results by about 4 cm: average over seeds, or set measured offsets with `bias_cm` in the layout.

**Not modelled:**
- Reflections off specific walls and diffraction around edges: each link is one straight ray through the materials on it. Planes, heightmaps, polylines, cones and open meshes use a bounding box, which over-estimates the blocked length.
- Per-anchor noise levels and direction-dependent anchor bias.
- Antenna orientation (tilting a DWM1001-DEV board 90 degrees adds 20-24 cm) and the DW1000's short-range bias.
- Corrupted values metres off, from hardware, firmware or logging.
- TDOA clock synchronisation and the anchor-to-anchor links.

**Scope of the data:**
- Each preset is one system in one environment. Links span 0.5-10 m, except Santamaria-Pedrón et al.'s corridor (60 m) and TIERS's Case I (50 m); beyond the data, the noise stays flat and dropout follows the preset's curve (Eliko's from its documentation).
- `lps_twr` and `lps_tdoa` describe flight: on the ground, Loco's TWR noise is about 3 cm.
- `dwm3000evb_twr` is preliminary.

## Reproducing the results

Each preset has a folder of numbered scripts under [`tools/calibration/`](../tools/calibration/), with a README listing the scripts and decisions; the datasets aren't in the repository (each README says where to get them). The replays share [`tools/calibration/plugin_replay/`](../tools/calibration/plugin_replay/): the harness, which runs the plugin's real `Configure` and `PreUpdate` outside Gazebo's loop (usage in its [README](../tools/calibration/plugin_replay/README.md)), `replay.py` and `compare.py`. [`tools/calibration/ablation/`](../tools/calibration/ablation/) runs every comparison in one go, and each with one model term switched off.

## References

1. W. Zhao, A. Goudar, X. Qiao, A. P. Schoellig, "UTIL: An Ultra-Wideband Time-Difference-of-Arrival Indoor Localization Dataset", *IJRR*, 2024. Data: https://github.com/utiasDSL/util-uwb-dataset
2. S. Pfeiffer, C. de Wagter, G. C. H. E. de Croon, "A Computationally Efficient Moving Horizon Estimator for Ultra-Wideband Localization on Small Quadrotors", *IEEE RA-L*, 2021. Data: https://doi.org/10.4121/14827680
3. Eliko, *UWB RTLS: Ultra-Wideband Real-Time Location System* (tag update rate). https://eliko.tech/uwb-rtls-ultra-wideband-real-time-location-system/
4. Bitcraze discussion #1076 (TDoA2 update rate with 8 anchors, user report). https://github.com/orgs/bitcraze/discussions/1076
5. ITU-R Recommendation P.2040-3, *Effects of building materials and structures on radiowave propagation above about 100 MHz*.
6. Decawave, *APS011 Application Note: Sources of Error in DW1000 Based Two-Way Ranging (TWR) Schemes*, v1.0, 2014.
7. A. Martínez-Silva, D. Alejo, L. Merino, F. Caballero, "UWBPX4Sim: Ultra-Wideband simulator for multi-robot applications", Robot Meets Ranging workshop, ICRA 2026.
8. A. Martínez-Silva, D. Alejo, L. Merino, F. Caballero, "Radio-based Multi-Robot Odometry and Relative Localization", *IEEE ICRA*, 2026, pp. 17557–17564. https://doi.org/10.1109/ICRA57385.2026.11696767. Data: https://dataverse.harvard.edu/dataset.xhtml?persistentId=doi:10.7910/DVN/KNKWMJ
9. J. C. Santamaria-Pedrón, R. Berkvens, C. Reaño, J. J. Pérez-Solano, J. Torres-Sospedra, "Performance Evaluation of UWB in Indoor Environments: CIR and Coverage Analysis", *IEEE SENSORS*, 2026 (to appear). Data: https://doi.org/10.5281/zenodo.21099647
10. P. Torrico Morón, S. Salimpour, L. Fu, X. Yu, J. Peña Queralta, T. Westerlund, "Benchmarking UWB-Based Infrastructure-Free Positioning and Multi-Robot Relative Localization: Dataset and Characterization", *IEEE Sensors Applications Symposium (SAS)*, 2023. https://ieeexplore.ieee.org/document/10254018/. Data: https://github.com/TIERS/uwb-relative-localization-dataset
11. M. A. Shalaby, S. S. Ahmed, N. Dahdah, C. C. Cossette, J. Le Ny, J. R. Forbes, "MILUV: A Multi-UAV Indoor Localization dataset with UWB and Vision", *IJRR*, vol. 45, no. 11, 2026. https://doi.org/10.1177/02783649251405898. Website: https://www.decar.ca/miluv/. Data: https://doi.org/10.25452/figshare.plus.28386041.v1
12. D. Dardari, A. Conti, U. Ferner, A. Giorgetti, M. Z. Win, "Ranging With Ultrawide Bandwidth Signals in Multipath Environments", *Proc. IEEE*, vol. 97, no. 2, pp. 404-426, 2009. https://doi.org/10.1109/JPROC.2008.2008846
13. B. Alavi, K. Pahlavan, "Modeling of the TOA-based distance measurement error using UWB indoor radio measurements", *IEEE Commun. Lett.*, vol. 10, no. 4, 2006. https://doi.org/10.1109/LCOMM.2006.1613745
14. M. Gudmundson, "Correlation model for shadow fading in mobile radio systems", *Electron. Lett.*, vol. 27, no. 23, pp. 2145-2146, 1991.
15. A. F. Molisch et al., "A Comprehensive Standardized Model for Ultrawideband Propagation Channels", *IEEE Trans. Antennas Propag.*, vol. 54, no. 11, pp. 3151-3166, 2006.
16. M. Zuniga, B. Krishnamachari, "Analyzing the transitional region in low power wireless links", *IEEE SECON*, pp. 517-526, 2004.
