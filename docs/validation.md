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
- [Sim-to-real gap](#sim-to-real-gap)
- [Reproducing the results](#reproducing-the-results)
  - [The replay harness](#the-replay-harness)
  - [All comparisons at once](#all-comparisons-at-once)
- [References](#references)

## Method

How every calibrated preset is checked against the real data it describes: what is validated, how the data is prepared, which metrics are computed, and how they're reported. The same protocol applies to every preset and every experiment; the only additions are a set of NLOS metrics and a wider gross-outlier threshold, used where an experiment has obstacles.

Status: **draft for agreement**. Presets currently use parts of it (see [Current state](#current-state)); once agreed, every preset's comparison is regenerated with it.

### Two levels of validation

**Model level: replay.** The dataset's geometry is replayed through the plugin's own code ([`tools/calibration/plugin_replay/`](../tools/calibration/plugin_replay/)): the harness compiles in `UWBGazeboSystem.cpp`, builds the entities Gazebo would (world, models, transceiver links), and calls the real `Configure` and `PreUpdate` with the preset, at the preset's rate, with the transceivers exactly where the data had them. This isolates the measurement model: given the true geometry, does the plugin reproduce the real error statistics? Every preset is validated this way on every experiment of its dataset.

**End to end: demos.** A replay is what a user gets only where nothing it leaves out applies:

| | Replay | User's simulation |
| --- | --- | --- |
| Entities | Built by the harness | Created by Gazebo from the generated SDF |
| Bodies | None, or a box per tag where the dataset has a carrier (`carrier`) | The robots' `base_link` collisions ([late lock](measurement_model.md#late-lock)) |
| Obstacles | The world file's (or the dataset's surveyed obstacles, as boxes) | The world's geometry |
| Positions | Exactly the dataset's | From physics and controllers: hover jitter, tracking error, settling |
| Timing | Exactly the preset's rate | Every physics step, throttled by the plugin |

So each dataset also gets a **demo**: a layout and world reproducing at least one of its experiments, run in the full simulator (PX4 SITL, Gazebo, ROS 2) as a user would, and shipped in [`config/`](../config/) for users. Each demo serves two comparisons, reported separately:

1. **Equivalence: demo against replay, same geometry.** The poses the demo actually recorded are replayed through the harness. Matching within Monte-Carlo uncertainty shows the replay is a valid stand-in for the full simulator.
2. **Realism: demo against the real data.** The whole chain, including controllers and physics.

### Data preparation

The unit of comparison is the **link**: one tag-anchor pair at a known geometry, with its range errors in time order, their times and, where the data allows, its attempts and successes. In a static experiment a link is one position. In an experiment that moves there is no fixed geometry, so each tag-anchor pair's run is split into **segments of 0.5 m of true distance**, each a link; the short-term noise and the spatial correlation use the whole run instead (see [Metrics](#metrics)).

1. **Ground truth**: the dataset's (motion capture or survey). Nominal distances only where nothing better exists, stated as such.
2. **Corrupted exchanges**: excluded by a rule stated per dataset (e.g. the DW3000's exchanges reading over 50 cm short), and counted.
3. **Mean offset**: presets centre pair offsets on zero (a calibrated system), so the real data's documented uncalibrated mean is removed from its errors before comparing.
4. **Resolution**: where the data's ranges are quantised (e.g. 18.76 mm, 1 cm), the dataset declares that resolution, and the simulated ranges are rounded to it, for the comparison only. Unquantised data (ranges computed from raw timestamps) declares none.
5. **Gross outliers** ([Metrics](#metrics), #8) are excluded from the distribution metrics and reported on their own.
6. **Weighting**: every link counts equally (each range weighted by 1 / its link's number of ranges), so links with more ranges don't dominate.
7. **Simulated replicates**: 20, each with its own seed and offsets (as many as the data has radios, kept fixed across a campaign's positions when the same radios serve them all).
8. **Times**: every range carries a time, real (the data's timestamps) and simulated (the update's simulation time). Where the data has none, it is reconstructed and stated (TIERS Case I: row order at the nominal 45 Hz). Where the data ranged slowly, short time scales can't be measured (Santamaria-Pedrón et al.: one range per anchor about every 6 s, because the CIR was logged).

### Metrics

Each metric names the model term it tests. Noise means each link's error with its median removed; the total error has the real data's mean offset removed. Gross outliers (#8) are excluded from #1-#7 and #9.

| # | Metric | Definition | Tests | Applies to |
| --- | --- | --- | --- | --- |
| 1 | Noise W1 | Wasserstein-1 distance between real and simulated noise, cm (headline) | Noise level and shape | All |
| 2 | Total W1 | Wasserstein-1 distance between real and simulated total errors, cm (headline) | Noise and offsets | All |
| 3 | KS D | Kolmogorov-Smirnov statistic, noise and total (the D value, not a p-value) | Shape, scale-free | All |
| 4 | p95 | 95th percentile of the absolute total error, cm | Tails | All |
| 5 | Robust sd | 1.4826 x median absolute deviation of the noise | $`\sigma`$ | All |
| 6 | Short-term noise | Robust sd of consecutive differences / $`\sqrt{2}`$ | White share of the noise | All |
| 7 | Tail share | Share beyond 5 x the real robust sd (same threshold for both) | Outliers | All |
| 8 | Gross share | Share 1 m or more from the link's median (also 3 m or more); with obstacles only 3 m or more is excluded, since 1-3 m errors are real NLOS errors | Failures (not modelled) | All |
| 9 | Error asymmetry | Quantile skew of the noise, $`(p_{95} + p_5 - 2p_{50})/(p_{95} - p_5)`$: positive when long errors outweigh short ones, as a late first path makes them [12, 13] | Outliers, late lock | All |
| 10 | Spatial correlation | Correlation of a link's error between ranges 0.1, 0.3 and 1 m apart (±25 %) along the path travelled relative to the anchor (integrated speed; not across gaps over 2 s), and the correlation length (where it falls below 1/e) [14] | Noise field | Moving |
| 11 | Spread between positions | Robust sd of link medians within anchor: the error field sampled at fixed points | Noise field, pair offsets | Static |
| 12 | Tail share, moving against still | #7 with either end moving, and with both still | Outlier zones, late lock's motion test | Moving |
| 13 | Error against L | Slope of link median error against $`L = 20\log_{10} d`$ within anchor, cm/dB [6, 15] | Received-power bias | All |
| 14 | Spread against L | Robust sd per bin of $`L`$ [6] | Flat noise in LOS | Wide range of $`L`$ |
| 15 | Reception against L | Packet reception ratio per bin of link loss (path and obstacles), from attempts in the data's counters or schedule [16] | Dropout curve | Attempts known |
| 16 | NLOS shift | Per material, median shift and change of robust sd against the same geometry in LOS, and #15 behind it | Materials, metal, hard NLOS | Obstacles |

On quantised data (a declared resolution), #5, #6, #9 and #14 are computed after dithering: uniform noise of ±half a step added to every range, real and simulated alike, with a fixed seed. In experiments that move, links are 0.5 m segments of true distance (see [Data preparation](#data-preparation)); #6 and #10 use each pair's whole run.

### Uncertainty and references

- **Monte Carlo**: every simulated metric is reported as the median and the 5-95 % range over the 20 replicates.
- **Real-against-real reference**: each metric also computed between two real subsets that should agree (repeated runs, repeated settings, two flights of one trajectory), wherever the data allows; it's the floor a simulation can't be expected to beat. Where the two subsets come from different radios (same setup, different offsets), the reference is given for the noise metrics only. Per dataset: Santamaria-Pedrón et al., anchor 0 face to face at 2 m against anchors 1-3 at 2 m (noise only); Morón et al., Case I's 0-degree pose, recorded once per rotation plane: yaw against pitch and roll; Pfeiffer et al., the two flights of each trajectory: the fitting flights against the held-out ones.
- **In-sample or held-out**: every result says whether the data was used to fit the preset. Held-out checks wherever the data splits naturally (e.g. fit on the lab, test on the corridor; fit on TIERS Cases I and III, test on II and IV; Pfeiffer's and UTIL's held-out flights).

### Reporting

Per preset and experiment: one figure with four panels (error CDF, noise histogram, error against L, PRR), and one table with every metric of the blocks that apply (real, simulated median and range, real-against-real reference). The same code produces them for every preset ([`plugin_replay/compare.py`](../tools/calibration/plugin_replay/compare.py)); a dataset only supplies a loader that turns its data into links.

### Demos

At least one experiment per dataset, run end to end and shipped for users:

| Dataset | Preset | Demo | Notes |
| --- | --- | --- | --- |
| Eliko | `eliko_twr` | `demo_los` (exists) | UGV with anchors, UAV with tags |
| UTIL | `lps_tdoa` | `demo_util_nlos` (exists) | NLOS flight |
| Pfeiffer et al. | `lps_twr` | `demo_lps_twr` (exists) | Recorded flight |
| Santamaria-Pedrón et al. | `dws1000_twr`, `dwm3000evb_twr` | Lab survey (to make) | Static anchors; the tag at 1.5 m needs a carrier: a UGV mast or a hovering UAV |
| Morón et al. (TIERS) | `dwm1001dev_twr` | Case II (to make) | Static anchors, two tags on a UAV following the recorded path at 1.0 m |
| MILUV | `dwm1000_twr` | (to choose) | Drones with tags on their legs |

### Current state

- `dws1000_twr`, `dwm3000evb_twr` and `dwm1001dev_twr` follow this protocol (`plugin_replay/compare.py` and `protocol.py`), with real-against-real references (`dws1000_twr` and `dwm3000evb_twr`: noise only); `lps_twr` too, on its held-out flights. Still missing: held-out checks for the static presets, and the end-to-end demos.
- `lps_tdoa` follows it on UTIL's static tests and flights (`tools/calibration/lps_tdoa/`); its second installation (Pfeiffer et al.'s TDoA flights, Figure 7) still comes from the earlier evaluation.
- `eliko_twr` follows it on the Eliko run (`tools/calibration/eliko/`), without a real-against-real reference for the pooled data; its ground truth is LiDAR localisation, so the run's first part (UAV on the ground) is the main target.
- Demos: three exist; the Valencia and TIERS ones are to make; no equivalence test has been run yet.


## Calibration

Each preset is evaluated with the protocol in [Method](#method): its tables give the real value, the simulated median and 5-95 % range over 20 replicates, and a real-against-real reference where the data has one. Results from the earlier evaluation, where some remain, are marked as such.

In every preset's table, values marked *Assumption* aren't measured on that system's data: they're borrowed from another preset or a datasheet, or are defaults, and the Origin column says which. The preset files mark the same values `ASSUMPTION`.

### Eliko TWR preset (`eliko_twr`)

Calibrated from the Eliko dataset [8]: two anchors on a UGV ranging to two tags on a DJI Matrice M210, in LOS, with the robots less than 10 m apart. Its range errors, as characterised in [7] (Table I):

| Anchor / tag | Mean error (cm) | $`\sigma`$ (cm) | RMSE (cm) |
| --- | ---: | ---: | ---: |
| 1 / 1 | 8.69 | 12.55 | 15.08 |
| 1 / 2 | -9.51 | 11.63 | 14.94 |
| 2 / 1 | -0.04 | 9.00 | 8.84 |
| 2 / 2 | -6.83 | 10.93 | 12.78 |

The spread is just under 12 cm while moving and the mean error averages -1.9 cm, so the preset uses $`\sigma`$ = 12 cm and no mean bias. Beyond the data's 10 m, the noise stays at 12 cm, as every system's static noise does out to 63 m, and dropout follows Eliko's documentation as used in [7] (*Assumption*): from 2 % at 10 m to 90 % at 70 m, and no measurement beyond 75 m ([Figure 1](measurement_model.md#noise-standard-deviation-and-dropout-probability)). The dataset has no NLOS data, so obstacles use `lps_tdoa`'s material values (*Assumption*): treat Eliko NLOS results as uncalibrated.

#### Replay of the full run

The dataset's run `experiment1_gt_v2` [8] has all four anchors on the UGV and both tags on the UAV, for about 3 min: the UAV on the ground while the UGV drives (0-55 s), then flying up to 5 m. It was replayed through the plugin and compared with the protocol in [Method](#method); the scripts are in [`tools/calibration/eliko/`](../tools/calibration/eliko/). Two limits of the data shape the comparison:

- **Ground truth.** Both robots are located by LiDAR localisation (DLL), not motion capture. In flight, all eight pairs drift together by up to ±20 cm (medians over 5 s): an error in the robots' relative position, which moves every pair alike since the anchors are close together for the range. The main target is therefore the first part, with the UAV still. The flight is shown as is and with that shared error removed (the median over all pairs within ±2.5 s, from real and simulated ranges alike).
- **Driver gaps.** No ranges between 55 and 95 s, and only four of the eight pairs between 125 and 165 s. They aren't the radio's dropouts, so packet reception isn't compared, and simulated ranges are sampled at the real ranges' times.

| Parameter | Value | Origin |
| --- | --- | --- |
| `apply_pair_bias`, `bias_min_cm`, `bias_max_cm` | true, -21, 21 | The eight pair medians spread by sd 12.2 cm and split into one offset per anchor (-15 to -9 cm) and one per tag (±11 cm), with 2.4 cm left over: the radios' offsets, not the ground truth's, whose error is shared by every pair. A uniform range of that sd, centred on zero |
| `update_rate_hz` | 10 | Eliko's documentation [3]; this run reports 2-3.5 Hz per pair (4 anchors, 2 tags) |
| `min_noise_stddev_cm` | 12 | [7], unchanged |
| Noise field, outliers, late lock | off | No evidence on this data (below) |

Results (real; simulated median and 5-95 % range over 20 replicates; real against real, each link's first half in time against its second, in brackets):

| Metric | Ground: real | Ground: simulated | Flight, shared error removed: real | Flight, shared error removed: simulated |
| --- | ---: | ---: | ---: | ---: |
| Total W1 (cm) | (2.82) | 7.29 [3.47, 10.54] | (3.21) | 6.00 [3.17, 10.22] |
| Noise W1 (cm) | (2.29) | 1.46 [1.14, 1.94] | (2.68) | 1.13 [0.96, 1.33] |
| Noise KS | (0.095) | 0.070 [0.053, 0.093] | (0.083) | 0.032 [0.022, 0.039] |
| p95 \|e\| (cm) | 44.0 | 33.3 | 43.8 | 32.7 |
| Noise robust sd (cm) | 5.75 | 8.18 | 8.36 | 9.06 |
| Short-term noise (cm) | 8.32 | 11.66 | 8.59 | 11.93 |
| Autocorrelation at 0.3 s / 1 s | 0.20 / 0.20 | 0.0 / 0.0 | 0.54 / 0.22 | 0.0 / 0.0 |
| Tails | 3.9 % | 1.6 % | 1.0 % | 0.05 % |
| Spread between positions (cm) | 11.1 | 8.3 | 16.8 | 7.6 |
| Error against L (cm/dB) | +1.63 | -0.05 | -1.71 | +0.09 |

- The noise distribution matches within the real data's own variation (noise W1 below the real-against-real value) in both parts; the total error, which adds the pair offsets, is wider in the real data (p95 44 against 33 cm).
- The real errors are correlated in time and the simulated ones aren't. A noise field reproduces it (share 0.75, length 0.65 m: autocorrelation 0.50-0.55 at 0.3 s, short-term noise 7.7-7.9 cm), but every setting tried (share 0.5-0.9, length 0.3-1.5 m) loses noise W1, and the correlation is clear only in flight, where the ground truth's own error is slow too. Not adopted: the data can't separate the radio's correlation from the ground truth's.
- No received-power bias: the slope within anchor changes sign between ground and flight (+1.6 against -3.0 cm/dB with the shared error kept).
- No late lock: links with the UAV's centre in front of the tag read long less often (3.0 %) than with it behind (7.8 %). The tags hang under the M210 and the lines to the anchors mostly point down, away from the body.

### Loco Positioning TDOA preset (`lps_tdoa`)

Calibrated on the [UTIL](https://utiasdsl.github.io/util-uwb-dataset/) dataset [1] (Bitcraze Loco Positioning, DW1000, channel 2): its static identification recordings, and its TDoA2 flights of a Crazyflie. Both were replayed through the plugin and compared with the protocol in [Method](#method); the scripts are in [`tools/calibration/lps_tdoa/`](../tools/calibration/lps_tdoa/).

| Parameter | Value | Origin |
| --- | --- | --- |
| `min_noise_stddev_cm` | 5.5 | Field and white parts together: the white part, $`5.5\sqrt{0.34}`$ = 3.2 cm per leg, is the static noise; the total is the flights' noise |
| `noise_field_share`, `noise_field_length_m` | 0.66, 0.65 | Share: fitted on the flights, close to the measured slow share (0.5-0.66); length: as `lps_twr` (Pfeiffer's and TIERS's flights) |
| `power_bias_cm_per_db` | 0.98 | Fitted on the LOS distance test |
| `bias_min_cm`, `bias_max_cm` | -3.6, 3.6 | Scatter of the distance test's offsets |
| `tdoa_pairing` | `consecutive` | UTIL's flights use TDoA2, which pairs the anchors in a ring (see [TDOA measurement](measurement_model.md#tdoa-measurement)) |
| `material_metal_detour_loss_db` | 30 | With the hard-NLOS noise, reproduces the static metal shift; *Assumption:* not from a standard, tested only on UTIL's objects |
| `hard_nlos_loss_db`, `nlos_noise_doubling_db` | 4, 29 | Fitted on the static obstacle tests, to the six objects' shifts and spread changes |
| Plastic, cardboard and foam properties | built in | *Assumption:* not from a standard, tested only on UTIL's objects |
| Link budget and long-range shape | as `eliko_twr` | *Assumption:* UTIL's data covers 0.5-6.5 m only |
| `outlier_probability`, `outlier_mean_cm` | 0.05, 25 | Fitted on the flights; zones fixed in space (rechecked with the noise field: unchanged) |
| `late_lock_probability_per_db`, `late_lock_mean_cm` | 0.035, 100 | Fitted on the metal flights (trials 3 and 4) by noise W1, from 0.02-0.05 per dB and 100-170 cm; the leg behind metal reads long by 1.5-2.1 m on about 25 % of its samples in flight, none in the static tests |

The preset was fitted with earlier scripts that weren't kept; which flights were held out then isn't recorded, so the LOS results below count as in-sample. In short:

- **Static LOS (in-sample):** the noise matches (robust sd 4.53 cm, real and simulated), and so does the spread between positions (5.1 against 5.7 cm). The error distribution is reproduced within the replicates' wide range (W1 3.24 cm), which comes from each simulated room giving the tests their own errors.
- **LOS flights (in-sample):** the noise matches pooled over the constellations (7.06 cm simulated against 7.10 cm), grows with speed as the real one does, and the received-power bias matches. The quiet constellations 1 and 2 come out too noisy, since one preset can't fit both kinds of installation. The real errors stay correlated for 0.2-0.4 s; the simulated ones are correlated too, but more strongly at 0.1 s.
- **NLOS:** the plugin blocks the same anchor pairs as reality, with the right signs. Wooden and hollow objects are over-predicted, metal's shift is too large in flight, and metal's intermittent errors of 1-3 m aren't modelled.

#### Static data

**Data.** 61 tests of one minute each: two anchors and a tag, in TDOA3 mode, with the tag's position surveyed. 25 are in LOS (the distance test, 1-6.5 m; the angle test; the LOS reference), and 36 have an obstacle on the anchor 1-tag line, in six placements for each of six objects. The TDOA is the tag's distance to anchor 2 minus its distance to anchor 1, so a blocked anchor 1 leg that reads long gives a negative error.

- **No timestamps.** Each test's values are spread evenly over its minute (32-45 values per second), so times are reconstructed from row order.
- **Quantised** to one DW1000 tick (4.692 mm), which is the declared resolution.
- **Mean offset:** the real LOS tests' mean median minus the simulated one, +3.75 cm (+2.01 real, -1.74 simulated), is removed from the real errors.
- **Links:** each test is one link. The real-against-real reference is each test's first half minute against its second half: the same radios and geometry, so it bounds both the total and the noise metrics.
- **Replay:** every test, 20 replicates, with each anchor keeping one offset across all tests of a replicate. Each replicate is one room: its [noise field](measurement_model.md#noise-field) is shared by all tests (`noise_field_seed`), since UTIL's tag and anchors stay in place (within 1 mm) across an obstacle's six placements. Each NLOS test gets a world with its obstacle as a box, built from UTIL's obstacle markers.

**LOS** (Figure 2), in-sample:

| Metric | Real | Simulated | Real vs real |
| --- | ---: | ---: | ---: |
| Total error W1 (cm) | | 3.24 [1.07, 10.51] | 0.10 |
| Total error JSD (bits) | | 0.056 [0.011, 0.289] | 0.001 |
| 95th percentile of \|error\| (cm) | 15.0 | 16.0 [12.6, 23.0] | |
| Error against L, within anchor (cm/dB) | +1.07 | +0.99 | |
| Noise W1 (cm) | | 0.28 [0.27, 0.30] | 0.05 |
| Noise robust sd (cm) | 4.53 | 4.53 [4.43, 4.59] | |
| Short-term noise (cm) | 3.01 | 4.55 [4.44, 4.57] | |
| Correlation time | at most 0.1 s | at most 0.1 s | |
| Spread between positions (cm) | 5.7 | 5.1 | |
| Tails beyond 22.6 cm (5 sd) | 0.16 % | 0.01 % | |
| Gross outliers (1 m or more) | 0.01 % | 0 % | |

![UTIL static LOS tests: error CDF, noise, error against L and packet reception ratio](images/lps_tdoa_static.png)

*Figure 2: UTIL's static LOS tests against the plugin. From left: CDF of the TDOA error; noise, each test's median removed; each test's median error against $`L_B - L_A`$, how much weaker anchor B's signal is than anchor A's from distance alone ($`L = 20 \log_{10} d`$), with the pair's mean removed; packet reception ratio, not measured (UTIL doesn't log attempts).*

- **The error distribution is reproduced, within a wide range.** The 95th percentile is 15.0 cm real and 16.0 cm simulated. The replicates' range is wide (W1 1.07-10.5 cm) because a test has only two radios and each replicate is a new room: its two random offsets and its noise field shift every test together. The real data is one room.
- **The received-power bias matches:** +1.07 cm/dB real against +0.99 cm/dB simulated, on the data it was fitted on.
- **The static noise matches:** robust sd 4.53 cm, real and simulated. A still tag sees only the white part of the noise (3.2 cm per leg); the field part stays constant and shows as a persistent error per position.
- **The persistent error per position is reproduced:** test medians spread by 5.7 cm real against 5.1 cm simulated.
- **Consecutive values are correlated.** The real short-term noise is 3.0 cm against a 4.5 cm robust sd, so values about 25 ms apart share part of their error. By 0.1 s the autocorrelation is zero. Within a static test the plugin's noise is independent, so it gets no such difference (4.6 against 4.5 cm).
- **Before the noise field** (`noise_field_share: 0`, 4.0 cm per leg): total W1 1.59 cm, robust sd 5.65 cm and 0.8 cm spread between positions. The total metrics tie within the replicates' range; the noise metrics improve.

**NLOS** (Figures 3 and 4), with the obstacle on the anchor 1-tag line. Only the metal detour and the hard-NLOS noise (`hard_nlos_loss_db`, `nlos_noise_doubling_db`) were fitted on these tests, to the six objects' shifts and spread changes. The NLOS block compares each obstacle's six placements against the LOS reference test (shift of the median of the tests' medians, and change of the noise robust sd). The core metrics, with gross outliers 3 m or more excluded, are on the right:

| Obstacle | Shift, real (cm) | Shift, simulated | Noise sd change, real (cm) | Simulated | Total error W1, simulated (real vs real) |
| --- | ---: | ---: | ---: | ---: | ---: |
| Cardboard | +0.7 | -1.0 [-1.9, +0.1] | -0.2 | 0.0 | 6.74 (0.14) |
| Foam | -0.5 | -0.1 [-1.2, +1.0] | -0.1 | -0.1 | 5.90 (0.15) |
| Plastic | -3.5 | -4.3 [-5.2, -4.0] | +0.2 | +0.1 | 6.39 (0.20) |
| Wooden shelf | -11.2 | -6.5 [-7.4, -6.0] | -0.2 | +0.4 | 7.88 (0.29) |
| Wooden cabinet | -4.5 | -9.9 [-11.2, -8.7] | +1.2 | +0.4 | 7.12 (0.18) |
| Metal | -28.1 | -27.9 [-33.7, -22.0] | +1.9 | +2.3 | 8.51 (0.36) |

![UTIL static NLOS tests: shift of the error by material](images/lps_tdoa_static_shift.png)

*Figure 3: Shift of the TDOA error by material, with the obstacle on the anchor 1-tag line, against the LOS reference test: the median of the six placements' medians, with bars of +-1 noise robust sd. Small dots: each real placement's median. The simulated placements differ by under 1.5 cm, so they aren't drawn.*

![UTIL static NLOS tests: error CDF, noise, error against L and packet reception ratio](images/lps_tdoa_static_nlos.png)

*Figure 4: UTIL's static NLOS tests, all six obstacles pooled. Panels as in Figure 2. Error against L isn't measurable: the placements span under 3 dB of $`L_B - L_A`$.*

- **Heavier obstacles shift the error more**, in reality and in the simulation, and none changes the error's symmetry (quantile skew within 0.05 of zero, real and simulated). Metal matches (-27.9 against -28.1 cm) and so does plastic (-4.3 against -3.5 cm); the summed shift error over the six objects is 13.2 cm.
- **The shift varies between rooms behind metal.** Behind it the noise, field included, is 2.3 times wider, so the room's field at that place moves the shift: from -34 to -22 cm. Behind the light objects it varies by about 1 cm. The total W1 values on the right are medians over the rooms, dominated by the random anchor offsets.
- **Wood is off both ways** as a solid box: the hollow cabinet over-predicted by 5 cm, the shelf under-predicted by 5 cm.
- **Metal's spread matches:** robust sd 6.8 cm simulated and real (+2.3 against +1.9 cm over LOS).
- **The cabinet is quieter than real** (robust sd 4.9 cm simulated against 6.0 cm). A known limit. Instead, 0.7 % of the real values behind metal are 3 m or more off, which the plugin never produces.
- These shifts differ from the earlier evaluation's (cardboard +0.5 to metal -35.2 cm) because those were means of the pooled placements, which metal's outliers pull further. The protocol takes the median of each placement's median.

**Real construction (tested in the earlier evaluation, not the default).** The objects were also modelled by their construction, as closed meshes: thin cardboard and plastic walls, the bookshelf's panels and boards, the cabinet's panels and drawers. Their dimensions come from UTIL's obstacle markers, and their construction from the dataset paper's photo, fixed before any run.

- **With the preset as it is**, the shifts mostly vanish (shelf -5.8 cm, cabinet -1.2 cm), because the shift comes from the obstacle's loss, and a few thin boards lose little. That loss is realistic: UTIL's measured SNR drops by only 0-4 dB behind every obstacle, while solid boxes predict 9-19 dB for the furniture. Solid boxes get the shift about right by over-predicting the loss.
- **With a dielectric delay added** (the excess delay $`\ell\, (\sqrt{\varepsilon_r} - 1)`$ of a slower path through the material, since removed from the model), the error distributions matched better overall: summed W1 25.9 → 19.2 cm, and plastic and cardboard came out almost exact. The shelf got slightly worse (W1 2.1 → 3.3 cm), and so did foam (1.11 → 1.25 cm). Placement by placement, solid boxes still followed the real variation better (RMS 5.9 against 10.3 cm over the plastic, shelf and cabinet placements).

The model keeps solid boxes and has no dielectric delay.

**Refitting the materials on the shifts (tested, rejected).** The wood rate (as a fraction of ITU's) and the metal detour loss were refitted to the NLOS shifts, on the static furniture and metal tests and flight trials 2 and 3, with trial 4 held out ([`06_fit_materials.py`](../tools/calibration/lps_tdoa/06_fit_materials.py)). The best values, 0.6 of the wood rate and 18 dB, matched the shifts better, on held-out trial 4 as well. But they worsened W1 in most NLOS groups: static shelf 2.4 → 8.5 cm, static metal 3.7 → 6.8 cm, trial 4 10.7 → 15.7 cm. Only the cabinet improved (5.9 → 4.1 cm). The median shift follows the typical placement, while W1 also weighs the extreme ones: the shelf placements whose links run along its length (real -25 and -41 cm) need the full wood rate, and metal's wide spread between placements needs the detour's noise growth. In the model, an obstacle's shift and its spread come from the same loss, so one value can't fit both. The preset keeps the full wood rate.

#### Flight data

**Data.** 30 TDoA2 flights of a Crazyflie with 8 anchors and Vicon ground truth:

- **21 in LOS**, in four anchor constellations: six flights in each of constellations 1-3, and three trajectories in constellation 4.
- **9 with static obstacles** in constellation 4, the same three trajectories each, against constellation 4's LOS flights: one wooden box (trial 2), one metal box (trial 3), and a metal box with three wooden ones (trial 4).

Flights with moving obstacles, manual flights and TDoA3 flights are excluded.

- **Tag position:** the tag's offset from the Crazyflie's centre is rotated by the recorded attitude. UTIL measures a 0-30 ms lag between Vicon and UWB, which is not corrected.
- **Pairs:** only the ring's pairs. 99.7 % of the values are ring pairs, at 36-53 values per second per pair. Packet reception isn't measured.
- **Mean offset:** +0.14 cm removed.
- **Links:** 0.5 m segments of each pair's true TDOA. The time-structure block uses each pair's whole flight.
- **Real-against-real reference:** each flight's first half against its second half.
- **Replay:** every flight, 20 replicates, with the tag following the recorded path (`track`), the anchors at their surveyed positions, and each anchor keeping one offset across flights. The obstacles are boxes fitted to the corners UTIL surveyed. Trial 4's are the boxes of [`worlds/util_nlos.sdf`](../worlds/util_nlos.sdf), the world of the demo [`config/demo_util_nlos.yaml`](../config/demo_util_nlos.yaml).

**LOS** (Figure 5), in-sample. Where a value is given per constellation, the tail threshold is 5 times that constellation's real robust sd:

| Metric | Real | Simulated | Real vs real |
| --- | ---: | ---: | ---: |
| Total error W1 (cm) | | 1.21 [1.03, 1.63] | 0.25 |
| Total error JSD (bits) | | 0.006 [0.004, 0.011] | 0.000 |
| 95th percentile of \|error\| (cm) | 26.4 | 22.8 [21.3, 24.4] | |
| Error against L, within anchor (cm/dB) | +0.92 (+0.66 to +1.41 by constellation) | +0.95 | |
| Noise W1 (cm) | | 0.40 [0.28, 0.66] | 0.09 |
| Noise robust sd (cm), all | 7.10 | 7.06 [6.94, 7.17] | |
| Noise robust sd (cm), constellation 1 / 2 / 3 / 4 | 5.96 / 6.28 / 9.46 / 7.73 | 7.05 / 7.10 / 7.12 / 6.97 | |
| Noise robust sd (cm), hovering (below 0.1 m/s) / 0.6-1 m/s | 6.80 / 7.79 | 5.77 / 7.44 | |
| Short-term noise (cm) | 5.87 | 5.32 [5.25, 5.38] | |
| Autocorrelation at 0.1 / 0.3 / 1 / 3 s | 0.42 / 0.35 / 0.23 / 0.09 | 0.67 / 0.51 / 0.26 / 0.06 | |
| Correlation time | 0.23 s (at most 0.1 to 0.38 s by constellation) | 0.59 s [0.57, 0.62] | |
| Spread between positions (cm), constellation 1 / 2 / 3 / 4 | 2.4 / 2.7 / 3.7 / 3.5 | 4.5 / 4.9 / 4.4 / 4.6 | |
| Tails beyond 5 sd, constellation 1 / 2 / 3 / 4 | 0.08 / 0.13 / 5.5 / 1.6 % | 2.5 / 2.3 / 1.05 / 1.5 % | |
| Tails beyond 35.5 cm (5 sd), all | 2.4 % | 1.9 % [1.6, 2.5] | |
| Tails, hovering (below 0.1 m/s) / 0.6-1 m/s | 1.7 % / 2.9 % | 0.10 % / 2.1 % | |
| Gross outliers (1 m or more) | 0.07 % | 0.07 % | |

![UTIL LOS flights: error CDF, noise, error against L and packet reception ratio](images/lps_tdoa_flights_los.png)

*Figure 5: UTIL's LOS flights (constellations 1-4) against the plugin. Panels as in Figure 2, with noise and error against L per 0.5 m segment of each pair's true TDOA.*

- **The noise matches flight, pooled:** robust sd 7.06 cm simulated against 7.10 cm, and noise W1 0.40 cm against 1.10 cm before the noise field. It grows with speed, as the real one does (5.8 → 7.4 cm simulated, 6.8 → 7.8 cm real), because a moving tag sweeps the field.
- **The quiet constellations come out too noisy.** Constellations 1 and 2 (6.0 and 6.3 cm real) get 7.1 cm, like every constellation, and their noise W1 worsens (1.24 → 1.92 and 1.23 → 1.75 cm). Constellations 3 and 4 improve (5.19 → 4.53 and 1.44 → 0.87 cm). The noise level belongs to the installation; one preset fits the pool. A known limit.
- **The received-power bias carries over:** +0.92 cm/dB real against +0.95 cm/dB simulated.
- **Outliers depend on the installation.** Constellation 1 has almost no tails (0.08 %), constellation 3 has 5.5 %, and real tails occur while hovering too (1.7 %). The plugin applies one rate everywhere, moving or not: with both ends still, 1.62 % simulated against 1.65 % real (pooled LOS), but too many in the constellations without such tails (constellation 1: 2.2 % against 0.25 %). Pooled, the rate matches (2.4 % against 1.9 %), but the quiet constellations get too many tails and the noisy ones set the real 95th percentile (26.4 against 22.8 cm).
- **The error has a memory, and the plugin's is too strong at short lags:** autocorrelation 0.67 at 0.1 s against 0.42 real, while at 1 s and beyond it matches (0.26 against 0.23). No share or length reproduces both: UTIL's correlation drops quickly and then decays slowly, as if its field had two scales, where Pfeiffer's and TIERS's have one. For the same reason the spread between positions overshoots (4.4-4.9 against 2.4-3.7 cm). A known limit. Before the noise field there was no memory at all (0.05 at 0.1 s).

**NLOS** (Figure 6), with gross outliers 3 m or more excluded. Nothing was fitted on these flights except the decision to keep NLOS dropout off, so they're the closest to a held-out test of the materials. In each trial the NLOS block compares every ring pair against constellation 4's LOS flights of the same trajectories. A box in front of anchor N lengthens its leg, which shifts pair (N-1, N) positive and pair (N, N+1) negative. Unblocked pairs stay within 0.8 cm real and 1.2 cm simulated, so only the blocked ones are listed:

| Trial | Box in front of | Pair | Shift, real (cm) | Shift, simulated | Noise sd change, real (cm) | Simulated |
| --- | --- | --- | ---: | ---: | ---: | ---: |
| 2 | anchor 2, wood | a1a2 | +7.0 | +11.1 [+9.4, +14.2] | +1.5 | +0.9 |
| | | a2a3 | -8.4 | -13.1 [-14.6, -11.1] | +0.3 | +3.5 |
| 3 | anchor 2, metal | a1a2 | +25.3 | +40.3 [+37.7, +45.8] | +23.3 | +11.2 |
| | | a2a3 | -35.1 | -40.1 [-44.2, -38.2] | +37.7 | +12.0 |
| 4 | anchor 2, metal | a1a2 | +16.0 | +38.7 [+36.9, +41.4] | +13.2 | +12.3 |
| | | a2a3 | -24.8 | -39.6 [-42.1, -37.3] | +20.9 | +12.0 |
| | anchor 5, wood | a4a5 | +10.7 | +14.9 [+12.4, +16.8] | +4.0 | +0.7 |
| | | a5a6 | -9.0 | -14.5 [-17.1, -12.1] | +4.2 | +0.2 |
| | anchor 7, wood | a6a7 | +11.2 | +17.5 [+12.9, +20.2] | +2.8 | +1.5 |
| | anchors 7 and 0, wood | a7a0 | -2.9 | -4.2 [-6.1, -1.5] | +4.8 | +0.7 |
| | anchor 0, wood | a0a1 | -7.2 | -13.1 [-14.2, -11.5] | +1.8 | +2.2 |

| Metric, per trial (2 / 3 / 4) | Real | Simulated | Real vs real |
| --- | ---: | ---: | ---: |
| Total error W1 (cm) | | 3.21 / 11.14 / 9.41 | 0.60 / 1.17 / 2.27 |
| 95th percentile of \|error\| (cm) | 29.9 / 171 / 167 | 26.7 / 66.0 / 63.3 | |
| Gross outliers, 1 m or more (none 3 m or more) | 0.12 / 4.4 / 3.7 % | 0.01 / 0.07 / 0.04 % | |
| Error against L, within anchor (cm/dB) | +0.64 / +0.18 / -0.35 | +1.08 / +1.43 / +1.28 | |

![UTIL NLOS flights: error CDF, noise, error against L and packet reception ratio](images/lps_tdoa_flights_nlos.png)

*Figure 6: UTIL's NLOS flights (constellation 4, trials 2-4) against the plugin. Panels as in Figure 5.*

- **The structure is right.** Every box shifts the pairs it should, with the right sign, in reality and in the simulation, and leaves the other pairs alone.
- **Wood is over-predicted by about 1.5 times** (+7.0 and -8.4 cm real against +11.1 and -13.1 cm simulated). In the static tests the cabinet is over-predicted too (-4.5 against -13.3 cm), but not the shelf.
- **Metal's shift is too large:** 25-35 cm real against 40 cm simulated with the metal box alone, and 16-25 cm against 39-40 cm with the wooden boxes also present. The real error behind metal is a moderate shift plus intermittent errors of 1-3 m in about 4 % of the values, which make the real noise grow more than the simulated one (+23 to +38 cm against +11 to +12 cm). The plugin produces almost none of them (under 0.1 %). In the static test, by contrast, the simulated metal noise was too wide. The plugin draws one steady, wide distribution behind metal, where reality alternates between a narrow one and large jumps.
- **Behind obstacles, the real received-power bias disappears** (+0.16 cm/dB pooled, against +1.26 simulated). The plugin applies $`k_P`$ to the obstacle's loss as well as to distance.
- **Obstacles don't stop measurements**, as the model assumes: blocked links keep 78-99 % of their sample rate.

**With measured anchor offsets (earlier evaluation).** Setting each anchor's offset as `bias_cm`, measured on other trials of the same installation, cut W1 by about a third on flights replayed along their recorded paths, with the noise shape unchanged.

#### A second installation

This subsection comes from the earlier evaluation (scripts not kept), which used the Wasserstein-1 distance alone: *raw* compares the errors as they are, and *centred* first removes each anchor pair's median.

Pfeiffer et al.'s TDoA flights [2] (a Crazyflie with the same hardware, in another arena, all 28 anchor pairs) test `lps_tdoa` on a different installation. Its noise is about three times higher than the preset's (robust std 21.3 against 6.5 cm; W1 centred 14.4 cm). The excess comes from specific low anchors, the same ones that are noisy in that arena's TWR flights, so it belongs to the installation rather than to the system or mode. The preset keeps UTIL's values, which cover more data and installations.

**To simulate a noisier installation**, start from `lps_tdoa` and set the values fitted on these flights:

| Parameter | Value |
| --- | --- |
| `min_noise_stddev_cm` | 8.9 |
| `outlier_probability`, `outlier_mean_cm` | 0.45, 22.7 |
| `power_bias_cm_per_db` | 1.27 |
| `bias_min_cm`, `bias_max_cm` | -14.0, 14.0 |
| `update_rate_hz` | 5 |

With them, the plugin reproduces held-out flights (Figure 7): W1 is 1.59 cm centred, and the received-power bias is 0.75 cm/dB real against 0.72 simulated.

![Loco Positioning TDOA flights: noise shape and received-power bias](images/lps_tdoa_flights.png)

*Figure 7: Held-out flights of the second installation, replayed through the plugin with the values above. Left: noise shape, with each anchor pair's median removed. Right: received-power bias: the TDOA error against $`L_B - L_A`$, each pair's mean removed from both axes; samples more than 30 cm from the pair's median are excluded, dots are binned averages, and the slope estimates $`k_P`$. With noise this wide, the 30 cm trimming flattens both slopes (the fitted 1.27 cm/dB shows as 0.72).*

**Alternatives considered.** This installation's TWR calibration (`lps_twr`) run in TDOA mode is 25 % too narrow, because TDOA legs have more outliers than TWR ranges, so each mode needs its own values. Adding a TDOA-only Gaussian to it fits worse than refitting the legs (W1 centred 2.92 against 1.56 cm). Pfeiffer et al.'s own TDoA model, an equal mix of Gaussian and Cauchy errors of scale 30 cm, has far too heavy tails (W1 centred 120 cm). Two data defects were excluded: a pair reading a constant 2.3 m short, and 1.25 % of values off by more than 3 m.

### Loco Positioning TWR preset (`lps_twr`)

Calibrated from the TWR flights of Pfeiffer et al.'s dataset [2]: a Crazyflie 2.1 ranging to 8 anchors in LOS, with OptiTrack ground truth. One flight of each of the 6 trajectories was used for fitting, and the other six for validation.

| Parameter | Value | Origin |
| --- | --- | --- |
| `update_rate_hz` | 30 | Measured ranges per second per anchor |
| `min_noise_stddev_cm` | 7.5 | Field and white parts together: the white part, $`7.5\sqrt{0.12}`$ = 2.6 cm, is the short-term noise (TIERS's DWM1001-DEV: 2.4-2.5 cm) |
| `noise_field_share`, `noise_field_length_m` | 0.88, 0.65 | Share: fitted on the noise against speed, close to the measured slow share (0.80-0.88); length: correlation of cell means between flights (0.58-0.75 m; TIERS 0.62-0.75 m) |
| `outlier_probability`, `outlier_mean_cm` | 0.2, 20 | Zones fixed in space; fitted on the tails, with the noise floor fixed |
| `power_bias_cm_per_db`, `power_bias_ref_loss_db` | 0.99, 16.6 | Fitted jointly with the noise and anchor offsets; $`L_P`$ is the flights' mean loss (6.8 m) |
| `apply_pair_bias`, `bias_min_cm`, `bias_max_cm` | `true`, -12.0, 12.0 | The 8 anchors' offsets: 6.9 cm sd, mean (-22.5 cm) removed |
| Long-range shape, dropout floor, obstacles, materials | as `lps_tdoa` | *Assumption:* not covered by these flights |

All 12 flights were replayed through the plugin with the tag following each flight's recorded OptiTrack path over its flying part (z above 0.3 m), 20 replicates, each anchor keeping one offset across the flights, and compared with the real ranges, the anchors' -22.5 cm mean removed. Links are 0.5 m segments of each anchor's distance; the time-structure block uses each anchor's whole flight. Packet reception isn't measured: the logs repeat the last range between ranges. The scripts are in [`tools/calibration/lps_twr/`](../tools/calibration/lps_twr/). Held-out flights (Figure 8), with the two flights of each trajectory as the real-against-real reference:

| Metric | Real | Simulated | Real vs real |
| --- | ---: | ---: | ---: |
| Total error W1 (cm) | | 1.66 [0.92, 6.12] | 0.33 |
| Total error JSD (bits) | | 0.009 [0.005, 0.050] | 0.002 |
| 95th percentile of \|error\| (cm) | 33.8 | 30.3 [28.3, 36.9] | |
| Error against L, within anchor (cm/dB) | +0.74 (fitting flights: +1.02) | +0.86 (+1.00) | |
| Noise W1 (cm) | | 0.81 [0.61, 1.02] | 0.13 |
| Noise robust sd (cm) | 5.74 | 5.82 [5.67, 6.13] | |
| Short-term noise (cm) | 2.67 | 3.20 [3.14, 3.31] | |
| Autocorrelation at 0.1 / 0.3 / 1 / 3 s | 0.79 / 0.64 / 0.35 / 0.11 | 0.79 / 0.61 / 0.34 / 0.08 | |
| Correlation time | 0.93 s | 0.90 s [0.74, 1.02] | |
| Noise robust sd hovering (below 0.1 m/s) / above 1 m/s (cm) | 3.4 / 8.1 | 4.3 / 7.3 | |
| Tails beyond 28.7 cm (5 sd), hovering / above 1 m/s | 1.6 % / 4.8 % | 1.1 % / 3.9 % | |
| Spread between positions (cm) | 6.9 | 6.2 | |
| Gross outliers (1 m or more) | 0.04 % | 0 % | |

![Loco Positioning TWR flights: error CDF, noise, error against L and packet reception ratio](images/lps_twr_flights.png)

*Figure 8: Held-out and fitting Loco TWR flights against the plugin. Panels as in Figure 9; noise and error against L per 0.5 m segment of each anchor's distance; real packet reception isn't measured.*

- **The error distribution is reproduced on held-out flights:** the CDFs almost coincide (W1 1.66 cm, JSD 0.009), with a close 95th percentile (33.8 cm real, 30.3 cm simulated); the remaining difference is larger than between two real flights of the same trajectory (W1 0.33 cm).
- **The received-power bias matches UTIL's:** 0.99 cm/dB fitted here, 0.98 on UTIL, on the same radio; within each anchor, +0.74 (held-out) and +1.02 cm/dB (fitting) real against +0.86 and +1.00 simulated (the field adds its own slope to each anchor, so the measured slope scatters around the 0.99 set).
- **The error's structure in time is reproduced by the [noise field](measurement_model.md#noise-field).** In flight the real error drifts: its autocorrelation is 0.79 at 0.1 s and 0.35 at 1 s (correlation time 0.93 s), and consecutive ranges differ by only 2.7 cm. The correlation decays with distance travelled, not with time, and the error at a place repeats between flights (correlation of cell means +0.89 to +0.92), so it's an error fixed in space that the tag sweeps through. With 88 % of the noise in the field, the plugin gets 0.79 and 0.34 (correlation time 0.90 s), and 3.2 cm between consecutive ranges.
- **The noise grows with speed, in reality and in the simulation:** robust sd 3.4 cm hovering rising to 8.1 cm above 1 m/s real, against 4.3 and 7.3 cm simulated. A hovering tag sees only the white part and the field's small local variation; a fast one sweeps the field within each 0.5 m segment. The same holds for the tails (1.6 → 4.8 % real, 1.1 → 3.9 % simulated), because the outliers sit in zones fixed in space ([Outlier zones](measurement_model.md#outlier-zones)): Pfeiffer's long readings come in runs (45 % in runs of 10 or more) and their rate per cell repeats between flights (+0.87).
- **The spread between positions is reproduced** (6.2 cm simulated against 6.9 cm real): the field gives each place its own error.
- **Before the noise field** (`noise_field_share: 0`, noise 8.3 cm, outliers 0.35 and 14.7 cm, all independent at each range), the total error matched as well (W1 1.74 cm), but the same spread appeared as 11 cm from range to range, with no correlation, no dependence on speed (10.3 cm at every speed) and 2.4 cm spread between positions; noise W1 was 2.97 cm. The total metrics tie between the two, and every noise and structure metric improves.
- **TWR reads short:** anchor offsets average -22.5 cm and repeat between flights (correlation 0.99). Like every preset, `lps_twr` removes this mean and keeps the spread. TDOA cancels a common offset, which is why UTIL needed none.

**Earlier evaluation** (November, W1 only, the offsets' mean in place; *raw* compares the errors as they are, *centred* first removes each anchor's median): W1 was 3.86 cm raw and 0.96 cm centred on the held-out flights, against 1.06 cm raw between two real flights of the same trajectory, and **with measured anchor offsets** (`bias_cm`, from the training flights) W1 raw dropped to 2.44 cm, halving the error per anchor. Outliers beyond 30 cm from each anchor's offset were then found as frequent hovering (4.1 %) as moving, and rare on the ground (0.6 %) (see [Outlier zones](measurement_model.md#outlier-zones)); measured from each 0.5 m segment's median instead, as above, the tails do grow with speed.

**Alternatives considered.** Pfeiffer et al.'s mixture model (see [TWR measurement](measurement_model.md#twr-measurement)) doesn't fit these flights as published (W1 raw 35 cm): it's centred at +10 cm while the ranges read 19.5 cm short. Refitted, it performs like ours without anchor offsets, and only the per-anchor offsets reproduce the noise around each anchor (W1 centred 1.40 against 2.38 cm). A gamma-shaped excess, noise growing with distance, and a per-anchor spread of noise levels didn't improve the held-out fit, so none was added.

### DWM3000EVB TWR preset (`dwm3000evb_twr`)

**A static, line-of-sight calibration only.** Every recording had the tag and the anchors standing still, with nothing on the anchor-tag line, so nothing in this preset is calibrated for moving robots or for obstacles.

Calibrated from Santamaria-Pedrón et al.'s dataset [9]: Qorvo DWM3000EVB modules (DW3000, integrated antennas) on tripods at 1.5 m, on channel 5 (6.5 GHz), 64 MHz PRF, 128-symbol preamble, 6.8 Mbps, at the EU's maximum transmit power. It covers face-to-face ranging at 0.5-5 m, an office lab (46 points, 4 anchors, up to 10 m, cabinets near two anchors) and a 60 m corridor (47 points).

**Recovered ranges.** A firmware bug corrupts the low byte of the anchor's last timestamp ($`t_6`$), so the logged DS-TWR ranges are 17-25 cm noisy. The other timestamps are intact, so the ranges were rebuilt as SS-TWR from $`t_1`$ to $`t_4`$, with the clock drift measured from the poll timestamps of many exchanges instead of from the third message (see [SS-TWR and DS-TWR](uwb_basics.md#single-sided-and-double-sided-twr)). On the DW1000 data recorded alongside, which has clean DS-TWR, this rebuild matches DS-TWR within 0.05 cm per link (0.7 cm sd over 246 links), with about 0.5 cm more noise. 3.8 % of the DW3000 exchanges read metres too short, which is physically impossible, so they were excluded as corrupted. The scripts are in [`tools/calibration/dwm3000evb/`](../tools/calibration/dwm3000evb/).

| Parameter | Value | Origin |
| --- | --- | --- |
| `carrier_frequency_ghz` | 6.5 | Channel 5 |
| `path_loss_exponent` | 2.0 | Received power falls with $`n`$ = 1.9-2.2 (lab, first 20 m of the corridor, face to face) |
| `max_link_loss_db` | 35 | Weakest received exchange: -96 dBm, 35 dB below the 1 m level |
| `min_noise_stddev_cm`, `noise_field_share`, `noise_field_length_m` | 9.5, 0.90, 0.65 | White part 3 cm: noise within a link, 2-3 cm in the surveys, 3-5 cm face to face, flat with distance (corridor robust sd 2.4-2.7 cm from 21 to 36 dB). Field sd 9 cm: the error per position (below), which follows the CIR's first path against its peak. *Assumption:* the length, as `lps_twr`'s |
| `min_dropout_probability`, `dropout_center_loss_db`, `dropout_width_db` | 0.0041, 37.5, 4.33 | Each link's success rate against $`L = 20 \log_{10} d`$ (lab and corridor). Coverage is near 100 % up to 20 m, then a plateau of about 30 % to 60 m along the corridor: the best compromise puts the centre beyond the blackout point |
| `power_bias_cm_per_db`, `power_bias_ref_loss_db` | 0.6, 6.0 | Mean of the slopes within each environment; $`L_P`$ is 2 m, where the anchor offsets were measured |
| `apply_pair_bias`, `bias_min_cm`, `bias_max_cm` | `true`, -5.4, 5.4 | The 4 anchors' offsets at 2 m: 3.1 cm sd, mean (-1.2 cm) removed |
| `update_rate_hz`, outliers, obstacles, materials | 10, none, as `lps_tdoa` at 6.5 GHz | *Assumption:* not covered by the data (default rate; no motion; obstacles and materials from `lps_tdoa`) |

The same geometry was replayed through the plugin (all points, 20 replicates, each anchor keeping one offset at every point, as in the campaign), and compared with the real ranges, the anchors' -1.2 cm mean removed (Figure 9; lab and corridor pooled):

| Metric | Real | Simulated | Real vs real |
| --- | ---: | ---: | ---: |
| Noise W1 (cm) | | 1.06 [1.03, 1.10] | 1.21 |
| Noise KS D | | 0.102 [0.099, 0.109] | 0.156 |
| Noise JSD (bits) | | 0.042 [0.041, 0.046] | 0.085 |
| Noise robust sd (cm) | 2.09 | 3.30 [3.25, 3.37] | |
| Short-term noise (cm) | 2.14 | 3.42 [3.39, 3.50] | |
| Correlation time | not measured (about 0 at 3 and 10 s) | at most 0.1 s | |
| Total error W1 (cm) | | 13.1 [12.0, 15.3] | |
| Total error JSD (bits) | | 0.41 [0.38, 0.52] | |
| 95th percentile of \|error\| (cm) | 38.6 | 26.7 [23.3, 30.0] | |
| Spread between positions, lab / corridor (cm) | 7.9 / 12.7 | 9.1 / 10.4 | |
| Tails beyond 10.5 cm (5 sd) | 2.5 % | 1.2 % [1.0, 1.3] | |
| Gross outliers (1 m or more) | 0.01 % | 0 % | |
| Error against L, within anchor (cm/dB) | +0.66 | +0.58 | |

The real-against-real reference is each radio face to face at 2 m (anchor 0 against anchors 1-3): the same setup with different radios, so it applies to the noise only.

![DW3000 static data: error CDF, noise, error against L and packet reception ratio](images/dw3000_static.png)

*Figure 9: DW3000 static data against the plugin. From left: CDF of the error; noise, each link's median removed; each link's median error against $`L = 20 \log_{10} d`$, both with the anchor's mean removed; packet reception ratio against distance.*

- **The noise is matched within the real radios' own variability** (noise W1 1.06 cm simulated, 1.21 cm between real radios), but the simulated core is too wide: 3.3 cm robust sd against 2.1 cm. Like the DW1000 in the same campaign, the noise doesn't grow before links start dropping.
- **The received-power bias matches:** +0.66 cm/dB real against +0.58 simulated, within each anchor.
- **Offsets are small:** the DW3000's antenna delays were calibrated, so the anchors read within a few cm (-1.2 cm mean), unlike `lps_twr`'s -22.5 cm and `dws1000_twr`'s +81 cm.
- **A persistent error per position dominates the total error, and the [noise field](measurement_model.md#noise-field) reproduces it:** link medians spread by 7.9 cm (lab) and 12.7 cm (corridor) around each anchor's, against 9.1 and 10.4 cm simulated (2.0 and 4.3 cm from the received-power bias alone, without the field). Positions whose first path is weaker against the CIR's peak read shorter (Spearman +0.28 and +0.26, distance partialled out), so it's multipath. The 95th percentile of the absolute error is 38.6 cm real against 26.7 cm simulated (20.8 without the field); the rest is the real tails. The lab also reads about 13 cm shorter than the corridor at similar losses, which the field doesn't reproduce.
- **Real tails:** 2.5 % of ranges beyond 5 sd of the noise, against 1.2 % simulated, which come from the noise growing near the end of the range rather than from a tail model.
- **Packet reception matches up to 30 m** (lab 97.2-98.9 % simulated against 99.5-99.7 % real; corridor 20-30 m 74 % against 68 %), but the real corridor carries the signal farther, because it guides it: power falls with $`n \approx`$ 1.5 there, and about 30 % of ranges still arrive from 30 to 60 m. The dropout curve compromises: 47 % simulated against 28 % real at 30-45 m, and 9 % against 35 % beyond 45 m. The preset describes free-space propagation.

### DWS1000 TWR preset (`dws1000_twr`)

**A static, line-of-sight calibration only**, like `dwm3000evb_twr`: nothing in this preset is calibrated for moving robots or for obstacles.

Calibrated from the DW1000 half of the same dataset [9]: Qorvo DWS1000 shields (DW1000, integrated antennas) driven by the same ESP32, recorded in the same lab and corridor, at the same points and with the same settings: channel 5, 64 MHz PRF, 128-symbol preamble, 6.8 Mbps, at the EU's maximum transmit power. The ranges are the logged DS-TWR timestamps ($`t_1`$ to $`t_6`$), which the DW3000's firmware bug doesn't affect; no exchange is more than 1 m from its link's median, so none was excluded. The scripts are in [`tools/calibration/dws1000/`](../tools/calibration/dws1000/).

- **Offsets: only their spread.** Every range reads about +81 cm long (+69 to +93 cm by anchor at 2 m), consistent with antenna delays left at their defaults. As in every preset, the offsets are centred on zero and only their spread between anchors is kept.
- **Noise from a typical unit.** One of the four anchors is about 3 times noisier than the others in every environment (5.7-7.2 against 1.6-2.5 cm), with errors uncorrelated from one exchange to the next: a noisier radio, not a drifting clock. The noise is fitted on the other three.
- **Received power saturates at short range.** The DW1000's power estimate stays at about -70 dBm from 0.5 to 1.5 m face to face, so the 1 m level is extrapolated from 1.5-4 m.

| Parameter | Value | Origin |
| --- | --- | --- |
| `carrier_frequency_ghz` | 6.5 | Channel 5 |
| `path_loss_exponent` | 2.0 | Received power falls with $`n`$ = 1.9 over the corridor's first 20 m, and like free space face to face from 1.5 to 4 m |
| `max_link_loss_db` | 30.5 | Weakest received exchange: -98.2 dBm, 30.5 dB below the 1 m level (-67.6 dBm) |
| `min_noise_stddev_cm`, `noise_field_share`, `noise_field_length_m` | 9.7, 0.958, 0.65 | White part 2 cm: noise within a link, three of the four anchors, 1.6-2.3 cm at every loss, kept flat. Known limit: the real spread grows mildly with distance (robust sd 1.6 cm below 3 dB, 2.3-2.6 cm beyond 12 dB). Field sd 9.5 cm: the error per position (below), which follows the CIR's first path against its peak. *Assumption:* the length, as `lps_twr`'s |
| `min_dropout_probability`, `dropout_center_loss_db`, `dropout_width_db` | 0, 25.2, 2.14 | Each link's success rate against $`L = 20 \log_{10} d`$ (lab and corridor). No floor: the lab lost none of 3680 exchanges |
| `power_bias_cm_per_db`, `power_bias_ref_loss_db` | 0, 6.0 | None within each anchor (lab -0.15, corridor +0.02 cm/dB, $`r`$ < 0.05) |
| `apply_pair_bias`, `bias_min_cm`, `bias_max_cm` | `true`, -18.9, 18.9 | The 4 anchors' offsets at 2 m: 10.9 cm sd, mean removed |
| `update_rate_hz`, outliers, obstacles, materials | 10, none, as `lps_tdoa` at 6.5 GHz | *Assumption:* not covered by the data (default rate; no motion; obstacles and materials from `lps_tdoa`) |

The same geometry was replayed through the plugin (all points, 20 replicates, each anchor keeping one offset at every point, as in the campaign), and compared with the real ranges, their +81 cm mean removed (Figure 10; lab and corridor pooled; in brackets, without the noisier anchor):

| Metric | Real | Simulated | Real vs real |
| --- | ---: | ---: | ---: |
| Noise W1 (cm) | | 1.30 [1.28, 1.31] (0.70) | 1.67 |
| Noise KS D | | 0.076 [0.073, 0.078] (0.025) | 0.169 |
| Noise JSD (bits) | | 0.054 [0.050, 0.055] (0.020) | 0.125 |
| Noise robust sd (cm) | 2.40 (1.94) | 2.00 [1.98, 2.07] (2.02) | |
| Noise sd (cm) | 5.62 | 2.08 [2.06, 2.12] | |
| Correlation time | not measured (about 0 at 10 s) | at most 0.1 s | |
| Total error W1 (cm) | | 5.2 [2.8, 12.6] | |
| Total error JSD (bits) | | 0.29 [0.20, 0.44] | |
| 95th percentile of \|error\| (cm) | 37.8 | 28.7 [21.5, 31.1] | |
| Spread between positions, lab / corridor (cm) | 8.8 / 10.9 | 9.3 / 8.9 | |
| Tails beyond 12.0 cm (5 sd) | 3.6 % | 0 % | |
| Gross outliers (1 m or more) | 0 % | 0 % | |
| Error against L, within anchor (cm/dB) | +0.04 | 0.00 | |

The real-against-real reference is each radio face to face at 2 m (anchor 0 against anchors 1-3), for the noise only.

![DWS1000 static data: error CDF, noise, error against L and packet reception ratio](images/dws1000_static.png)

*Figure 10: DWS1000 static data against the plugin, all four anchors. Panels as in Figure 9.*

- **The noise is matched within the real radios' own variability:** noise W1 1.30 cm simulated against 1.67 cm between real radios, and 2.0 cm robust sd, real and simulated, without the noisier anchor. The real noise has tails the preset doesn't produce: 3.6 % of ranges beyond 5 sd, so its plain sd is 5.6 cm against 2.1 cm.
- **No received-power bias**, real (+0.04 cm/dB) or simulated, unlike the DWM3000EVB (+0.6) and Loco (+0.99) on the same kind of data: the bias belongs to each system, not to the chip.
- **A persistent error per position dominates the total error, and the [noise field](measurement_model.md#noise-field) reproduces it:** link medians spread by 8.8 cm (lab) and 10.9 cm (corridor) around each anchor's, against 9.3 and 8.9 cm simulated (0.2-0.3 cm without the field). Positions whose first path is weaker against the CIR's peak read shorter (Spearman +0.40 and +0.34, distance partialled out), so it's multipath. The 95th percentile of the absolute error is 37.8 cm real against 28.7 cm simulated (17.9 without the field); the rest is the real tails.
- **A short-range bias isn't modelled:** face to face, the error goes from -8.8 cm at 0.5 m to +6.5 cm at 1.5-2 m and back to -1.6 cm at 5 m. It looks like the DW1000's range bias at strong signals [6], but the power estimate saturates there, so the data can't confirm it.
- **Packet reception matches up to 10 m and beyond 20 m** (lab 97.5-99.8 % simulated against 100 % real; corridor 20-30 m 20.9 % against 23.3 %), but is over-predicted at 10-20 m (60-88 % against 47-73 %): the logistic compromises between the drop at 12-20 m and the corridor's long tail, which carries a few ranges to 59 m.

### DWM1001-DEV TWR preset (`dwm1001dev_twr`)

**Line of sight, static and slow ground motion only.** One pair at fixed distances, Turtlebots standing still or driving at up to 0.5 m/s, and a platform carried at 1.0 m at up to about 1 m/s. Nothing in this preset is calibrated for flight or for obstacles.

Calibrated from Morón et al.'s dataset [10]: Qorvo DWM1001-DEV boards (DW1000, on-board antenna) running TIERS's ToF firmware. The dataset gives ranges only, without timestamps or received power, with OptiTrack ground truth. Its radio settings come from the authors' public firmware, assumed to be the one used: channel 5 (6.5 GHz), 64 MHz PRF, 128-symbol preamble, 6.8 Mbps, SS-TWR with the clock drift corrected from the carrier integrator, the same fixed antenna delays on every unit, and the transmit power at the chip's default. The scripts are in [`tools/calibration/dwm1001dev/`](../tools/calibration/dwm1001dev/). Four of its five experiments are public:

| Case | Experiment | Used for |
| --- | --- | --- |
| I | One pair, static, facing each other and rotated about three axes, 1-16 m with OptiTrack and 18-50 m with nominal distances only (good to about 9 cm), about 100 ranges per setting | Noise and bias against distance; the effect of orientation (not modelled yet) |
| II | Two nodes on a platform carried at 1.0 m, ranging with four static nodes, 16 runs | Noise, outliers and missed rounds while moving |
| III | Eight Turtlebots standing still, all ranging with all, three layouts, 1-8 m | Offsets per radio, received-power bias |
| IV | Seven tracked Turtlebots, some driving, all ranging with all, three runs | Noise, outliers and missed rounds between moving robots |

- **Offsets: only their spread.** Each radio reads +9 to +24 cm long at 2 m (Case III), from the firmware's fixed antenna delays, so pairs read +29 cm long on average. As in every preset, the offsets are centred on zero and only their spread is kept.
- **Motion doesn't add noise.** While moving, the noise from one range to the next is 2.5-3.0 cm, the same as standing still; the larger spread along a path changes slowly with position and orientation.
- **Outliers aren't tied to speed.** About 2 % of ranges read over 30 cm long in Cases II and IV, just as often with the pair standing still, but only with something moving nearby: most likely bodies blocking the line of sight. The plugin's outlier zones aren't tied to what moves nearby, so they're off.

| Parameter | Value | Origin |
| --- | --- | --- |
| `carrier_frequency_ghz` | 6.5 | Channel 5, from the firmware |
| `path_loss_exponent` | 2.0 | *Assumption:* free space, as for `dws1000_twr`; the data has no received power |
| `max_link_loss_db` | 35 | *Assumption:* just beyond 50 m, the farthest distance where ranges still arrive (Case I: 34 dB) |
| `min_noise_stddev_cm` | 2.6 | Flat from 1 to 50 m, static and moving (2.5-3.0 cm) |
| `min_dropout_probability` | 0.02 | 1-3.5 % of rounds missed at up to 10 m (Cases II, IV) |
| `dropout_center_loss_db`, `dropout_width_db` | 29.7, 2.14 | *Assumption:* `dws1000_twr`'s curve (same chip and channel), moved so its blackout lands at `max_link_loss_db`. Failed attempts aren't logged beyond 10 m |
| `power_bias_cm_per_db`, `power_bias_ref_loss_db` | 1.0, 6.0 | Case I +1.03 (one pair, 1-16 m), Case III +0.94 (eight radios) |
| `apply_pair_bias`, `bias_min_cm`, `bias_max_cm` | `true`, -13.9, 13.9 | Pair offsets: 8.0 cm sd, mean (+29 cm) removed |
| `outlier_probability` | 0 | Outliers don't follow speed (Cases II, IV) |
| `update_rate_hz` | 10 | *Assumption:* the default; the data ranges at 7-45 Hz per pair |
| Obstacles, materials | as `lps_tdoa` at 6.5 GHz | *Assumption:* no NLOS in the data |

Cases I and III were replayed through the plugin (20 replicates, the plugin's own random pair offsets) and compared with the real ranges, each case's uncalibrated mean removed (+17.3 cm for Case I's pair, +29.0 cm per pair in Case III). The simulated ranges were rounded to the data's resolution (Case I 18.76 mm, Case III 1 cm), which also sets the JSD bins and the dithering (Figure 11; Cases I and III pooled, Case I's real-against-real reference in the last column):

| Metric | Real | Simulated | Real vs real (Case I) |
| --- | ---: | ---: | ---: |
| Noise W1 (cm) | | 0.58 [0.57, 0.60] | 0.42 (simulated: 0.63) |
| Noise KS D | | 0.085 [0.078, 0.093] | 0.029 (0.157) |
| Noise JSD (bits) | | 0.020 [0.018, 0.021] | 0.009 (0.027) |
| Noise robust sd (cm) | 2.79 | 2.63 [2.58, 2.67] | |
| Short-term noise (cm) | 2.55 | 2.67 [2.62, 2.71] | |
| Correlation time | at most 0.1 s | at most 0.1 s | |
| Total error W1 (cm) | | 2.24 [1.33, 3.15] | 3.98 (simulated: 3.75) |
| Total error JSD (bits) | | 0.024 [0.018, 0.034] | 0.066 (0.083) |
| 95th percentile of \|error\| (cm) | 30.5 | 25.8 [23.1, 28.9] | |
| Tails beyond 13.9 cm (5 sd) | 1.0 % | 0 % | |
| Gross outliers (1 m or more) | 0 % | 0 % | |
| Error against L, within anchor (cm/dB) | +1.10 (Case III), +0.72 (Case I) | +1.08, +1.11 | |

![DWM1001-DEV static data: error CDF, noise, error against L and packet reception ratio](images/dwm1001dev_static.png)

*Figure 11: DWM1001-DEV static data (Cases I and III) against the plugin. Panels as in Figure 9. Real packet reception is measured only in Case III (up to 8 m); beyond it, the simulated curve is the assumption above.*

- **The total error is matched as closely as two real recordings match each other:** in Case I, W1 3.75 cm simulated against 3.98 cm between the three real recordings of the same pose.
- **The noise is close but not within real-against-real variability:** noise W1 0.63 cm simulated against 0.42 cm between real recordings (Case I). The robust sd matches (2.8 real, 2.6 cm simulated); the real noise also has 1.0 % of ranges beyond 5 sd, which the preset doesn't produce.
- **The received-power bias matches across radios:** +1.10 cm/dB real against +1.08 simulated within each anchor (Case III). Case I's single pair gives +0.72 against +1.11 over 1-50 m: up to 16 m they agree (+1.14 against +1.04), but beyond it the real bias grows more slowly (9 cm below the line on average). That may be the bias saturating, as APS011's curve does [6], but the nominal distances can't confirm it, so the preset keeps the line.
- **Offsets:** within each anchor, link medians spread by 8.4 cm real against 9.0 cm simulated (Case III), which the random pair offsets account for.
- **Packet reception matches where measured:** 97.3-97.9 % real against 97.8-98.0 % simulated up to 8 m (Case III). Beyond 10 m the curve is the assumption above: 90 % at 15-20 m, 33 % at 30-45 m, 7 % at 45-70 m simulated.

- **Orientation matters but isn't modelled:** tilting one board 90 degrees (the peer off its antenna's horizontal plane) adds 20-24 cm and 1.5-1.8 times the noise (Case I); turning it in the horizontal plane adds at most 7 cm.

### DWM1000 TWR preset (`dwm1000_twr`)

Calibrated from the flights of the MILUV dataset [11]: custom boards with Qorvo's DWM1000 module, ranging by a variant of DS-TWR, on three quadcopters (Uvify IFO-S) with two tags each, on opposite legs about 0.22 m from the centre and 2-6 cm below it, to 6 anchors, with Vicon ground truth, in about 6.5 x 7 m. The raw ranges are used (`range_raw`), not the authors' calibrated ones. MILUV doesn't state the radio channel. 26 flights are used: every flight with 6 anchors, without the impulse-response runs (0.1-0.4 ranges per second per pair) or the static and single-anchor runs. Their tag-anchor links span 1-9 m. The scripts are in [`tools/calibration/miluv/`](../tools/calibration/miluv/).

- **Flight is much noisier than standing still.** A still tag's range changes by 2.0 cm from one range to the next (ground segments: 1.9-2.2 cm). In flight, with the drone behind the tag, the noise around each segment's median is 4.6 cm (robust sd).
- **Tags read long when their own drone is on the line, in flight.** With the drone's centre ahead of the tag (towards the anchor), 30 % of flying ranges read more than 30 cm long, against 7 % with the drone behind the tag. It's a mixture: the lower part of the error distribution doesn't move. The long readings come in runs, grow with link length, don't depend on speed and are weak on the ground. They're concentrated in lines within -5 to +20 degrees of the drone's horizontal plane, and reach lines passing up to 0.3 m from its centre. This is what the [late lock](measurement_model.md#late-lock) models.
- **No received-power bias with distance.** Within tag-anchor pairs on the clear links, the error doesn't grow with distance (+0.01 cm/dB). MILUV's own calibration has a curve in first-path power instead, and distance and first-path power nearly cancel ([`tools/calibration/miluv/README.md`](../tools/calibration/miluv/README.md)).

| Parameter | Value | Origin |
| --- | --- | --- |
| `update_rate_hz` | 5.8 | Ranges per second per tag-anchor pair with one drone (5.5-5.9); 1.2-1.4 with three, where the radios take turns |
| `min_noise_stddev_cm` | 7.0 | Field and white parts together: the white part, $`7.0\sqrt{0.082}`$ = 2.0 cm, is a still tag's short-term noise. Chosen on the clear links from 5, 6 and 7 cm with lengths 0.4 and 0.65 m, by the noise distribution |
| `noise_field_share`, `noise_field_length_m` | 0.918, 0.65 | Share: from the white part above; length: as `lps_twr`'s (0.4 m matches the autocorrelation at 0.3 s but not at 1 s) |
| `outlier_probability`, `outlier_mean_cm` | 0.2, 20 | As `lps_twr`'s; checked on the clear links (tails) |
| `late_lock_probability_per_db`, `late_lock_mean_cm` | 0.045, 40 | Fitted on the flying links whose line crosses the carrier box: the clear errors plus the term's excess against the real errors, per distance bin (`07_shadow_fit.py`); only while an end moves, 1.7 % long on the ground against 37 % in flight (lines through the drone). *Assumption:* the box is the x500's `base_link` (0.35 x 0.35 x 0.05 m), centred on the drone, since the IFO-S's isn't documented; and the values for other airframes |
| `power_bias_cm_per_db` | 0 | No slope with distance within pairs on the clear links |
| `apply_pair_bias`, `bias_min_cm`, `bias_max_cm` | `true`, -7.8, 7.8 | Radio offsets by least squares: sd 3.5 cm over the anchors, 2.8 cm over the tags, so 4.5 cm per pair; mean (+11.5 cm over all flying links) removed |
| `carrier_frequency_ghz` | 4.0 | *Assumption:* channel 2, as `lps_tdoa`; MILUV doesn't state it |
| Long-range shape, dropout floor, obstacles, materials | as `lps_tdoa` | *Assumption:* links end at 9 m; failed attempts aren't logged; MILUV's obstacle runs shift the ranges by less than the spread between flights |

All 26 flights were replayed through the plugin, with each tag following its recorded Vicon path and its drone's attitude over its flying part (z above 0.3 m), riding on the carrier box. There were 20 replicates; each tag-anchor pair kept one offset across the flights, and each replicate was one room (`noise_field_seed`). The simulated ranges are sampled at the real ranges' times. The real errors have their mean offset removed, measured on the clear links (+6.5 cm), where the late lock doesn't reach. Links are 0.5 m segments of each pair's distance. *Clear* is every flight's ranges with the drone behind the tag. Real-against-real reference: each link's first half in time against its second half. Everything was fitted on these flights; there's no held-out set.

| Metric | Real | Simulated, all flights | Real vs real | Real, clear | Simulated, clear |
| --- | ---: | ---: | ---: | ---: | ---: |
| Total error W1 (cm) | | 4.67 [3.76, 5.77] | 0.96 | | 3.25 [1.84, 5.63] |
| Total error JSD (bits) | | 0.021 [0.017, 0.030] | 0.003 | | 0.023 [0.014, 0.044] |
| 95th percentile of \|error\| (cm) | 74.7 | 58.6 [54.3, 63.4] | | 29.8 | 33.5 [26.1, 40.0] |
| Noise W1 (cm) | | 4.58 [3.80, 5.19] | 0.34 | | 0.82 [0.73, 0.99] |
| Noise KS D | | 0.072 [0.061, 0.081] | 0.009 | | 0.026 [0.016, 0.038] |
| Noise robust sd (cm) | 10.68 | 7.53 [7.12, 8.13] | | 4.60 | 4.75 [4.45, 5.07] |
| Short-term noise (cm) | 6.74 | 5.82 [5.50, 6.18] | | 4.60 | 5.22 [4.92, 5.59] |
| Autocorrelation at 0.3 / 1 / 3 s | 0.48 / 0.34 / 0.14 | 0.56 / 0.41 / 0.16 | | 0.38 / 0.32 / 0.10 | 0.50 / 0.32 / 0.09 |
| Tails beyond 5 sd | 6.87 % | 3.12 % [2.75, 3.48] | | 4.22 % | 4.72 % [3.80, 5.76] |
| Gross outliers (1 m or more) | 1.22 % | 0.50 % [0.32, 0.73] | | 0.16 % | 0.04 % |
| Spread between positions (cm) | 6.8 / 7.4 (one / three drones) | 6.4 / 8.1 | | 5.7 | 7.2 |
| Error against L, within anchor (cm/dB) | +1.06 | +0.50 | | +0.01 | +0.04 |

The late lock's targets: the share of flying ranges more than 30 cm over their link's clear median.

| Lines | Real | Simulated |
| --- | ---: | ---: |
| Crossing the carrier box, 1-2 / 2-3 / 3-4 m | 6.6 / 15.5 / 31.2 % | 14.7 / 22.7 / 28.3 % |
| Crossing the carrier box, 4-5 / 5-6 / 6-9 m | 41.5 / 42.0 / 42.9 % | 38.3 / 41.8 / 47.2 % |
| Crossing, elevation -5 to +5 / +5 to +15 deg | 35.0 / 40.0 % | 36.2 / 35.5 % |
| Crossing, elevation +15 to +30 / above +30 deg | 15.6 / 1.5 % | 30.3 / 20.0 % |
| Not crossing, drone in front of the tag | 26.4 % | 4.6 % |
| Not crossing, drone behind the tag | 7.2 % | 4.1 % |

![DWM1000 TWR flights: error CDF, noise, error against L and packet reception ratio](images/dwm1000_twr_flights.png)

*Figure 12: MILUV's flights against the plugin, all environments pooled. Panels as in Figure 9; noise and error against L per 0.5 m segment of each pair's distance; real packet reception isn't measured.*

- **The clear links are reproduced:** noise W1 0.82 cm, robust sd 4.75 against 4.60 cm, tails 4.7 against 4.2 %. The short-term noise is 13 % too high (5.2 against 4.6 cm), and the autocorrelation at 0.3 s too strong (0.50 against 0.38): the real one drops fast and then decays slowly, and one field length can't follow both.
- **Where the line crosses the carrier box, the late lock is reproduced by distance:** the long share rises from 7 to 43 % real and from 15 to 47 % simulated, within the replicates' range in every bin. It's proportional to the distance loss, so it over-predicts the shortest links (1-2 m) and the longest (6-9 m), where the real share levels off from 4 m on.
- **But the real effect is wider than any box:** drone-side lines that miss the box read long 26 % of the time, and the model leaves them clear (4.6 %). Inside the box, steep lines are over-predicted (above +15 deg). The real effect follows near-horizontal lines towards the drone, even past its body, rather than a solid body. Since the term only applies where a line crosses a vehicle's body, the pooled error stays too narrow: robust sd 7.5 against 10.7 cm, tails 3.1 against 6.9 %, 95th percentile 59 against 75 cm.
- **The received-power slope:** flat on the clear links, real and simulated. Pooled, the real slope is +1.06 cm/dB, all from the late lock, which is more frequent on longer links; the simulation gets +0.50, because it misses the drone-side links outside the box.
- **Compared with an existing preset:** `lps_twr`, run out of sample on the same flights, gave robust sd 6.4 cm, tails 0.5 %, 95th percentile 30 cm and noise W1 8.2 cm on all flights; its offsets and field were wider than MILUV's (spread between positions 9.6 against 5.7 cm on the clear links).
- **Not checked:** drone-to-drone links (the harness simulates one tag per setup), and the ground segments.

## Sim-to-real gap

What to keep in mind when moving from the simulator to real hardware. The numbers come from [Calibration](#calibration).

| Effect | In the simulator | Depends on | On real hardware |
| --- | --- | --- | --- |
| Received-power bias | Modelled ($`k_P`$) | The chip; distance and obstacles, through the loss | Predictable from the geometry, so an estimator can correct it |
| Obstacle (NLOS) bias and noise | Approximate: the right links and signs, but wooden and hollow objects over-predicted (about 1.5 times in flight), metal's shift too large in flight, and metal's intermittent 1-3 m errors not modelled | Each obstacle's size and material | Predictable only if the obstacles and their materials are mapped |
| Fixed per-transceiver offset | Approximate when drawn at random (smaller than in UTIL's flights); exact when set per transceiver | Antenna delay and mounting | Measure it with a short LOS distance test, and set it as `bias_cm` in the layout |
| Outliers while moving or flying | Approximate: zones fixed in space, one rate for every anchor and installation, moving or not; UTIL's constellations range from 0.1 to 5.5 %, hovering included | Where the tag is, and the installation | Reject them in the estimator |
| Installation's overall noise level | One value per preset | The installation | Up to about threefold between installations; measure it with a short flight |
| Per-anchor noise and outlier level | Not modelled | Which anchors, mounted where | A calibration flight finds the noisy anchors to down-weight |
| Direction-dependent anchor bias | Not modelled | Each anchor's mounting and surroundings | A calibration flight fits part of it (4-21 % of the error variance) |
| Position-dependent errors (near-LOS multipath) | Statistically, through the [noise field](measurement_model.md#noise-field): an error fixed in space per link, so it's correlated in time while moving (`lps_twr` 0.90 s against 0.93 s real; `lps_tdoa` too strong at 0.1 s) and grows with speed. Each seed is a new room, not the dataset's map | Where the tag and anchors are, and the room | A calibration flight maps part of it (4-21 % of the error variance per anchor) |
| Tags shadowed by their own vehicle | Approximate: the [late lock](measurement_model.md#late-lock), only where the line crosses the vehicle's `base_link`; MILUV's effect is wider (near-horizontal lines towards the drone, even past its body), so a box catches about half of it | Where the tag is mounted, the airframe, the rotors | Mount tags above the body, or down-weight ranges towards the vehicle |
| Reflections off walls and ceiling | Only statistically, through the noise field | The room | -- |
| Corrupted values (metres off) | Not modelled | Hardware, firmware or logging | Gate them out in the estimator |
| TDOA clock synchronisation | Not modelled; its effect wasn't measured | The anchor-to-anchor links | -- |

**Also worth knowing:**
- Each link is one straight ray, so reflections off specific walls aren't traced, and nothing diffracts around an obstacle's edges: the loss is the material along the straight line. Planes, heightmaps, polylines, cones and open meshes use a bounding box, which over-estimates the blocked length (see [Link geometry](measurement_model.md#link-geometry)).
- TDOA pairs every anchor with the lowest id, or each with the next in a ring (`tdoa_pairing`), and the anchor-to-anchor link isn't simulated.
- Each run draws its own anchor offsets and its own noise field (the room), so one run can move results by about 4 cm: average over seeds, or set measured offsets with `bias_cm`. `noise_field_seed` keeps the same room across runs that change other seeds.
- The data covers 0.5-10 m. Beyond that, noise, dropout and the received-power bias are extrapolated, and Eliko's curves follow its documentation.
- The plastic, cardboard and foam properties and the metal detour loss are assumptions, tested only on UTIL's objects.
- `lps_twr` describes flight: on the ground, the real noise is about 3 cm with almost no outliers. `lps_tdoa`'s noise is also a flight value: UTIL's static recordings are about 25 % quieter.
- `eliko_twr`, `lps_tdoa` and `lps_twr` are for DW1000-based hardware on channel 2 (Loco, Eliko). `dws1000_twr` (DW1000) and `dwm3000evb_twr` (DW3000) cover Qorvo's boards on channel 5, from static LOS data only, and `dwm1001dev_twr` (DW1000) the DWM1001-DEV on channel 5, from static and slow ground-motion LOS data. `dwm1000_twr` (DW1000, channel not stated) covers MILUV's custom boards in flight, with tags on the drones' legs. Other systems need their own calibration.

**In practice:** test estimators with more noise and outliers than the simulation produces, and recalibrate the preset with a LOS distance test and a short flight at the target site.

## Reproducing the results

Each calibrated preset has a folder of numbered scripts under [`tools/calibration/`](../tools/calibration/), named after its system, with a README listing the scripts and every decision; the datasets themselves aren't in the repository (each README says where to get them). The replays and comparisons share the code in [`tools/calibration/plugin_replay/`](../tools/calibration/plugin_replay/): the harness below, `replay.py` and `compare.py`.

### The replay harness

`harness` runs the plugin's real code without Gazebo's simulation loop, on static or moving setups: it builds the entities Gazebo would create (a world, one model and link per transceiver), calls the plugin's `Configure` and then `PreUpdate` at the preset's rate, and prints every measurement the plugin publishes: TWR ranges, or TDOA when the preset sets `uwb_mode: tdoa`. Obstacles come from a world file, so a replay sees the same ones as the demo using that world.

**Building.** It needs the simulator container's Gazebo libraries. From the host, with the container running:

```
bash tools/calibration/plugin_replay/build.sh
```

The binary goes to `tools/calibration/plugin_replay/build/harness` (gitignored). It compiles `uwb_gazebo_plugin/UWBGazeboSystem.cpp` in, with warnings as errors like PX4's build, so rebuild it after any change to the plugin.

**Running**, inside the container:

```
harness <params.txt> <jobs.txt> <seconds>
```

- `params.txt`: the preset as one line of SDF elements, `<key>value</key>...` (booleans as `true`/`false`).
- `jobs.txt`: one job per line, `<setup file> <seed> <label>`. Each job builds a new plugin instance with `<random_seed>` set to the seed.
- Setup file: one transceiver per line, `anchor <id> x y z [bias_cm]` or `tag <id> x y z` (metres). One tag. The optional `bias_cm` is the anchor's fixed offset: the harness sets it on the anchor's link as `<uwb:bias_cm>`, as a world file would, and the plugin then uses it instead of a random pair offset. Instead of `x y z`, `track <file>` moves a transceiver along a recorded path: lines `t x y z` (s, m), interpolated linearly at each update. Lines `t x y z qx qy qz qw` also give the attitude (body to world), interpolated by slerp; every line of a track has it or none does. A line `carrier sx sy sz dx dy dz` mounts the tag on a vehicle body: a box of size `s` (m) centred at `d` from the tag in the body frame, built as the `base_link` of the tag's model, which is what the plugin's body shadow tests. The track's attitude turns it. A line `field_seed <n>` sets the plugin's `noise_field_seed`, so setups of one room share a field. A line `world <file.sdf>` adds that world's models as obstacles, built as Gazebo builds them (model, link and collision entities with their poses, geometry and SDF, so `<uwb:material>` tags apply). Nested models and poses with `relative_to` are refused.
- `seconds`: simulated time per job.
- `HARNESS_VERBOSITY=3` in the environment shows the plugin's messages, such as each link's blocked lengths (default 1: errors only).

Output, on stdout:

- `M <label> <anchor id> <t s> <true distance cm> <range cm>`: one line per published range, with its update's simulation time.
- `D <label> <anchor id> <t s> <true distance cm>`: one line per update whose range was dropped.
- `N <label> <anchor id> <updates> <published>`: per anchor, how many updates ran and how many ranges were published.

In TDOA mode the same lines describe anchor pairs, named `a<A>a<B>` in place of the anchor id and paired as the preset's `tdoa_pairing` sets (see [TDOA measurement](measurement_model.md#tdoa-measurement)): the true and measured values are the TDOA $`d_B - d_A`$ in cm.

The plugin stamps each message with its update's simulation time, so the harness matches ranges and true distances by stamp; in-process delivery is asynchronous. After a job's last update it waits until every update's true distance has arrived, or stops with an error.

**Random offsets are drawn per job.** Each job is a new plugin instance, so with `apply_pair_bias: true` and no `bias_cm`, every setup gets new offsets. To replay a campaign where the same anchors serve every point, draw one offset per anchor and replicate and pass it as `bias_cm` in every setup of that replicate.

### All comparisons at once

[`tools/calibration/ablation/`](../tools/calibration/ablation/) runs every preset's replay and comparison in one go, and each with one model term switched off, and checks each term's effect on metrics named in advance; its README explains the steps.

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
10. P. Torrico Morón, S. Salimpour, L. Fu, X. Yu, J. Peña Queralta, T. Westerlund, "Benchmarking UWB-Based Infrastructure-Free Positioning and Multi-Robot Relative Localization: Dataset and Characterization", *IEEE Sensors Applications Symposium (SAS)*, 2023. Data: https://github.com/TIERS/uwb-relative-localization-dataset
11. M. A. Shalaby, S. S. Ahmed, N. Dahdah, C. C. Cossette, J. Le Ny, J. R. Forbes, "MILUV: A Multi-UAV Indoor Localization dataset with UWB and Vision", *IJRR*, vol. 45, no. 11, 2026. Data: https://doi.org/10.25452/figshare.plus.28386041.v1
12. D. Dardari, A. Conti, U. Ferner, A. Giorgetti, M. Z. Win, "Ranging With Ultrawide Bandwidth Signals in Multipath Environments", *Proc. IEEE*, vol. 97, no. 2, pp. 404-426, 2009. https://doi.org/10.1109/JPROC.2008.2008846
13. B. Alavi, K. Pahlavan, "Modeling of the TOA-based distance measurement error using UWB indoor radio measurements", *IEEE Commun. Lett.*, vol. 10, no. 4, 2006. https://doi.org/10.1109/LCOMM.2006.1613745
14. M. Gudmundson, "Correlation model for shadow fading in mobile radio systems", *Electron. Lett.*, vol. 27, no. 23, pp. 2145-2146, 1991.
15. A. F. Molisch et al., "A Comprehensive Standardized Model for Ultrawideband Propagation Channels", *IEEE Trans. Antennas Propag.*, vol. 54, no. 11, pp. 3151-3166, 2006.
16. M. Zuniga, B. Krishnamachari, "Analyzing the transitional region in low power wireless links", *IEEE SECON*, pp. 517-526, 2004.
