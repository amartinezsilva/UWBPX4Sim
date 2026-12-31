# Auto-tuner: design

Turns a recording of UWB ranges with ground truth into a preset. It estimates each parameter the recording can show, and keeps the value of a preset you choose for the rest, marked as assumed.

First version: TWR, line of sight, CSV input. What is built is described in the [README](README.md).

## Use

```
python3 tools/autotune/autotune.py my_recording/ --base lps_twr --name my_system
```

It writes `my_system.yaml` (a commented preset) and `my_system_report.md` (each value with its interval, the checks, and how well the preset matches held-out data).

`--base` is the preset for your hardware, picked with the [README's guide](../../README.md). The tool doesn't guess it.

## Input

A folder with two CSV files, in seconds and metres:

| File | Columns | Notes |
| --- | --- | --- |
| `ranges.csv` | `t, anchor, tag, range` | One row per range |
| `poses.csv` | `t, id, x, y, z` | Position of each **antenna**, on the same clock. One row for a fixed device, a track for a moving one |

What to record: movement through the space you'll simulate, near and far from the anchors, with **about 30 s standing still**. The longer, the better.

## Steps

**1. Check the recording.** Ground truth errors look just like UWB errors, so these come first:

| Check | How it shows |
| --- | --- |
| Clock offset | The error spread drops when the poses are shifted in time |
| Drifting ground truth | All links of a tag drift together (as in the Eliko run). The robot's own body in the way of several links looks the same |
| Wrong tag antenna position | The error of all links depends on the direction to the anchor. Needs 500 s: on single MILUV flights of about 3 min, 25 to 62 % of good recordings failed it |

A misplaced anchor can't be checked: in real recordings, one link's multipath error follows its direction as much as a 50 cm mistake would.

If a check fails, the tool stops and says why. `--force` continues, and the report says so.

**2. Estimate**, from the error (range minus true distance):

| Parameter | Estimated from | Otherwise |
| --- | --- | --- |
| Fixed offsets, $`b`$ | Each pair's typical error. The preset gets their spread, centred on zero; the mean goes in the report | Few pairs: from the base preset |
| Power bias, $`k_P`$ | Slope of the error against distance loss, within each pair | Too narrow a span of distances: from the base preset |
| Receiver noise, $`\sigma_r`$ | Change between consecutive ranges, standing still | No still period: fitted with the next row, less precisely |
| Multipath error, $`\sigma_{mp}`$, $`\ell_g`$ | How much the error differs between two positions, against how far apart they are | Hardly any movement: from the base preset |
| Undetected path, $`p_{\text{los}}`$, $`m_{\text{los}}`$ | The long tail of the error, fitted together with the multipath error | As above |

Each value gets a 90 % interval, by repeating the fit on resampled stretches of the recording. A term whose effect can't be told from zero is switched off. In the fit, each quantile of the error weighs as much as the share of ranges it stands for, so the few in the tails don't widen the rest.

**3. Check the result.** The preset is replayed through the real plugin on data not used in the fit: the last 30 % of the recording, or another one (`--test`). Its errors are compared with the real ones, next to the base preset's, with the metrics of [validation.md](../../docs/validation.md#metrics).

## Does it work?

**Known values:** the real plugin simulated a tag moving among 8 anchors for 10 min, 30 s of it still. Mean and spread (standard deviation) of 80 recordings each:

| Parameter | `lps_twr`: true | Found | Other values: true | Found |
| --- | ---: | ---: | ---: | ---: |
| $`\sigma_r`$ (cm) | 2.60 | 2.59 ± 0.04 | 4.00 | 3.99 ± 0.07 |
| $`\sigma_{mp}`$ (cm) | 7.04 | 7.10 ± 0.29 | 4.00 | 4.04 ± 0.25 |
| $`\ell_g`$ (m) | 0.65 | 0.62 ± 0.08 | 0.40 | 0.38 ± 0.05 |
| $`p_{\text{los}}`$ | 0.20 | 0.20 ± 0.03 | 0.10 | 0.10 ± 0.01 |
| $`m_{\text{los}}`$ (cm) | 20.0 | 19.5 ± 1.3 | 35.0 | 33.8 ± 1.7 |
| $`k_P`$ (cm/dB) | 0.99 | 0.95 ± 0.31 | 0.50 | 0.49 ± 0.07 |

Of the 90 % intervals, 92 % hold the true value with 10 min (1030 of 1120) and 85 % with 3 min (179 of 210). The power bias's are the least reliable: 76 % with `lps_twr`'s values.

Absent terms are switched off. This is the easy case: perfect ground truth, and data that follows the model exactly.

**Real data:** Pfeiffer et al.'s first six flights, which `lps_twr` was fitted on by hand:

| Parameter | By hand | Tuner [90 % interval] |
| --- | ---: | ---: |
| $`\sigma_r`$ (cm) | 2.60 | 2.60 [2.36, 2.89] |
| $`\sigma_{mp}`$ (cm) | 7.04 | 8.49 [6.87, 9.57] |
| $`\ell_g`$ (m) | 0.65 | 0.51 [0.31, 0.80] |
| $`p_{\text{los}}`$ | 0.20 | 0.28 [0.07, 0.50] |
| $`m_{\text{los}}`$ (cm) | 20.0 | 16.4 [13.7, 19.6] |
| $`k_P`$ (cm/dB) | 0.99 | 1.02 [0.35, 1.67] |
| Offsets (cm) | ±12 | ±11.9 [7.4, 22.9] |

The undetected path comes out more frequent and shorter than by hand. On the six flights neither was fitted on, 20 replays:

| Metric | Real | Tuner | By hand |
| --- | ---: | ---: | ---: |
| Noise W1 (cm) | | 0.61 [0.25, 1.22] | 1.21 [0.78, 2.15] |
| Total error W1 (cm) | | 2.28 [0.95, 6.66] | 2.18 [1.35, 5.45] |
| Noise robust sd (cm) | 10.05 | 10.40 [9.60, 11.98] | 8.74 [7.88, 9.82] |
| Short-term noise (cm) | 2.63 | 3.21 [3.14, 3.41] | 3.06 [2.98, 3.19] |
| Correlation at 0.1 / 0.3 / 1 m | 0.73 / 0.54 / 0.22 | 0.73 / 0.47 / 0.11 | 0.71 / 0.47 / 0.12 |

So the tuner does about as well as the manual calibration.

**MILUV**, one-drone flights, only the links with the drone behind the tag. Two groups of flights (21 and 16 min), each tested with the preset fitted on the other. By hand is `dwm1000_twr`, which was fitted on all of them:

| Metric | Group B: real | Tuner | By hand | Group A: real | Tuner | By hand |
| --- | ---: | ---: | ---: | ---: | ---: | ---: |
| Noise W1 (cm) | | 0.83 [0.65, 1.15] | 1.37 [1.22, 1.68] | | 0.95 [0.78, 1.50] | 1.59 [1.23, 2.28] |
| Total error W1 (cm) | | 2.03 [1.01, 2.91] | 3.78 [1.33, 5.77] | | 1.18 [0.87, 2.31] | 2.20 [1.33, 3.85] |
| Noise robust sd (cm) | 8.64 | 8.54 [8.27, 8.86] | 8.08 [7.80, 8.72] | 7.63 | 8.50 [8.34, 8.71] | 8.01 [7.81, 8.63] |
| Short-term noise (cm) | 3.97 | 4.49 [4.37, 4.62] | 4.29 [4.14, 4.45] | 3.53 | 4.20 [4.06, 4.35] | 3.70 [3.60, 3.93] |
| Tails (%) | 2.6 | 1.4 [0.8, 1.9] | 1.8 [1.2, 2.3] | 2.7 | 2.3 [1.9, 3.4] | 2.4 [2.1, 3.5] |

As good as by hand here too. **Known limit:** the short-term noise comes out 0.5 to 0.7 cm too high on all three tests. The model's multipath error has a single length, and the real one changes over more than one. Fitting the short-term noise better makes the errors alike over too long a distance.

With the links through the drone's body left in, the drift check stops the tool: 40 % of the positions would read as undetected path, instead of 7 to 10 %.

Noise here is around each anchor's median over all flights, not per 0.5 m of distance as in validation.md, so the numbers differ from that page's.

## Tests

1. **Known values** (as above): at least 85 % of the 90 % intervals contain the true value, and absent terms are switched off.
2. **Spoiled recordings:** a clock offset, a drift and a misplaced tag antenna, each added to simulated data, must each trigger their check.
3. **Real data:** Pfeiffer et al.'s flights and MILUV's clear links should give presets that match held-out data as well as the hand-made ones do. Eliko must trigger the drift check. These presets were fitted on the same data, so this tests the tool, not the model.

## Build order

Each step is small enough to review on its own:

1. Read the CSV files and check the recording (test 2)
2. Estimators (test 1)
3. Preset, replay and report
4. Real data (test 3)

Later, in this order: one rosbag as input (you name the topics; it is converted to the two CSV files), TDOA, dropout, shadowing (needs the tag's orientation and the body's size), a button in the GUI.

**Not planned:** materials and metal, which need a map of the obstacles. Those keep the base preset's values.
