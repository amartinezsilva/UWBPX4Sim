# `lps_tdoa` evaluation

Scripts that replay and evaluate the `lps_tdoa` preset (Bitcraze Loco Positioning, DW1000, TDOA, channel 2) on the UTIL dataset (Zhao et al., IJRR 2024; [github.com/utiasDSL/util-uwb-dataset](https://github.com/utiasDSL/util-uwb-dataset)). The preset itself was fitted with earlier scripts that weren't kept; these redo its evaluation with the shared protocol (docs/validation.md, Method).

Extract the dataset's archives (7-Zip) so that `~/datasets/util_uwb/dataset` in the simulator's container holds `identification-dataset`, `flight-dataset/csv-data` and `flight-dataset/survey-results`, or pass the path as the scripts' only argument. Build the replay harness first (`tools/calibration/plugin_replay/build.sh`). Outputs go to `build/` (gitignored) and the figures to `docs/images/`.

| Script | What it does |
| --- | --- |
| `dataset.py` | Loads the static tests (TDOA between anchors 1 and 2, the surveyed tag, the obstacle's markers) and the TDoA2 flights (ring pairs, the Vicon path with the tag's offset and the attitude, the surveyed anchors, speeds), manual flights included |
| `obstacles.py` | Fits boxes to the obstacle corners UTIL surveyed in constellation 4 (trials 2-4); whether a segment crosses a box (`crosses`) and how deep it is in the box's shadow (`edge_detour_cm`); `--update-world <sdf>` rewrites the obstacles of `worlds/util_nlos.sdf` from trial 4 |
| `01_check.py` | Checks the loader against the earlier calibration (static noise and means, material shifts), and measures the static tests' row rate, the flights' rate per pair and the Vicon-TDOA lag |
| `02_replay_static.py` | Replays the 61 static tests, 20 replicates, one offset per anchor across tests, each NLOS test with its obstacle as a box |
| `03_compare_static.py` | The standard comparison, LOS and NLOS, plus the NLOS block against the LOS reference test; saves `docs/images/lps_tdoa_static.png`, `lps_tdoa_static_shift.png` (the shift per material) and `lps_tdoa_static_nlos.png` (Figures 2-4) |
| `04_replay_flights.py` | Replays the 30 flights with the tag following its path (`track`), 20 replicates, one offset per anchor across flights, trials 2-4 with their obstacles |
| `05_compare_flights.py` | The standard comparison per LOS constellation and NLOS trial: 0.5 m segments of each pair's true TDOA as links, whole pairs for the time structure, speeds for the motion block, and the NLOS block per ring pair against trial 1; saves `docs/images/lps_tdoa_flights_los.png` and `lps_tdoa_flights_nlos.png` (Figures 5 and 6) |
| `06_fit_materials.py` | Sweeps the wood rate (as a fraction of ITU's) and the metal detour loss, fitted on the NLOS shift (static furniture and metal, flight trials 2 and 3; trial 4 held out). Rejected: the best values improve the shifts but worsen W1, so the preset is unchanged (see [validation.md](../../../docs/validation.md#loco-positioning-tdoa-preset-lps_tdoa)) |
| `07_metal_leg.py` | Diagnostic: anchor 2's metal-blocked leg in flight trials 3 and 4, real against simulated: distribution, runs beyond 1 m, repeatability by position, dependence on shadow depth (`obstacles.edge_detour_cm`) and speed |
| `08_error_field.py` | Diagnostic on the real flights: whether the slowly varying error follows time or position (per ring pair), its repeatability and spatial correlation, and whether it turns with the tag (manual flights, trial 7, against the automatic flights' map and against each other by yaw difference) |

## Decisions and findings

- **TDOA sign:** the value is $d_B - d_A$ for pair (A, B), as in UTIL's equations, so a blocked anchor B reads positive on (A, B) and negative on (B, C).
- **Static tests:** no timestamps; times are each row's index over the test's minute (32-45 rows per second). Values are quantised to one DW1000 tick (4.692 mm), declared as the resolution. `tdoa21` is `-tdoa12`, so only anchors 1 and 2 are used, in that order.
- **Flights:** TDoA2 pairs the anchors in a ring, so the preset uses `tdoa_pairing: consecutive`, and only the ring's pairs are compared (99.7 % of the values; the rest are stray non-ring pairs). The tag sits at r = (-0.01245, 0.00127, 0.0908) m in the body frame, rotated by Vicon's attitude. The measured Vicon-TDOA lag is 0-30 ms; no shift is applied.
- **Excluded:** the TDoA3 flights, the flights with moving obstacles (constellation 4, trials 5-6), the manual flight (trial 7) and the anAn static tests.
- **Gross outliers:** with obstacles only errors of 3 m or more are excluded (protocol), because the 1-3 m errors behind metal are real NLOS error. The 1 m share is still reported.
- **Obstacles:** boxes fitted to UTIL's surveyed top corners (principal axes, floor to the mean top height). The same boxes are the demo world's, so the replay and the demo see the same obstacles.
- **Packet reception isn't measured:** UTIL doesn't log attempts.
- **Findings:** with the multipath error (66 % of 5.5 cm per leg, 0.65 m), the static noise matches (4.53 cm, real and simulated) and so does the flights' pooled noise (7.06 against 7.10 cm), growing with speed; static tests get their spread between positions (5.1 against 5.7 cm). Known limits: the quiet constellations 1-2 come out too noisy (7.1 against 6.0-6.3 cm), plastic and the cabinet too quiet in static, and the autocorrelation at 0.1 s too strong (0.67 against 0.42). The received-power bias matches (static +1.07, flights +0.92, against +0.99 and +0.95 cm/dB). Flight outlier rates depend on the installation (0.1-5.5 % by constellation, hovering included). Behind obstacles the right pairs shift with the right signs, but wood is over-predicted by about 1.5 times, metal's shift is too large, and metal's intermittent 1-3 m errors (about 4 % in flight) aren't produced.
