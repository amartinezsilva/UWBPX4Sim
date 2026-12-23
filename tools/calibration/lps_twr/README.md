# `lps_twr` evaluation

Scripts that replay and evaluate the `lps_twr` preset (Bitcraze Loco Positioning, DW1000, TWR, channel 2) on the TWR flights of Pfeiffer et al.'s dataset ([doi:10.4121/14827680](https://doi.org/10.4121/14827680), CC0). The preset itself was fitted in November 2026 with scripts that weren't kept; these redo its evaluation with the shared protocol (docs/validation.md, Method). Put `UWB dataset.zip` at `~/datasets/pfeiffer_uwb/uwb_dataset.zip` in the simulator's container, or pass its path; build the replay harness first (`tools/calibration/plugin_replay/build.sh`).

| Script | What it does |
| --- | --- |
| `dataset.py` | Loads the 12 flights: new ranges per anchor, the OptiTrack path on the ranges' clock, the flying part, fitting or held-out |
| `01_check.py` | Reproduces the November calibration: the time lag (205-235 ms, 215 used), ranges per second, per-anchor spread and offsets |
| `02_replay.py` | Replays every flight with the tag following its recorded path (`track`), 20 replicates, one offset per anchor across flights |
| `03_compare.py` | The standard comparison: 0.5 m distance segments as links, whole flights for the time structure, speeds for the motion block; saves `docs/images/lps_twr_flights.png` (Figure 6) |
| `04_error_field.py` | Diagnostic on the real flights: whether the slowly varying error follows time (drift) or position (a field per anchor), by joint time-lag and travel binning, repeatability of cell means between flights and trajectories, and spatial correlation |

## Decisions and findings

- **Lag direction.** A range reaches the log about 215 ms after OptiTrack's sample of the same moment, so the tag's true position for a range logged at t is OptiTrack's at t - 215 ms. (The November notes said "OptiTrack lags UWB", the same effect read from the other side.) Every flight's optimum is at -205 to -235 ms.
- **Reproduced:** ranges per second per anchor 29.5-31.0 (November 30); per-anchor robust sd 7.5-17.4 cm on the fitting flights (November 7.4-18.0); offsets' median -19.3 cm (November's joint fit -22.5 cm, which separated the positive outlier excess).
- **Packet reception isn't measured:** the logs repeat the last range between ranges, so failed attempts can't be counted.
- **Links:** 0.5 m segments of each anchor's true distance (the protocol's definition for moving experiments), so error against L has a range of distances; the autocorrelation uses whole flights, since segments gather separate passes and their mean removal creates spurious negative correlation at long lags.
- **Findings (held-out flights):** the total error distribution is reproduced (W1 1.74 cm, JSD 0.010, p95 33.8 against 33.3 cm). The time structure isn't: real correlation time 0.93 s (autocorrelation 0.79 at 0.1 s), against independent simulated noise; real noise grows with speed (3.4 cm hovering, 8.1 cm above 1 m/s), simulated is flat at 10.3 cm. A correlated error over distance travelled would explain both; to add if other moving data supports it.
