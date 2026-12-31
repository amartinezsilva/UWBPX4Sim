# `dwm3000evb_twr` calibration

Scripts for the `dwm3000evb_twr` preset (Qorvo DWM3000EVB, DW3000-based, TWR, channel 5), from the DW3000 part of Santamaria-Pedrón et al.'s dataset ([Zenodo record 22690295](https://zenodo.org/records/22690295), v1.1, CC BY 4.0). Same data, setup and conventions as [`../dws1000/`](../dws1000/), which explains how to get the dataset and run the scripts in the container; the shared loader is [`../santamaria.py`](../santamaria.py).

The preset was calibrated on 2026-11-18 with scripts that were lost; `dataset.py` recovers their range rebuild unchanged. These scripts redo the parts that changed on 2026-12-18 (see Decisions).

| Script | What it does |
| --- | --- |
| `dataset.py` | Loads every exchange as a rebuilt range (drift-corrected SS-TWR, the logged DS-TWR is corrupted) with its true distance, marking corrupted ones |
| `01_check_rebuild.py` | Reproduces the published numbers: corrupted share, anchor offsets at 2 m, noise within a link |
| `02_dropout.py` | Dropout refit against geometric loss, printed next to the 2026-11-18 values |
| `03_replay.py` | Replays every position through the plugin (shared `../plugin_replay/replay.py`; build the harness first), 20 replicates, one offset per anchor per replicate; output in `build/replay/` |
| `04_compare.py` | Real against simulated (shared `../plugin_replay/compare.py`); saves `docs/images/dw3000_static.png` (Figure 7) |
| `../santamaria_cir.py dw3000` | Evidence, not calibration: CIR indicators (first path against peak, peak delay, RMS delay spread) against the per-position error, the tails and the error within a link. Output: `build/cir.txt` |

## Decisions

- **Rebuilt ranges.** A firmware bug corrupts t3 through t6, so ranges are SS-TWR from t1-t4 with the clock ratio measured from the poll timestamps of the 21 nearest exchanges. Exchanges more than 50 cm short are corrupted (3.8 % in the lab and corridor, almost all in the corridor). 12 malformed log lines are skipped.
- **Refit on 2026-12-18**, for the same method as `dws1000_twr`: dropout against geometric loss (20 log10 d), counting links that received nothing; replay with each anchor keeping one offset at every point. The other parameters are unchanged from 2026-11-18.
- **Dropout:** floor 0.0041 (unchanged), centre 37.5 dB, width 4.33 dB (were 28.0 and 2.8 against measured loss). Real coverage is near 100 % up to 20 m, then a plateau of about 30 % to 60 m along the corridor; a single logistic can't follow both, and the best compromise puts its centre beyond the 35 dB blackout point. Compared with the old values, coverage is much closer beyond 20 m (25-32 m: 64 % against 63 % real, was 34 %) and about as far off at 8-12.6 m (95 % against 99.7 %).
- **Offsets centred on zero** (2026-12-18), like every preset: ±5.4 cm, the 4 anchors' 3.1 cm sd. Their measured mean, -1.2 cm, is removed from the real ranges in `04_compare.py`; the comparison is unchanged, since real and simulated move by the same amount.
