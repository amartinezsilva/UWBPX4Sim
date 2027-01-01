# `dws1000_twr` calibration

Scripts that calibrate the `dws1000_twr` preset (Qorvo DWS1000, DW1000-based, TWR, channel 5) from the DW1000 part of Santamaria-Pedrón et al.'s dataset ([Zenodo record 22690295](https://zenodo.org/records/22690295), v1.1, CC BY 4.0). The data isn't in the repo.

## Running

The scripts need numpy, scipy and matplotlib, which the simulator's container has. Get the dataset's `data.zip` and put it at `~/datasets/santamaria_uwb/data.zip` inside the container (or pass its path as the first argument):

```
docker exec uwbpx4sim mkdir -p /home/jazzy/datasets/santamaria_uwb
docker cp data.zip uwbpx4sim:/home/jazzy/datasets/santamaria_uwb/data.zip
docker exec -w /home/jazzy/ros2_ws/src/UWBPX4Sim/tools/calibration/dws1000 uwbpx4sim python3 01_sanity.py
```

Run the numbered scripts in order; each one prints the values it fits.

| Script | What it does |
| --- | --- |
| `dataset.py` | Loads every exchange as a DS-TWR range with its true distance (shared by the scripts) |
| `01_sanity.py` | Counts, distances and median errors per folder; offsets face to face. No fitting |
| `02_link_budget.py` | Path-loss exponent per environment, the 1 m level and `max_link_loss_db` |
| `03_noise.py` | Noise within each link against geometric loss, per anchor and with and without anchor 2 |
| `04_dropout.py` | Each link's success rate from the round counter; dropout floor and logistic fitted against geometric loss |
| `05_bias_offsets.py` | Received-power bias within anchor per environment; spread of the anchor offsets at 2 m |
| `06_replay.py` | Replays every position through the plugin (shared `../plugin_replay/replay.py`; build the harness first), 20 replicates, one offset per anchor per replicate; output in `build/replay/` |
| `07_compare.py` | Real against simulated (shared `../plugin_replay/compare.py`): W1, noise shape, spread between positions, power bias, face to face, coverage; saves `docs/images/dws1000_static.png` |
| `../santamaria_cir.py dw1000` | Evidence, not calibration: CIR indicators (first path against peak, peak delay, RMS delay spread) against the per-position error, the tails and the error within a link. Output: `build/cir.txt` |

## Decisions

- **Heights:** every transceiver at 1.5 m, as the dataset author states. `anchors.csv` gives lab anchor 2 `1.`, taken as a typo.
- **Received power saturates at short range.** The DW1000's `rx_pwr` estimate is only linear below about -85 dBm; face to face it stays at about -70 dBm from 0.5 to 1.5 m. Power fits use the corridor's first 20 m and face to face from 1.5 m, and the 1 m level is extrapolated from 1.5-4 m.
- **Link budget:** `path_loss_exponent` 2.0, 1 m level about -67.5 dBm, `max_link_loss_db` from the weakest received exchange, as for `dwm3000evb_twr`. First-path power isn't used: its weakest values are fades, not the range limit.
- **Noise from a typical unit.** Anchor 2 is about 3 times noisier than the other three in every environment (5.7-7.2 against 1.6-2.5 cm), with errors uncorrelated from one exchange to the next: a noisier radio, not a drifting clock. The noise is fitted without it; to be stated in the docs. The noise barely grows with loss: 2.0 cm, rising to 3.0 cm where the link closes, from 22 dB.
- **Dropout against geometric loss** (20 log10 d, what the plugin computes), not measured loss: every link counts, including those that received nothing, and since `dwm3000evb_twr` comes from the same lab and corridor, fitting both this way leaves only the hardware to differ. `dwm3000evb_twr`'s dropout was refitted the same way on 2026-12-18 (see `../dwm3000evb/`). The fit gives no floor (the lab lost none of 3680 exchanges, so under about 0.08 % at 95 %), a centre of 25.2 dB (18 m) and a width of 2.14 dB, with the blackout point fixed at `max_link_loss_db`. The corridor's tail is longer than the logistic (20 % received at 25-33 m against 5 %).
- **No received-power bias.** Within each anchor, each link's median error doesn't follow the loss (lab -0.15, corridor +0.02 cm/dB, r under 0.05), unlike `dwm3000evb_twr` (+0.6) and `lps_twr` (+0.99).
- **Offset spread from 4 anchors:** 10.9 cm sd at 2 m, drawn from a uniform of ±18.9 cm. With only 4 radios the sd is uncertain (roughly 0.5-3.5 times at 95 %).
- **Mean offset: zero.** All ranges read about +80 cm long, consistent with antenna delays left at their defaults. The preset doesn't reproduce it, since a user of this hardware would calibrate the antenna delay; it keeps only the spread between anchors. To be stated in the preset's docs entry.
