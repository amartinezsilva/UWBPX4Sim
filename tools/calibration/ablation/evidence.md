# Evidence matrix (simplification round, Phase 1)

What each dataset measured about each model term, before any ablation. A term is kept only if it has direct evidence in at least one dataset and a significant effect in the ablation (`targets.yaml`, `summarize.py`); this table is the first half of that test.

Cells:
- **+** measured, supports the term; the preset value comes from it.
- **−** measured, contradicts the term or shows no effect.
- **~** weak: borrowed, confounded, or indirect.
- **·** not testable on this data.

Each cell gives the preset's value in brackets. Sources: [validation.md](../../../docs/validation.md) per preset, and the dataset folders' READMEs and scripts.

Noise is given here as the total $`\sigma_{\min}`$ and the share $`f`$ of its variance that is multipath, as it was fitted. The presets now store the two parts: $`\sigma_r = \sigma_{\min}\sqrt{1-f}`$ (`receiver_noise_stddev_cm`) and $`\sigma_{mp} = \sigma_{\min}\sqrt{f}`$ (`multipath_stddev_cm`).

Datasets:
- **Santa.**: Santamaria, DWS1000 and DWM3000EVB, static LOS, lab and corridor, CIR logged (DW1000).
- **TIERS**: DWM1001-DEV, static and moving, no received power.
- **Pfeif.**: Pfeiffer, Loco TWR flights.
- **UTIL**: Loco TDOA, static LOS and NLOS, and flights.
- **MILUV**: DWM1000 TWR flights, first-path power logged.
- **Eliko**: ground and flight, LiDAR ground truth.

## Link budget and first path

| Term | Santa. | TIERS | Pfeif. | UTIL | MILUV | Eliko | Reading |
| --- | --- | --- | --- | --- | --- | --- | --- |
| Distance loss $`L_d`$, $`n = 2`$ | **+** $`n`$ 1.9-2.2 from received power; corridor 1.5 (guided) | · no power | · | ~ SNR over 0.5-6.5 m | ~ first-path power against $`L`$ (`02_calibration.py`) | · | Structural: every other term reads $`L`$. Keep; not ablated. |
| Noise $`\sigma_{\min}`$ | **+** 2.0 / 3.0 cm | **+** 2.6 | **+** 7.5 (with field) | **+** 5.5 (with field) | **+** 7.0 (with field) | **+** 12 | Measured everywhere. Keep. |
| Noise ramp ($`\sigma_{\max}`$, $`L_{\sigma0}`$, $`L_{\sigma1}`$) | **−** DWS1000 barely grows (3.1 cm beyond 30 dB, 2 links) [3]; ~ DWM3000EVB p90 3 → 5 cm near the limit [6] | **−** flat 1-50 m [2.6] | **−** noise against loss rejected (within-anchor slopes −0.7 to +1.0) | · LOS below 17 dB; ~ behind metal the ramp makes the wide spread [50] | · links end at 9 m [50, as `lps_tdoa`] | ~ datasheet only, 12 → 50 cm at 75 m [50] | No static dataset shows growth in LOS out to 63 m; DWS1000 grows mildly from short range, which the ramp (from 22 dB) didn't follow either. **Dropped** (Phase 3): LOS noise is flat, and the metal spread comes from the hard-NLOS noise. Kept as an option, off in every preset: `snr_noise_loss_db` (SNR-limited growth, doubling every 6 dB, from the time-of-arrival bound), for radios documented to grow. |
| Dropout curve ($`p_{\min}`$, $`L_c`$, $`w`$, $`L_{\max}`$) | **+** reception against $`L`$ measured on both radios; $`L_{\max}`$ from the weakest exchange | ~ floor 2 % to 10 m; the curve is borrowed from DWS1000 | ~ floor not identifiable | · no dropout logged | · not logged | ~ datasheet; driver gaps | Measured only by Santamaria, borrowed elsewhere. Reception against $`L`$ (#15) is testable on Santamaria and TIERS only. |
| Received-power bias $`k_P`$ | **+** DWM3000EVB 0.6; **−** DWS1000 0.04 [0] | **+** 0.94-1.10 [1.0] | **+** 0.99 | **+** 0.98 static, 0.82-0.95 flights | **−** clear links 0.01 [0]; confounded with first-path power | **−** sign flips ground/flight [0] | Supported by 4 systems, absent in 3. APS011 gives the physics. Test: `no_power_bias`. |
| $`k_P`$ on obstacle loss (not only $`L_d`$) | · | · | · | ~ measured SNR drops only 0-4 dB behind obstacles, yet the preset gets the shifts through 9-19 dB × $`k_P`$; blocked legs keep the slope when the bias is fitted per trial | ~ obstacle runs too light | · | Kept (Phase 3): with folding gone it carries the whole static metal shift with the 30 dB detour (−27.9 against −28.1 cm). In flight the real slope behind obstacles disappears (+0.16 cm/dB): a known limit. |
| Reference loss $`L_P`$ | ~ 6 dB (2 m, where offsets were measured) | ~ 6 | ~ 16.6 (mean loss) | · cancels in TDOA [0] | · [0] | · [0] | With $`k_P`$ it sets which loss has zero bias: the loss at which each system's offsets were measured. **Kept** (Phase 3): it differs between systems (0 to 16.6 dB), so users fitting their own offsets need it. |

## NLOS

| Term | Santa. | TIERS | Pfeif. | UTIL | MILUV | Eliko | Reading |
| --- | --- | --- | --- | --- | --- | --- | --- |
| Material losses (ITU rates, `generic`) | · LOS only | · no NLOS | · | **+** 6 obstacle types, static; wood in flights | ~ wood, acrylic, foam shift less than the controls | · | One dataset. Rates are sourced (ITU) except plastic, cardboard and foam (*Assumption*). Test: `no_materials`. |
| Metal detour 30 dB | · | · | · | **+** static shift −28.1 cm real, −27.9 simulated | · no metal | · | One dataset, one cabinet. Refitted from 20 dB with the hard-NLOS noise (Phase 3). Test: `no_metal_detour`. |
| NLOS threshold 3 dB | · | · | · | ~ foam (about 0.2 dB/m) and cardboard (about 1.2 dB/m) stay below it and really don't shift (−0.4, +0.5 cm); plastic (about 5.8 dB/m) is near it (real −3.5 cm) | · | · | Indirect support on UTIL only. **Dropped** (Phase 3) with the folding, which was all it gated. |
| NLOS folding (late, never early) | · | · | · | **+** every blocked shift reads long; real NLOS spread multi-modal (one folded Gaussian can't give it) | ~ shifts within ±3 cm | · | One dataset plus the literature (validation.md, references 12 and 13). **Dropped** (Phase 3): the real blocked errors stay symmetric (quantile skew within 0.05 of zero for every object), folding skewed metal's to −0.20; the shifts come from the power bias. |
| Soft / hard regimes (hard-NLOS noise $`L_h`$, $`L_2`$) | · | · | · | **+** light objects leave the spread unchanged; metal widens it by 1.9 cm | ~ light obstacles only, consistent with soft | · | Its own term since Phase 3: $`\sigma`$ doubles every $`L_2`$ = 29 dB of obstacle loss beyond $`L_h`$ = 4 dB, fitted on UTIL's static objects (metal robust sd 6.8 cm, simulated and real). Test: `flat_nlos_noise`. |
| NLOS dropout (`enable_nlos_dropout`) | · LOS only [true] | · no NLOS [true] | · [false] | **−** blocked links keep 78-99 % of their rate [false] | · [false] | · [true] | Set true only where there's no NLOS data, so switching it off there changes nothing; the one measurement says false. Reverse check on UTIL: no effect. **Dropped** (Phase 3): obstacles never drop measurements. Restored as an option, off in every preset (user, Phase 3): walls can silence links (ITU-R P.2040; Liu et al., ICIEA 2022), but UTIL argues against it for metal (5-7 % kept simulated against 78-99 % real). |
| Dielectric delay | · | · | · | **−** over-predicts the shifts of solid boxes; with real construction it fails on the shelf | · | · | Off in every preset. **Dropped** (Phase 3). |

## Multipath

| Term | Santa. | TIERS | Pfeif. | UTIL | MILUV | Eliko | Reading |
| --- | --- | --- | --- | --- | --- | --- | --- |
| Multipath error share $`f`$ | **+** static: per-position error 8-13 cm, dominates the total; it follows the CIR's first path against peak on both radios, with distance partialled out (gap 1). Field on: spread 0.2-4.3 → 8.9-10.4 cm (real 7.9-12.7), 11 of 22 and 11 of 17 targets better, none worse [0.958, 0.90] | **+** moving: share 0.79-0.90, length 0.62-0.75 m (`10_error_field.py`); static spread already matched by offsets [off] | **+** about 80 %, follows travel not time, repeats between flights [0.88] | **+** about 50 %, a short and a long scale; drawn anew between sessions [0.66] | **+** white part from still-tag noise [0.918]; sim correlation at 0.1 m too high (0.70 vs 0.52) | ~ correlated, but the ground truth's error is slow too; every setting lost noise W1 [off] | Direct evidence in 4 datasets, plus 1 out of sample. Test: `no_noise_field`; reverse (Phase 3): **on** for Santamaria; TIERS's static job has no room (spread matched by offsets). |
| Field length $`\ell_g`$ | · | **+** 0.62-0.75 m | **+** 0.58-0.75 m | ~ two scales; fitting $`f e^{-d/\ell}`$ to the correlation at 0.1, 0.3, 1 m: 0.50-1.05 m | ~ 0.4 fits 0.3 s, not 1 s; same fit: 0.70-1.20 m | · | Already shared (0.65 m everywhere). Keep shared (Phase 3): the 0.10-0.17 m "correlation length" on UTIL and MILUV is the 1/e crossing falling before 0.1 m, since their correlation drops early (lower share), not a shorter field. |
| Pair offsets $`\mathcal{U}(\pm b)`$ | **+** anchors at 2 m, sd 3.1 / 10.9 cm | **+** sd 8.0 | **+** sd 6.9, repeat 0.99 | **+** ±3.6 (flights: 4.5 sd) | **+** radios sd 3.5 / 2.8 | **+** pair medians sd 12.2 | Measured everywhere. Test: `no_pair_offsets`. |
| Noise mean $`\mu`$ | · | · | · | · | · | · | 0 everywhere; redundant with the offsets centred on 0. **Dropped** (Phase 3). |

## Direct path not detected

| Term | Santa. | TIERS | Pfeif. | UTIL | MILUV | Eliko | Reading |
| --- | --- | --- | --- | --- | --- | --- | --- |
| Undetected path, line of sight ($`p_{\text{los}}`$, $`m_{\text{los}}`$) | **−** static tails 2.5-3.6 % beyond 5 sd, with nothing moving; mostly short, from a first path detected early (gap 1) [0] | **−** 2 % long, as often with the pair still, only with something moving nearby [0] | **+** in runs (45 % in runs ≥ 10), repeat in place (+0.87) [0.2, 20] | **+** flights in runs, repeat +0.55; installation-dependent (0.08-5.5 %) [0.05, 25] | ~ borrowed from `lps_twr`, checked on tails; clear-side long readings lock on a stronger, later path, as the shadowed ones do (gap 2) [0.2, 20] | · no evidence [off] | Fitted on 2, borrowed by 1. Where off, the real tails aren't tied to the tag's motion. Test: `no_outlier_zones`. |
| Motion gate | **−** static tails exist | **−** outliers with the pair still | ~ lowered to 2 mm/s, since outliers occur while hovering | **−** ungated zones: static unchanged (48 ties of 48) | ~ 2 mm/s, as `lps_twr` | · | No dataset needs the gate. Ablation: only UTIL flights' still-tail share moves (pooled 0.10 → 1.62 %, real 1.65 %). **Dropped** (Phase 3); the late lock keeps its own motion test, fixed at 2 mm/s (with any motion counted: 0 of 188 targets changed). |
| Shadowing, formerly late lock and carrier shadow ($`k_{\text{sh}}`$, $`m_{\text{sh}}`$) | · no carrier | · | · tag on top | **+** behind metal in flight, about 25 % of samples jump +1.5-2.1 m, in runs, repeat in place; none in the static metal tests [0.035, 100] | **+** drone-side flying links, 7 → 43 % long by distance; the box catches about half. The drone weakens the direct path by 2-4.5 dB, and the long readings lock on a later, stronger path (gap 2) | **−** checked: none (tags under an M210, lines point down) | Two datasets, both in flight only. **Merged** (Phase 3): fires behind a conductor (metal, or a vehicle's body, which adds no loss: 2-4.5 dB measured, below $`L_h`$; charging it as metal gave noise W1 4.6 → 4.1 cm on MILUV, within the replicates' range), no new parameter; behind metal (UTIL flights) noise W1 8.6 → 2.7 cm, tails 1.1 → 7.6 % (real 7.7). Same zone formula as the outliers, with $`p`$ growing with $`L_d`$. Test: `no_late_lock`. |

## Gaps the recorded radio data can still fill

The plugin produces no CIR, so these are evidence, not metrics.

1. **Santamaria CIR, both radios (done; `santamaria_cir.py`, outputs `dws1000/build/cir.txt`, `dwm3000evb/build/cir.txt`).** Indicators from the CIR itself: first path against peak, peak delay, RMS delay spread. Lab and corridor, 239 links (DW1000) and 257 (DW3000).
   - **Per-position error:** it follows the first path against peak in all four (radio, environment) groups, with distance partialled out. Spearman is +0.40 and +0.34 (DW1000 lab, corridor) and +0.28 and +0.26 (DW3000), p ≤ 0.012. Positions whose first path is weaker against the peak read shorter. The three indicators together explain only 10-19 % of the variance beyond distance (corridor DW3000: 0.18 → 0.31 with distance). So it is multipath fixed in space, as the noise field assumes, but these summaries capture a small part of it. That supports the field as a statistical model, and the reverse check on Santamaria.
   - **Tails:** 0.6 % of exchanges lie beyond 5 sd of their own link. This threshold is per link, unlike validation #7's pooled one, hence the smaller share. They are mostly **short** (DW1000: 26 of 31; DW3000: 22 of 37), median −26 cm. They come with a weaker first-path tap (−5.6 and −1.6 dB) and a later peak. On the DW1000, the peak delay grows by +37 cm (median), and that change tracks the error (Spearman −0.75; DW3000 −0.71). So the receiver detected the first path early, about one pulse ahead of the real one. These are outliers with nothing moving, and they read short, which the model can't produce (its outliers are long-only). Whether that's worth a term is a question of size: 0.6 % per link.
   - **Within a link:** the exchange-to-exchange error follows the first path against peak weakly (median Spearman +0.28 and +0.34; p < 0.01 in 10-22 % of links). Most of the white noise isn't explained by the CIR's shape.
2. **MILUV first-path power (done; `miluv/08_first_path.py`, output `miluv/build/08_first_path.txt`).** First-path power plus $`L`$, against each pair's clear flying median; 268 000 flying tag-anchor ranges.
   - **The drone weakens the direct path.** Consider the readings that aren't long, where the receiver timed on the direct path. Their first path is −3.6 dB on lines through the drone and −1.5 dB with the drone in front but the line missing it, against −0.1 dB on the clear side. By elevation, the drop is largest on near-horizontal lines (−4.1 to −4.5 dB through, −3.5 dB in front at −5 to +5 deg), where the long share is highest. On steep lines (+15 to +30 deg) it's −0.8 dB. Lines that miss the box are weakened too, which matches the effect being wider than the box.
   - **Long readings lock on a later, stronger path.** Their reported first-path power is +2.7 to +4.0 dB, in every geometry, clear side included. Error and first-path power correlate (Spearman +0.55 to +0.65). The reported power belongs to whatever path the receiver timed on, so this is consistent with timing on a stronger reflection. By itself it isn't independent evidence.
   - **On the ground:** the body weakens the direct path by about 4 dB (+3.0 against +7.3 dB clear), yet only 1.7 % of readings are long. So weakening alone doesn't make long readings; in flight it does. Rotors, or a changed geometry, aren't separated here.
   - **Reading:** the carrier shadow (now the late lock) is a first-path loss followed by a late lock on another path. That's the same physics as the metal detour on UTIL (first path weakened; jumps of +1.7 m in runs). The clear-side outliers show the same lock signature. A possible merge for Phase 3: one late-lock term whose probability rises with first-path loss (body, metal) on top of a base rate (the zones). It is a hypothesis, to weigh against the ablation.
3. **UTIL `power_dif` (done):** behind metal the shift follows first-path weakness; behind wood it doesn't (a strong first path arrives late).
4. **TIERS and Santamaria multipath error (reverse check, Phase 2):** turn it on with the measured share and see whether the spread between positions (#11) and correlation (#10) improve without a W1 loss.

## How the ablation handles the remaining terms

- **Hard-NLOS noise:** variant `flat_nlos_noise` ($`\sigma`$ stays at $`\sigma_{\min}`$ behind obstacles), on `lps_tdoa` only.
- **Dielectric delay, noise mean:** unused, so there was nothing to ablate. Dropped on the evidence above (Phase 3).
- **Coupled terms** (the metal detour and the hard-NLOS noise; the field and $`\sigma_{\min}`$; the zones and the field): ablated without a refit for significance. A drop or merge candidate is judged again with its coupled parameter refitted (Phase 3).

## Final ablation (Phase 4, commit f1a4a1a)

Each term switched off alone against the baseline, three replicates each (`run.py`, then `summarize.py <variant>`; outputs in `build/<variant>/`). *Worse* and *better* mean the off value lies outside the baseline's 5-95 % band, farther from (or closer to) the real value. Every term passes the significance rule.

| Term | Variant | Worse | Better | Worse in | Reading |
| --- | --- | --- | --- | --- | --- |
| Multipath error | `no_noise_field` | 132 | 64 | Santa. (both radios), Pfeif., UTIL static and flights, MILUV (both presets) | **Keep.** Static noise W1 0.3-1.1 → 1.7-3.5 cm and short-term noise up about 70 % without it. The 64 better are correlation at short lag (41) and the flights' spread between positions and noise W1 (23): in flight the field's share is too high (a known limit, see the field length row). Lowering it (variance kept) was tried on the flight presets and rejected: `dwm1000_twr` 0.918 → 0.75 / 0.60 lowers the correlation but worsens the clear links it was fitted on (robust sd 4.75 → 5.26 / 5.59 cm, real 4.60); `lps_tdoa` 0.66 → 0.58 / 0.50 loses UTIL's static noise (W1 0.28 → 0.41 / 0.70 cm) and the LOS flights' robust sd. The real flight correlation falls at the same rate as the model's but starts lower, as if part of the flight noise decorrelated within 0.1 m: a second, short scale the single field doesn't have. |
| Undetected path, line of sight | `no_outlier_zones` | 84 | 11 | Pfeif., UTIL flights, MILUV (both presets) | **Keep.** Without it the flight tails vanish (Pfeiffer 2.9 → 0.01 %, real 3.7). The 9 better on UTIL are constellation 1, whose real tails are 0.08 %: zones are installation-dependent. |
| Shadowing | `no_late_lock` | 47 | 0 | UTIL flights, MILUV | **Keep.** MILUV p95 58.6 → 30.0 cm (real 74.6), tails 3.1 → 0.5 % (real 6.9). |
| Power bias $`k_P`$ | `no_power_bias` | 26 | 8 | Santa. DWM3000EVB, TIERS, Pfeif., UTIL, MILUV `lps_twr` | **Keep.** Off, the error-against-$`L`$ slope goes to about 0 in five datasets whose real slope is 0.33-1.49 cm/dB; TIERS total W1 2.2 → 9.0 cm. The better ones: MILUV clear links and UTIL NLOS flights, whose real slope is about 0 (known limit), and Santamaria DWM3000EVB total W1 (13.1 → 7.7 cm), where the slope is right but the offsets' centring isn't. |
| Pair offsets | `no_pair_offsets` | 23 | 1 | Santa. DWS1000, TIERS, UTIL flights, MILUV, Eliko | **Keep.** Eliko flight spread between positions 8.5 → 3.3 cm (real 20.1). |
| Materials | `no_materials` | 22 | 3 | UTIL static and flights | **Keep.** One dataset. The 3 better: the wooden shelf and cabinet, whose shifts the ITU wood rate doesn't reach. |
| Metal detour | `no_metal_detour` | 7 | 0 | UTIL static and flights | **Keep.** One dataset, one cabinet. |
| Hard-NLOS noise | `flat_nlos_noise` | 10 | 2 | UTIL static and flights | **Keep.** One dataset. The 2 better are on the wooden shelf. |
