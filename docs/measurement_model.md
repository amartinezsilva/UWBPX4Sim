# Measurement model

New to UWB? Start with [UWB basics](uwb_basics.md), which explains ranging, TWR and TDoA, and the usual setups.

The `UWBGazeboPlugin` system simulates UWB measurements between anchors and tags with a **link budget**. At every update (`update_rate_hz`, 10 Hz by default) it computes, for each tag-anchor link, the excess loss $`L`$ (in dB) from free-space path loss plus every obstacle the line of sight crosses; $`L`$ sets the noise standard deviation $`\sigma`$ and the dropout probability $`p`$. It then publishes a ground truth and a simulated measurement: one link per TWR range, two links per TDOA value. Because distance and obstacles add up in the same dB budget, their relative influence follows from physical magnitudes: doubling the distance costs 6 dB, a 25 cm interior wall about 8 dB, and a 20 cm concrete wall about 20 dB (at 4 GHz).

Parameters are introduced below as `code` next to the symbol they set; all of them are listed in [Parameter reference](#parameter-reference). They live in a preset under `uwb_gazebo_plugin/presets/` (a plain `key: value` file; keys left out use the compiled-in defaults), which `./setup_simulator.sh` syncs into the plugin's block in PX4's `server.config` on every run -- pick one with `--params <name>`, in the setup GUI's "Plugin Parameters" tab, or from the terminal picker. The six shipped presets, one per system and mode, are `eliko_twr` (Eliko TWR, the default under `-y`), `lps_tdoa` (Bitcraze Loco Positioning TDOA, calibrated from the [UTIL](https://utiasdsl.github.io/util-uwb-dataset/) dataset [1]), `lps_twr` (Loco Positioning TWR, calibrated from flights by Pfeiffer et al. [2]), `dwm3000evb_twr` (Qorvo DWM3000EVB TWR, DW3000-based) and `dws1000_twr` (Qorvo DWS1000 TWR, DW1000-based), both static line of sight only and calibrated from Santamaria-Pedrón et al.'s dataset [9], and `dwm1001dev_twr` (Qorvo DWM1001-DEV TWR, DW1000-based, line of sight, static and slow ground motion only, calibrated from Morón et al.'s dataset [10]); see [Calibration](#calibration). They are read-only from the GUI: tune one and save it under a new name.

## Contents

- [Ranging modes and topics](#ranging-modes-and-topics)
- [Measurement rate](#measurement-rate)
- [Link geometry and budget](#link-geometry-and-budget)
  - [Link geometry](#link-geometry)
  - [Link budget](#link-budget)
- [Noise, dropout and bias](#noise-dropout-and-bias)
  - [Noise standard deviation and dropout probability](#noise-standard-deviation-and-dropout-probability)
  - [Moving outliers](#moving-outliers)
  - [Deterministic bias](#deterministic-bias)
- [TWR measurement](#twr-measurement)
- [TDOA measurement](#tdoa-measurement)
- [Calibration](#calibration)
  - [Eliko TWR preset (`eliko_twr`)](#eliko-twr-preset-eliko_twr)
  - [Loco Positioning TDOA preset (`lps_tdoa`)](#loco-positioning-tdoa-preset-lps_tdoa)
  - [Loco Positioning TWR preset (`lps_twr`)](#loco-positioning-twr-preset-lps_twr)
  - [DWM3000EVB TWR preset (`dwm3000evb_twr`)](#dwm3000evb-twr-preset-dwm3000evb_twr)
  - [DWS1000 TWR preset (`dws1000_twr`)](#dws1000-twr-preset-dws1000_twr)
  - [DWM1001-DEV TWR preset (`dwm1001dev_twr`)](#dwm1001-dev-twr-preset-dwm1001dev_twr)
- [Sim-to-real gap](#sim-to-real-gap)
- [Parameter reference](#parameter-reference)
- [Material table](#material-table)
- [Custom materials](#custom-materials)
- [References](#references)

## Ranging modes and topics

`uwb_mode` selects the ranging scheme for the whole simulation:

- **`twr`** (default) -- one range per anchor-tag pair, published on `<topic>/aItJ` and `<ground_truth_topic>/aItJ` (anchor `I`, tag `J`; defaults `/uwb_gz_simulator/distances[_ground_truth]`). The offboard nodes re-package them into `eliko_messages/DistancesList`, the same format as the real Eliko driver.
- **`tdoa`** -- one difference of distances per anchor against a reference anchor (downlink TDoA, as in Bitcraze's Loco Positioning System), published on `<tdoa_topic>/aIaKtJ` and `<tdoa_ground_truth_topic>/aIaKtJ` (reference `I`, anchor `K`, tag `J`; defaults `/uwb_gz_simulator/tdoa[_ground_truth]`). There's no `eliko_messages` equivalent, so these stay on GZ topics only.

## Measurement rate

`update_rate_hz` sets how often every link is measured, from 1 to 75 Hz (default 10 Hz); values outside are clamped with a warning. Updates follow simulation time on a fixed schedule, so the rate is exact even when it doesn't divide the physics step.

- **Hardware limit:** Eliko tags update at up to 75 Hz [3]. Bitcraze doesn't publish per-mode rates for its Loco Positioning System; one user reports about 62.5 updates per second with TDoA2 and 8 anchors [4].
- **Simulator cost:** the cost per update grows with the number of anchor-tag pairs and obstacles. Results depend on the machine, and PX4 and ROS 2 add their own load.
- **Every link is measured at the same time** at each update. Real systems take turns, so their rate per anchor-tag pair is lower: in UTIL's flights, about 4 measurements per second per pair.

## Link geometry and budget

### Link geometry

For a tag at $`\mathbf{p}_t`$ and an anchor at $`\mathbf{a}`$, the true range is $`d = \lVert \mathbf{p}_t - \mathbf{a} \rVert`$. The segment between them, minus `nlos_endpoint_margin_m` at each end (to ignore the vehicles' own mounts), is intersected with every obstacle -- every world model except `ground_plane` and the UWB-carrying vehicles. Each `<collision>` is intersected exactly, in its own (possibly rotated) frame:

- **Boxes, spheres, ellipsoids, cylinders and capsules** analytically.
- **Meshes** triangle by triangle, so only the length inside material counts: a link through a shelf crosses its boards, not the air between them, and a hollow container counts only its walls. The mesh must be closed (watertight) and consistently oriented. Separate, touching or overlapping parts in one mesh are fine, and so is an inner cavity.
- **Other shapes** (planes, heightmaps, polylines, cones), or a mesh that can't be loaded, make the whole link fall back to its world-axis-aligned bounding box (AABB), which over-estimates the blocked length. The plugin warns once per link.

A mesh can model a hollow object by its actual walls and shelves, but with the current presets, a solid shape is the better model for furniture: the presets were calibrated on solid boxes (see [Static data](#static-data)). Chord lengths are merged per material, so overlapping collisions or links of one wall aren't counted twice:

- $`\ell_m`$ -- chord length through obstacles of material $`m`$. Untagged obstacles are the `generic` material. With `enable_material_attenuation: true`, an obstacle's material comes from a `<uwb:material>` element inside one of its `<collision>`s or its `<model>`, or else from a `__material_<name>` suffix on its link or model name, e.g. `wall_1__material_concrete`. The most specific one wins: collision, link name, model, then model name. `<uwb:material>` is a custom SDF element, so declare its prefix on the root, `<sdf version="1.9" xmlns:uwb="https://github.com/amartinezsilva/UWBPX4Sim">` (SDF's own `<material>` only describes appearance). Names are case-insensitive. The built-in materials are in the [Material table](#material-table). You can add your own, see [Custom materials](#custom-materials). Any other name logs a warning once and counts as `generic`.
- $`\ell_{\text{body}}`$ -- chord length through the vehicles' `base_link`s.

### Link budget

```math
L = \underbrace{10\, n \log_{10} \max(d, 1\,\mathrm{m})}_{L_d} \;+\; \underbrace{\sum_{m} \alpha_m \ell_m \;+\; L_{\text{metal}}\, \mathbf{1}[\ell_{\text{metal}} > 0] \;+\; \min\big(\alpha_{\text{generic}}\, \ell_{\text{body}},\ L_{\text{body}}\big)}_{L_{\text{obs}}}
```

- $`L_d`$ is free-space path loss relative to 1 m, with path-loss exponent $`n`$ = `path_loss_exponent` (2 in free space).
- $`\alpha_m`$ is material $`m`$'s attenuation rate in dB/m at the carrier frequency $`f`$ = `carrier_frequency_ghz`. For ITU-R P.2040 [5] building materials (concrete, plasterboard, wood, glass), with relative permittivity $`\varepsilon_r = a`$ and conductivity $`\sigma_c = c\, f^{d}`$ S/m from that recommendation's Table 3, $`\alpha = 1636\, \sigma_c / \sqrt{\varepsilon_r}`$; for the other dielectrics, $`\alpha = 90.96\, f\, \sqrt{\varepsilon_r}\, \tan\delta`$ from their loss tangent. The resulting rates are in the [Material table](#material-table). For what these parameters mean and how the rate grows with carrier frequency, see [UWB basics: Signals through obstacles](uwb_basics.md#signals-through-obstacles). Built-in materials can't be changed; to use other values, define a [custom material](#custom-materials) under a new name.
- Metal isn't penetrated (see [UWB basics](uwb_basics.md#signals-through-obstacles)): the first path detours around it, costing $`L_{\text{metal}}`$ = `material_metal_detour_loss_db` (20 dB, see the [Material table](#material-table)) once per link however many metal obstacles it crosses.
- The vehicles' own bodies use the generic rate, capped at $`L_{\text{body}}`$ = `body_shadow_max_loss_db` (a partial blockage by a chassis never kills the link on its own).

A link is **NLOS** if $`L_{\text{obs}} \ge`$ `nlos_min_loss_db` (3 dB by default -- about 10 cm of generic wall at 4 GHz), and **LOS** otherwise. The NLOS regimes follow from where the total loss falls in the budget, so they depend on distance as well as on the obstacle:

| Regime | Condition | Effect |
| --- | --- | --- |
| LOS | $`L_{\text{obs}} <`$ `nlos_min_loss_db` | distance only |
| Soft NLOS | NLOS and $`L < L_{\sigma 0}`$ | $`\sigma`$, $`p`$ unchanged; folded (positive) noise and material bias only |
| Hard NLOS | NLOS and $`L_{\sigma 0} \le L < L_{\max}`$ | $`\sigma`$ grows, and $`p`$ too with `enable_nlos_dropout: true` |
| Blackout | $`L \ge L_{\max}`$ | no measurement (with `enable_nlos_dropout: false`, only when distance alone reaches $`L_{\max}`$) |

At the 3.7 m separation of the paper's NLOS experiment, generic walls of 0.25 m, 0.75 m and 1.2 m fall in Soft NLOS, Hard NLOS and Blackout respectively, as in that experiment; the same 0.25 m wall at 20 m is already Hard NLOS. The [Material table](#material-table) lists more examples by material.

## Noise, dropout and bias

### Noise standard deviation and dropout probability

```math
\sigma = \sigma_{\min} \left(\frac{\sigma_{\max}}{\sigma_{\min}}\right)^{\mathrm{clamp}\left(\frac{L - L_{\sigma 0}}{L_{\sigma 1} - L_{\sigma 0}},\ 0,\ 1\right)}
\qquad
p =
\begin{cases}
1 & L \ge L_{\max} \\
1 - (1 - p_{\min}) \left(1 - \dfrac{s(L)}{s(L_{\max})}\right) & \text{otherwise}
\end{cases}
\qquad
s(L) = \frac{1}{1 + e^{-(L - L_c)/w}}
```

- $`\sigma`$ stays at $`\sigma_{\min}`$ = `min_noise_stddev_cm` up to $`L_{\sigma 0}`$ = `noise_start_loss_db`, then grows exponentially in dB (a power law in distance) to $`\sigma_{\max}`$ = `max_noise_stddev_cm` at $`L_{\sigma 1}`$ = `noise_end_loss_db`.
- $`p`$ has two independent causes, and a measurement survives only if it escapes both, which gives the $`(1 - p_{\min})(1 - \dots)`$ product:
  - **Random packet loss:** a fixed probability $`p_{\min}`$ = `min_dropout_probability`, whatever the loss.
  - **Link failure:** as the budget runs out, the signal gets too weak to decode. This follows the S-shaped logistic curve $`s(L)`$: near 0 at low loss, rising steeply, then flattening towards 1. $`L_c`$ = `dropout_center_loss_db` sets *where* the rise happens: it's the centre of the S, where $`s`$ = 0.5. $`w`$ = `dropout_width_db` sets *how abrupt* it is: most of the rise happens within $`\pm 2w`$ of $`L_c`$ (about $`\pm 3`$ dB in the presets).
  - **Closing the link:** at $`L_{\max}`$ = `max_link_loss_db` the link is closed, but the S alone would only have reached 0.81 there. Dividing by $`s(L_{\max})`$ stretches it to reach exactly 1, so $`p`$ rises into blackout without a jump. In our preset, p=0.63 at $`L_c`$ (35.5 dB, 60 m) and 0.5 at about 34.9 dB (56 m).
- With `enable_nlos_dropout: false`, dropout uses $`L_d`$ only (obstacles don't drop measurements); noise still uses the full $`L`$.

Figure 1 shows both curves.

![Noise standard deviation and dropout probability against the link budget](images/link_budget_curves.png)

*Figure 1: Noise standard deviation and dropout probability against the link budget, with the `eliko_twr` values. In all presets $`L_{\sigma 1}`$ and $`L_{\max}`$ are the same, so $`\sigma`$ reaches $`\sigma_{\max}`$ just as the link closes.*

### Moving outliers

While either end of a link moves faster than `moving_outlier_min_speed_mps` (default 10 cm/s, 1 cm per update at 10 Hz), that link independently reads long with probability $`p_o`$ = `moving_outlier_probability`, by an exponentially distributed excess of mean $`m_o`$ = `moving_outlier_mean_cm`. In the measurement equations below this is the term

```math
o = B\,X, \qquad B \sim \mathrm{Bernoulli}(p_o) \text{ while moving (otherwise } B = 0\text{)}, \qquad X \sim \mathrm{Exp}(\text{mean } m_o),
```

drawn independently for every link and update. A link with both ends still is never affected, because UTIL's static recordings have almost no such samples while its flights do. UTIL's anchors never move. In the LPS TWR flights, outliers also occur while hovering, so `lps_twr` lowers the threshold to 2 mm/s: in PX4 SITL that counts a hovering drone (2-41 mm/s) as moving and a parked robot (at most 1 mm/s) as still. Off by default ($`p_o = 0`$). Please note this is an empirical term: it reproduces the error distribution, but the physical cause isn't established.

### Deterministic bias

Each link also carries a deterministic range bias $`\beta`$ from two sources:

```math
\beta = \underbrace{\sum_{m \neq \text{metal}} \ell_m \left(\sqrt{\varepsilon_{r,m}} - 1\right)}_{\text{dielectric delay}} + \underbrace{k_P \left(L - L_P\right)}_{\text{received power}}
```

- **Dielectric delay** -- a dielectric slows the signal to $`c/\sqrt{\varepsilon_r}`$ ($`\varepsilon_{r,m}`$, values in the [Material table](#material-table), or `material_<name>_permittivity` for a [custom material](#custom-materials)). **Off by default** (`enable_dielectric_delay: false`): it holds for solid slabs, but on UTIL's NLOS data, where the obstacles are mostly-hollow objects represented as solid boxes, it over-predicts their shifts. `generic` has $`\varepsilon_r = 1`$ (no delay) even when enabled, since an untagged obstacle's real material is unknown.
- **Received power** -- the DW1000 timestamps weaker signals later, so they read longer (Decawave APS011 [6], Section 3 and Table 2). This is modelled as linear in the loss: $`k_P (L - L_P)`$, with $`k_P`$ = `power_bias_cm_per_db` and $`L_P`$ = `power_bias_ref_loss_db` (in TDOA, $`L_P`$ cancels between the two legs). It's 0 unless a preset sets it: `lps_tdoa` fits 0.98 cm/dB on UTIL's LOS distance test and `lps_twr` 0.99. APS011's curve saturates, so the linear form holds only over the fitted range (1-6.5 m).
- **Metal has no bias parameter of its own.** Its 20 dB detour loss already produces a received-power bias, and NLOS folding adds the rest: on UTIL's data, this reproduces metal's shift (-34.2 cm predicted vs -35.2 cm real).

## TWR measurement

For anchor $`j`$ and tag $`t`$, the ground truth $`d_{jt}`$ is always published. With probability $`p`$ no simulated range is published that cycle; otherwise

```math
\tilde r_{jt} = \max\left(0,\ d_{jt} + \tilde n + o + \beta + b_{jt}\right), \qquad
n \sim \mathcal{N}(\mu, \sigma^2), \qquad
\tilde n =
\begin{cases}
-n & \text{NLOS and } n < 0 \\
n & \text{otherwise}
\end{cases}
```

- $`\mu`$ = `gaussian_noise_mean_cm`.
- $`o`$ is the moving-outlier excess ([Moving outliers](#moving-outliers)), added after the NLOS folding.
- $`b_{jt}`$ is the pair's fixed offset. If the anchor or the tag has one set (`bias_cm` in the layout, see [Layout files](advanced_setup.md#layout-files)), $`b_{jt}`$ is the sum of the two, a missing one counting as 0, since a real TWR offset is both antenna delays together. Otherwise $`b_{jt} \sim \mathcal{U}(b_{\min}, b_{\max})`$, with $`b_{\min}, b_{\max}`$ = `bias_min_cm`, `bias_max_cm`, is drawn once per pair and kept for the whole run when `apply_pair_bias` is on (0 otherwise). Set offsets always apply. **Every preset centres $`b_{\min}, b_{\max}`$ on zero**: it models a system whose antenna delays have been calibrated, which takes one line-of-sight measurement at a known distance. What a preset keeps is the spread of offsets between units, which one common antenna delay can't remove. Each preset's measured mean is given in its [Calibration](#calibration) section; to simulate uncalibrated hardware, shift both bounds by it.
- Folding $`n`$ in NLOS models the first path arriving late, never early: for $`\mu = 0`$ it adds a mean of $`\sigma\sqrt{2/\pi} \approx 0.8\sigma`$ on top of the deterministic $`\beta`$.

**An alternative: Pfeiffer et al.'s model.** For the Loco TWR flights used by `lps_twr`, Pfeiffer et al. [2] model the range error $`e`$ as a mixture, without distance dependence or anchor offsets:

```math
e \sim \frac{1}{1+s}\,\mathcal{N}(\mu_g, \sigma_g^2) + \frac{s}{1+s}\,\Gamma(k, \lambda)
```

with $`\mu_g = \sigma_g = 10`$ cm, $`s = 0.2`$, $`k = 2`$ and $`\lambda = 3.5`$ m⁻¹. Its Gamma term plays the role of our exponential excess. On the same flights, our model is the only one of the two that reproduces each anchor's persistent offset, and it fits the noise around each anchor's median better (see [Loco Positioning TWR preset](#loco-positioning-twr-preset-lps_twr)).

## TDOA measurement

The reference anchor $`i`$ is the one with the lowest numeric id. Each leg $`k`$ (tag to anchor $`k`$) is evaluated as a link of its own, with error

```math
e_k = \tilde n_k + o_k + \beta_k + b_k
```

($`\tilde n_k`$ folded in NLOS and $`o_k`$ the leg's moving-outlier excess, as above; $`b_k`$ is anchor $`k`$'s offset if set in the layout, otherwise drawn once per anchor from $`\mathcal{U}(b_{\min}, b_{\max})`$ when `apply_pair_bias` is on. The tag's offset cancels in the difference.). For every other anchor $`j`$, the ground truth ([1], Eq. 1) and the measurement are

```math
d_{ij} = \lVert \mathbf{p}_t - \mathbf{a}_j \rVert - \lVert \mathbf{p}_t - \mathbf{a}_i \rVert, \qquad
\tilde d_{ij} = d_{ij} + e_j - e_i .
```

- **The reference leg is shared.** $`e_i`$ is drawn once per tag per cycle and enters every $`\tilde d_{ij}`$ of that tag. If the reference leg drops out (probability $`p_i`$), all of that tag's TDOA values are lost that cycle; otherwise each $`\tilde d_{ij}`$ is additionally lost with probability $`p_j`$. Marginally, $`P(\text{lost}) = 1 - (1 - p_i)(1 - p_j)`$.
- **Errors are correlated across pairs**, as on real TDOA hardware: $`\mathrm{Cov}(\tilde d_{ij}, \tilde d_{ik}) = \mathrm{Var}(e_i)`$, a correlation of 0.5 when all legs have equal $`\sigma`$.
- **NLOS errors keep their sign.** NLOS on anchor $`j`$'s leg pushes $`\tilde d_{ij}`$ up; NLOS on the reference leg pulls *every* $`\tilde d_{ij}`$ of that tag down.
- $`\mu`$ and the tag's own antenna delay cancel in the difference, which is why the persistent bias is per anchor ($`b_j - b_i`$), not per pair.
- For LOS legs, $`\mathrm{Var}(\tilde d_{ij}) = \sigma_i^2 + \sigma_j^2`$, which is why `lps_tdoa` derives its per-link $`\sigma`$ as the measured TDOA spread divided by $`\sqrt{2}`$. Both modes share the same per-link model, but its values can differ between modes on the same hardware: on one Loco Positioning installation, TDOA legs were noisier than TWR ranges (see [A second installation](#a-second-installation)), so each mode has its own preset.

## Calibration

Each preset is checked against real data with the Wasserstein-1 distance (W1, in cm; lower is better) between real and simulated errors. *Raw* compares the errors as they are; *centred* first removes each anchor's (TWR) or anchor pair's (TDOA) median, leaving the noise shape.

In every preset's table, values marked *Assumption* aren't measured on that system's data: they're borrowed from another preset or a datasheet, or are defaults, and the Origin column says which. The preset files mark the same values `ASSUMPTION`.

### Eliko TWR preset (`eliko_twr`)

Calibrated from the Eliko dataset [8]: two anchors on a UGV ranging to two tags on a DJI Matrice M210, in LOS, with the robots less than 10 m apart. Its range errors, as characterised in [7] (Table I):

| Anchor / tag | Mean error (cm) | $`\sigma`$ (cm) | RMSE (cm) |
| --- | ---: | ---: | ---: |
| 1 / 1 | 8.69 | 12.55 | 15.08 |
| 1 / 2 | -9.51 | 11.63 | 14.94 |
| 2 / 1 | -0.04 | 9.00 | 8.84 |
| 2 / 2 | -6.83 | 10.93 | 12.78 |

The spread is just under 12 cm while moving and the mean error averages -1.9 cm, so the preset uses $`\sigma`$ = 12 cm and no bias; individual pairs are offset by up to about 10 cm, which it doesn't reproduce. Beyond the data's 10 m, it follows Eliko's documentation as used in [7] (*Assumption*): noise rising to 50 cm at 75 m, dropout from 2 % at 10 m to 90 % at 70 m, and no measurement beyond 75 m (Figure 1). The dataset has no NLOS data, so obstacles use `lps_tdoa`'s material values (*Assumption*): treat Eliko NLOS results as uncalibrated.

### Loco Positioning TDOA preset (`lps_tdoa`)

Calibrated on the [UTIL](https://utiasdsl.github.io/util-uwb-dataset/) dataset's static recordings [1], and validated on its flights run through the full pipeline (PX4 SITL, Gazebo, ROS 2, offboard control).

| Parameter | Value | Origin |
| --- | --- | --- |
| `min_noise_stddev_cm` | 4.0 | LOS TDOA spread divided by $`\sqrt 2`$ |
| `power_bias_cm_per_db` | 0.98 | Fitted on the LOS distance test |
| `bias_min_cm`, `bias_max_cm` | -3.6, 3.6 | Scatter of the distance test's offsets |
| `material_metal_detour_loss_db` | 20 | Reproduces the static metal shift; *Assumption:* not from a standard, tested only on UTIL's objects |
| Plastic, cardboard and foam properties | built in | *Assumption:* not from a standard, tested only on UTIL's objects |
| Link budget and long-range shape | as `eliko_twr` | *Assumption:* UTIL's data covers 0.5-6.5 m only |
| `enable_dielectric_delay` | `false` | Over-predicted the static NLOS shifts |
| `enable_nlos_dropout` | `false` | Blocked links keep 78-99 % of their sample rate in flight |
| `moving_outlier_probability`, `moving_outlier_mean_cm` | 0.05, 25 | Fitted on the flights, checked on held-out ones |

| Data | W1 raw | W1 centred |
| --- | ---: | ---: |
| Static, LOS | 2.2-5.8 | 0.6-1.2 |
| Static, obstacle on the tag link | 1.3-9.3 | -- |
| Flight, LOS | 3.07 | 1.75 |
| Flight, NLOS | 7.89 | 11.38 |

The simulation reproduces the noise, the received-power bias and the size of obstacle effects in static data, and LOS flights well. NLOS flights match in shape but less in size.

#### Static data

In LOS, the noise matches at every distance, at about 5-6 cm, and the simulated means follow the real drift from about +8 cm at 1 m to -6 cm at 6.5 m (Figure 2, left). With an obstacle on the anchor-tag line (Figure 2, right), the simulation reproduces how much each material shifts the error, relative to LOS. The preset's results use each obstacle as a solid box; the last column is a tested alternative, explained below:

| Obstacle | Real shift (cm) | Simulated, solid box (preset) | Simulated, real construction + dielectric delay |
| --- | ---: | ---: | ---: |
| Cardboard | +0.5 | -1.0 | +0.4 |
| Foam | -0.4 | 0.0 | +0.4 |
| Plastic | -3.5 | -7.2 | -3.4 |
| Wooden cabinet | -9.4 | -13.7 | -4.1 |
| Wooden shelf | -16.8 | -16.6 | -13.1 |
| Metal | -35.2 | -34.1 | -33.9 |

<p align="center">
  <img src="images/static_spread_vs_distance.png" alt="Static LOS spread against distance" width="49%">
  <img src="images/static_material_shift.png" alt="Static NLOS shift by material" width="49%">
</p>

*Figure 2: Static data. Left: LOS spread against distance. Right: error shift by material, with the obstacle on the anchor-tag line (anTag).*

Heavier obstacles shift the error more, in reality and in the simulation. With solid boxes, the hollow objects (the plastic containers and the wooden cabinet) are over-predicted by about 4 cm.

**Real construction (tested, not the default).** The objects were also modelled by their construction, as closed meshes: thin cardboard and plastic walls, the bookshelf's panels and boards, the cabinet's panels and drawers. Their dimensions come from UTIL's obstacle markers, and their construction from the dataset paper's photo, fixed before any run.

- **With the preset as it is**, the shifts mostly vanish (shelf -5.8 cm, cabinet -1.2 cm), because the shift comes from the obstacle's loss, and a few thin boards lose little. That loss is realistic: UTIL's measured SNR drops by only 0-4 dB behind every obstacle, while solid boxes predict 9-19 dB for the furniture. Solid boxes get the shift about right by over-predicting the loss.
- **With the [dielectric delay](#deterministic-bias) on as well**, the last column, the error distributions match better overall: summed W1 25.9 → 19.2 cm, and plastic and cardboard come out almost exact. The shelf gets slightly worse (W1 2.1 → 3.3 cm), and so does foam (1.11 → 1.25 cm). Placement by placement, solid boxes still follow the real variation better (RMS 5.9 against 10.3 cm over the plastic, shelf and cabinet placements).

The preset keeps solid boxes and the delay off for now.

#### Flight data

Flights reproduce UTIL's paths with a median tracking error of 3-7 cm, with the anchors at their surveyed positions. About 0.7 % of the real samples are corrupted (errors of up to 120 m) and were excluded.

**LOS** (Figure 3):

![LOS flights: noise shape and received-power bias](images/flights_los.png)

*Figure 3: LOS flights. Left: noise shape, with each anchor pair's median removed. Right: received-power bias. $`L_B - L_A`$ is how much weaker anchor B's signal is than anchor A's from distance alone ($`L = 20 \log_{10} d`$), and the y axis is the TDOA error; each pair's mean is removed from both axes, leaving only the changes as the tag moves. Samples more than 30 cm from the pair's median are excluded, dots are binned averages, and the slope estimates $`k_P`$.*

- **The noise shape and the received-power bias carry over from the static data** (0.77 cm/dB real against 0.94 simulated).
- **Moving tags have outliers that static ones don't** (1-10 % of flight samples more than 30 cm from the pair's median). The moving-outlier term captures them: W1 raw drops from 5.20 to 3.07 cm.
- **Some anchors are noisier, and offsets are larger in flight** (about 4.5 cm against 2.1 cm simulated). Both depend on the installation and aren't modelled (see [Sim-to-real gap](#sim-to-real-gap)).

**NLOS**, with one metal and three wooden boxes (Figure 4). The layout [`config/demo_util_nlos.yaml`](../config/demo_util_nlos.yaml) reproduces one of these flights as a ready-made demo:

| Link | Robust std, real / sim | Outliers, real / sim |
| --- | --- | --- |
| Unblocked | 13.3 / 7.3 cm | 10.4 / 3.0 % |
| Wood | 12.2 / 6.7 cm | 8.6 / 2.9 % |
| Metal | 34.7 / 29.3 cm | 41.9 / 27.8 % |

![NLOS flights: noise shape and received-power bias](images/flights_nlos.png)

*Figure 4: NLOS flights. Panels as in Figure 3, with the real data also shown after removing the direction-dependent anchor bias (green).*

- **Metal is right in sign and scatter, but too large:** a blocked leg reads 28 cm long in reality and 58 cm in the simulation.
- **Obstacles don't stop measurements**, and wood adds bias but no measurable scatter, in reality and in the simulation.
- **A direction-dependent anchor bias hides the received-power bias:** removing it raises the real slope from 0.04 to 0.61 cm/dB, against 0.98 simulated.
- **Overall noise is about twice the simulation's**, even on unblocked links. It comes from this installation's ceiling anchors, not from the obstacles (see [Sim-to-real gap](#sim-to-real-gap)).

**With measured anchor offsets.** Setting each anchor's offset as `bias_cm`, measured on other trials of the same installation, cuts W1 raw by about a third (to 2.50 cm in LOS and 8.10 cm in NLOS, on flights replayed along their recorded paths), with the noise shape unchanged.

#### A second installation

Pfeiffer et al.'s TDoA flights [2] (a Crazyflie with the same hardware, in another arena, all 28 anchor pairs) test `lps_tdoa` on a different installation. Its noise is about three times higher than the preset's (robust std 21.3 against 6.5 cm; W1 centred 14.4 cm). The excess comes from specific low anchors, the same ones that are noisy in that arena's TWR flights, so it belongs to the installation rather than to the system or mode. The preset keeps UTIL's values, which cover more data and installations.

**To simulate a noisier installation**, start from `lps_tdoa` and set the values fitted on these flights:

| Parameter | Value |
| --- | --- |
| `min_noise_stddev_cm` | 8.9 |
| `moving_outlier_probability`, `moving_outlier_mean_cm` | 0.45, 22.7 |
| `moving_outlier_min_speed_mps` | 0.002 |
| `power_bias_cm_per_db` | 1.27 |
| `bias_min_cm`, `bias_max_cm` | -14.0, 14.0 |
| `update_rate_hz` | 5 |

With them, the plugin reproduces held-out flights (Figure 5): W1 is 1.59 cm centred, and the received-power bias is 0.75 cm/dB real against 0.72 simulated.

![Loco Positioning TDOA flights: noise shape and received-power bias](images/lps_tdoa_flights.png)

*Figure 5: Held-out flights of the second installation, replayed through the plugin with the values above. Panels as in Figure 3. With noise this wide, the 30 cm trimming flattens both slopes (the fitted 1.27 cm/dB shows as 0.72).*

**Alternatives considered.** This installation's TWR calibration (`lps_twr`) run in TDOA mode is 25 % too narrow, because TDOA legs have more outliers than TWR ranges, so each mode needs its own values. Adding a TDOA-only Gaussian to it fits worse than refitting the legs (W1 centred 2.92 against 1.56 cm). Pfeiffer et al.'s own TDoA model, an equal mix of Gaussian and Cauchy errors of scale 30 cm, has far too heavy tails (W1 centred 120 cm). Two data defects were excluded: a pair reading a constant 2.3 m short, and 1.25 % of values off by more than 3 m.

### Loco Positioning TWR preset (`lps_twr`)

Calibrated from the TWR flights of Pfeiffer et al.'s dataset [2]: a Crazyflie 2.1 ranging to 8 anchors in LOS, with OptiTrack ground truth. One flight of each of the 6 trajectories was used for fitting, and the other six for validation.

| Parameter | Value | Origin |
| --- | --- | --- |
| `update_rate_hz` | 30 | Measured ranges per second per anchor |
| `min_noise_stddev_cm` | 8.3 | Fitted jointly with the outliers and anchor offsets |
| `moving_outlier_probability`, `moving_outlier_mean_cm` | 0.35, 14.7 | Same fit |
| `moving_outlier_min_speed_mps` | 0.002 | Outliers also occur while hovering |
| `power_bias_cm_per_db`, `power_bias_ref_loss_db` | 0.99, 16.6 | Same fit; $`L_P`$ is the flights' mean loss (6.8 m) |
| `apply_pair_bias`, `bias_min_cm`, `bias_max_cm` | `true`, -12.0, 12.0 | The 8 anchors' offsets: 6.9 cm sd, mean (-22.5 cm) removed |
| Long-range shape, dropout floor, obstacles, materials | as `lps_tdoa` | *Assumption:* not covered by these flights |

The held-out flights were replayed through the plugin along their recorded paths, with the offsets' measured mean still in place: W1 is 3.86 cm raw and 0.96 cm centred, against 1.06 cm raw between two real flights of the same trajectory (Figure 6).

![Loco Positioning TWR flights: noise shape and received-power bias](images/lps_twr_flights.png)

*Figure 6: Held-out Loco TWR flights replayed through the plugin. Panels as in Figure 3, per anchor instead of per anchor pair: the right panel plots the TWR error against $`L = 20 \log_{10} d`$.*

- **TWR reads short:** anchor offsets average -22.5 cm and repeat between flights (correlation 0.99). Like every preset, `lps_twr` removes this mean and keeps the spread. TDOA cancels a common offset, which is why UTIL needed none.
- **The received-power bias matches UTIL's:** 0.99 cm/dB fitted here, 0.98 on UTIL, on the same radio (0.72 real against 0.92 simulated in Figure 6).
- **Outliers come with flying, not with speed:** they're as frequent while hovering (4.1 % beyond 30 cm) as while moving, and rare on the ground (0.6 %). The 2 mm/s threshold counts a hovering SITL drone as moving (see [Moving outliers](#moving-outliers)).
- **The noise shape matches**, with a slightly wider simulated core (robust std 10.8 against 9.4 cm).

**With measured anchor offsets** (`bias_cm`, from the training flights), W1 raw drops from 3.86 to 2.44 cm and the error per anchor halves. The rest of the gap is what isn't modelled per anchor (see [Sim-to-real gap](#sim-to-real-gap)).

**Alternatives considered.** Pfeiffer et al.'s mixture model (see [TWR measurement](#twr-measurement)) doesn't fit these flights as published (W1 raw 35 cm): it's centred at +10 cm while the ranges read 19.5 cm short. Refitted, it performs like ours without anchor offsets, and only the per-anchor offsets reproduce the noise around each anchor (W1 centred 1.40 against 2.38 cm). A gamma-shaped excess, noise growing with distance, and a per-anchor spread of noise levels didn't improve the held-out fit, so none was added.

### DWM3000EVB TWR preset (`dwm3000evb_twr`)

**A static, line-of-sight calibration only.** Every recording had the tag and the anchors standing still, with nothing on the anchor-tag line, so nothing in this preset is calibrated for moving robots or for obstacles.

Calibrated from Santamaria-Pedrón et al.'s dataset [9]: Qorvo DWM3000EVB modules (DW3000, integrated antennas) on tripods at 1.5 m, on channel 5 (6.5 GHz), 64 MHz PRF, 128-symbol preamble, 6.8 Mbps, at the EU's maximum transmit power. It covers face-to-face ranging at 0.5-5 m, an office lab (46 points, 4 anchors, up to 10 m, cabinets near two anchors) and a 60 m corridor (47 points).

**Recovered ranges.** A firmware bug corrupts the low byte of the anchor's last timestamp ($`t_6`$), so the logged DS-TWR ranges are 17-25 cm noisy. The other timestamps are intact, so the ranges were rebuilt as SS-TWR from $`t_1`$ to $`t_4`$, with the clock drift measured from the poll timestamps of many exchanges instead of from the third message (see [SS-TWR and DS-TWR](uwb_basics.md#single-sided-and-double-sided-twr)). On the DW1000 data recorded alongside, which has clean DS-TWR, this rebuild matches DS-TWR within 0.05 cm per link (0.7 cm sd over 246 links), with about 0.5 cm more noise. 3.8 % of the DW3000 exchanges read metres too short, which is physically impossible, so they were excluded as corrupted. The scripts are in [`tools/calibration/dwm3000evb/`](../tools/calibration/dwm3000evb/).

| Parameter | Value | Origin |
| --- | --- | --- |
| `carrier_frequency_ghz` | 6.5 | Channel 5 |
| `path_loss_exponent` | 2.0 | Received power falls with $`n`$ = 1.9-2.2 (lab, first 20 m of the corridor, face to face) |
| `max_link_loss_db` | 35 | Weakest received exchange: -96 dBm, 35 dB below the 1 m level |
| `min_noise_stddev_cm` | 3.0 | Noise within a link: 2-3 cm in the surveys, 3-5 cm face to face |
| `max_noise_stddev_cm`, `noise_start_loss_db`, `noise_end_loss_db` | 6, 22, 35 | The noise barely grows: its 90th percentile rises from 3 to about 5 cm near the limit |
| `min_dropout_probability`, `dropout_center_loss_db`, `dropout_width_db` | 0.0041, 37.5, 4.33 | Each link's success rate against $`L = 20 \log_{10} d`$ (lab and corridor). Coverage is near 100 % up to 20 m, then a plateau of about 30 % to 60 m along the corridor: the best compromise puts the centre beyond the blackout point |
| `power_bias_cm_per_db`, `power_bias_ref_loss_db` | 0.6, 6.0 | Mean of the slopes within each environment; $`L_P`$ is 2 m, where the anchor offsets were measured |
| `apply_pair_bias`, `bias_min_cm`, `bias_max_cm` | `true`, -5.4, 5.4 | The 4 anchors' offsets at 2 m: 3.1 cm sd, mean (-1.2 cm) removed |
| `update_rate_hz`, outliers, obstacles, materials | 10, none, as `lps_tdoa` at 6.5 GHz | *Assumption:* not covered by the data (default rate; no motion; obstacles and materials from `lps_tdoa`) |

The same geometry was replayed through the plugin (all points, 20 replicates, each anchor keeping one offset at every point, as in the campaign): W1 is 13.5 cm raw, 7.6 cm centred, and 1.06 cm for the noise around each link's median (Figure 7).

![DW3000 static data: noise shape, received-power bias and coverage](images/dw3000_static.png)

*Figure 7: DW3000 static data against the plugin. Left: error with each link's median removed. Centre: each link's median error against $`L = 20 \log_{10} d`$, both with the anchor's mean removed. Right: share of ranges received against distance.*

- **The noise shape matches**, with a slightly wider simulated core (robust std 3.1 against 2.2 cm). Like the DW1000 in the same campaign, the noise doesn't grow before links start dropping.
- **The received-power bias matches:** 0.68 cm/dB real against 0.60 simulated, within each anchor.
- **Offsets are small:** the DW3000's antenna delays were calibrated, so the anchors read within a few cm (-1.2 cm mean), unlike `lps_twr`'s -22.5 cm and `dws1000_twr`'s +81 cm.
- **A persistent error per position isn't modelled:** link medians spread by 7.9 cm (lab) and 12.7 cm (corridor) around each anchor's, against 2.0 and 4.2 cm simulated, which come from the received-power bias alone. It dominates the centred W1. The lab also reads about 13 cm shorter than the corridor at similar losses.
- **Coverage matches up to 30 m** (lab 97.2-98.9 % simulated against 99.5-99.7 % real; corridor 20-30 m 74 % against 68 %), but the real corridor carries the signal farther, because it guides it: power falls with $`n \approx`$ 1.5 there, and about 30 % of ranges still arrive from 30 to 60 m. The dropout curve compromises: 47 % simulated against 28 % real at 30-45 m, and 9 % against 35 % beyond 45 m. The preset describes free-space propagation.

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
| `min_noise_stddev_cm` | 2.0 | Noise within a link, three of the four anchors: 1.6-2.3 cm at every loss |
| `max_noise_stddev_cm`, `noise_start_loss_db`, `noise_end_loss_db` | 3, 22, 30.5 | The noise barely grows: 3.1 cm beyond 30 dB (2 links) |
| `min_dropout_probability`, `dropout_center_loss_db`, `dropout_width_db` | 0, 25.2, 2.14 | Each link's success rate against $`L = 20 \log_{10} d`$ (lab and corridor). No floor: the lab lost none of 3680 exchanges |
| `power_bias_cm_per_db`, `power_bias_ref_loss_db` | 0, 6.0 | None within each anchor (lab -0.15, corridor +0.02 cm/dB, $`r`$ < 0.05) |
| `apply_pair_bias`, `bias_min_cm`, `bias_max_cm` | `true`, -18.9, 18.9 | The 4 anchors' offsets at 2 m: 10.9 cm sd, mean removed |
| `update_rate_hz`, outliers, obstacles, materials | 10, none, as `lps_tdoa` at 6.5 GHz | *Assumption:* not covered by the data (default rate; no motion; obstacles and materials from `lps_tdoa`) |

The same geometry was replayed through the plugin (all points, 20 replicates, each anchor keeping one offset at every point, as in the campaign): W1 is 4.1 cm raw (the +81 cm removed from the real ranges), 8.3 cm centred per anchor, and 1.32 cm for the noise around each link's median, 0.68 cm without the noisier anchor (Figure 8).

![DWS1000 static data: noise shape, received-power bias and coverage](images/dws1000_static.png)

*Figure 8: DWS1000 static data against the plugin, all four anchors. Panels as in Figure 7.*

- **The noise matches:** 2.0 cm robust std, real and simulated, without the noisier anchor. With it, the real distribution has wider tails.
- **No received-power bias**, real (+0.04 cm/dB) or simulated, unlike the DWM3000EVB (+0.6) and Loco (+0.99) on the same kind of data: the bias belongs to each system, not to the chip.
- **A persistent error per position isn't modelled:** link medians spread by 8.8 cm (lab) and 10.9 cm (corridor) around each anchor's. It dominates the centred W1.
- **A short-range bias isn't modelled:** face to face, the error goes from -8.8 cm at 0.5 m to +6.5 cm at 1.5-2 m and back to -1.6 cm at 5 m. It looks like the DW1000's range bias at strong signals [6], but the power estimate saturates there, so the data can't confirm it.
- **Coverage matches up to 10 m and beyond 20 m** (lab 97.5-99.8 % simulated against 100 % real; corridor 20-30 m 20.9 % against 23.3 %), but is over-predicted at 10-20 m (60-88 % against 47-73 %): the logistic compromises between the drop at 12-20 m and the corridor's long tail, which carries a few ranges to 59 m.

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
- **Outliers aren't tied to speed.** About 2 % of ranges read over 30 cm long in Cases II and IV, just as often with the pair standing still, but only with something moving nearby: most likely bodies blocking the line of sight. The plugin's moving outliers follow speed, so they're off.

| Parameter | Value | Origin |
| --- | --- | --- |
| `carrier_frequency_ghz` | 6.5 | Channel 5, from the firmware |
| `path_loss_exponent` | 2.0 | *Assumption:* free space, as for `dws1000_twr`; the data has no received power |
| `max_link_loss_db` | 35 | *Assumption:* just beyond 50 m, the farthest distance where ranges still arrive (Case I: 34 dB) |
| `min_noise_stddev_cm`, `max_noise_stddev_cm` | 2.6, 2.6 | Flat from 1 to 50 m, static and moving (2.5-3.0 cm) |
| `min_dropout_probability` | 0.02 | 1-3.5 % of rounds missed at up to 10 m (Cases II, IV) |
| `dropout_center_loss_db`, `dropout_width_db` | 29.7, 2.14 | *Assumption:* `dws1000_twr`'s curve (same chip and channel), moved so its blackout lands at `max_link_loss_db`. Failed attempts aren't logged beyond 10 m |
| `power_bias_cm_per_db`, `power_bias_ref_loss_db` | 1.0, 6.0 | Case I +1.03 (one pair, 1-16 m), Case III +0.94 (eight radios) |
| `apply_pair_bias`, `bias_min_cm`, `bias_max_cm` | `true`, -13.9, 13.9 | Pair offsets: 8.0 cm sd, mean (+29 cm) removed |
| `moving_outlier_probability` | 0 | Outliers don't follow speed (Cases II, IV) |
| `update_rate_hz` | 10 | *Assumption:* the default; the data ranges at 7-45 Hz per pair |
| Obstacles, materials | as `lps_tdoa` at 6.5 GHz | *Assumption:* no NLOS in the data |

Cases I and III were replayed through the plugin (20 replicates, the plugin's own random pair offsets) and compared as for the other presets. The simulated ranges were rounded to the data's resolution (Case I 18.76 mm, Case III 1 cm), and each case's uncalibrated mean removed from the real ones (+17.3 cm for Case I's pair, +29.0 cm per pair in Case III). W1 is 1.03 cm raw, 1.52 cm centred per anchor, and 0.50 cm for the noise around each link's median (Figure 9).

![DWM1001-DEV static data: noise shape, received-power bias and coverage](images/dwm1001dev_static.png)

*Figure 9: DWM1001-DEV static data (Cases I and III) against the plugin. Panels as in Figure 7. Real coverage is measured only in Case III (up to 8 m); beyond it, the simulated curve is the assumption above.*

- **The noise matches:** 3.0 cm robust sd, real and simulated (2.8 cm in Case I), apart from a few spots in Case I (6, 8, 11, 13 and 14 m).
- **The received-power bias matches across radios:** +1.10 cm/dB real against +1.08 simulated within each anchor (Case III). Case I's single pair gives +0.72 against +1.11 over 1-50 m: up to 16 m they agree (+1.14 against +1.04), but beyond it the real bias grows more slowly (9 cm below the line on average). That may be the bias saturating, as APS011's curve does [6], but the nominal distances can't confirm it, so the preset keeps the line.
- **Offsets and a persistent error per position:** within each anchor, link medians spread by 8.4 cm real against 9.0 cm simulated (Case III), which the random pair offsets account for. Around a single line across all pairs, though, the real medians spread 10.7 cm against 8.0 cm simulated: about 7 cm of per-position error isn't modelled, as for the other presets.
- **Ranges received match where measured:** 97.3-97.9 % real against 97.8-98.0 % simulated up to 8 m (Case III). Beyond 10 m the curve is the assumption above: 90 % at 15-20 m, 33 % at 30-45 m, 7 % at 45-70 m simulated.
- **Orientation matters but isn't modelled:** tilting one board 90 degrees (the peer off its antenna's horizontal plane) adds 20-24 cm and 1.5-1.8 times the noise (Case I); turning it in the horizontal plane adds at most 7 cm.

## Sim-to-real gap

What to keep in mind when moving from the simulator to real hardware. The numbers come from [Calibration](#calibration).

| Effect | In the simulator | Depends on | On real hardware |
| --- | --- | --- | --- |
| Received-power bias | Modelled ($`k_P`$) | The chip; distance and obstacles, through the loss | Predictable from the geometry, so an estimator can correct it |
| Obstacle (NLOS) bias and noise | Approximate: calibrated on solid boxes, which over-predict hollow objects by about 4 cm | Each obstacle's size and material | Predictable only if the obstacles and their materials are mapped |
| Fixed per-transceiver offset | Approximate when drawn at random (smaller than in UTIL's flights); exact when set per transceiver | Antenna delay and mounting | Measure it with a short LOS distance test, and set it as `bias_cm` in the layout |
| Outliers while moving or flying | Approximate: the same rate for every anchor | Motion of the tag or anchor | Reject them in the estimator |
| Installation's overall noise level | One value per preset | The installation | Up to about threefold between installations; measure it with a short flight |
| Per-anchor noise and outlier level | Not modelled | Which anchors, mounted where | A calibration flight finds the noisy anchors to down-weight |
| Direction-dependent anchor bias | Not modelled | Each anchor's mounting and surroundings | A calibration flight fits part of it (4-21 % of the error variance) |
| Time-correlated errors | Not modelled | Probably the direction-dependent bias, seen over about 1 m of travel | As above |
| Reflections off walls and ceiling | Only statistically, through the noise | The room | -- |
| Corrupted values (metres off) | Not modelled | Hardware, firmware or logging | Gate them out in the estimator |
| TDOA clock synchronisation | Not modelled; its effect wasn't measured | The anchor-to-anchor links | -- |

**Also worth knowing:**
- Each link is one straight ray, so reflections off specific walls aren't traced, and nothing diffracts around an obstacle's edges: the loss is the material along the straight line. Planes, heightmaps, polylines, cones and open meshes use a bounding box, which over-estimates the blocked length (see [Link geometry](#link-geometry)).
- TDOA uses a fixed reference anchor (lowest id), and the anchor-to-anchor link isn't simulated.
- Each run draws its own anchor offsets, so one run can move results by about 4 cm: average over seeds, or set measured offsets with `bias_cm`.
- The data covers 0.5-10 m. Beyond that, noise, dropout and the received-power bias are extrapolated, and Eliko's curves follow its documentation.
- The plastic, cardboard and foam properties and the metal detour loss are assumptions, tested only on UTIL's objects.
- `lps_twr` describes flight: on the ground, the real noise is about 3 cm with almost no outliers.
- `eliko_twr`, `lps_tdoa` and `lps_twr` are for DW1000-based hardware on channel 2 (Loco, Eliko). `dws1000_twr` (DW1000) and `dwm3000evb_twr` (DW3000) cover Qorvo's boards on channel 5, from static LOS data only, and `dwm1001dev_twr` (DW1000) the DWM1001-DEV on channel 5, from static and slow ground-motion LOS data. Other systems need their own calibration.

**In practice:** test estimators with more noise and outliers than the simulation produces, and recalibrate the preset with a LOS distance test and a short flight at the target site.

## Parameter reference

| Parameter | Symbol or role | Default |
| --- | --- | --- |
| **Ranging mode and topics** | | |
| `uwb_mode` | `twr` or `tdoa` | `twr` |
| `topic`, `ground_truth_topic` | TWR measurements, ground truth | `/uwb_gz_simulator/distances`, `/uwb_gz_simulator/distances_ground_truth` |
| `update_rate_hz` | measurement rate, 1-75 Hz | `10.0` |
| `tdoa_topic`, `tdoa_ground_truth_topic` | TDOA measurements, ground truth | `/uwb_gz_simulator/tdoa`, `/uwb_gz_simulator/tdoa_ground_truth` |
| **Link budget** | | |
| `path_loss_exponent` | $`n`$ | `2.0` |
| **Noise** | | |
| `min_noise_stddev_cm`, `max_noise_stddev_cm` | $`\sigma_{\min}`$, $`\sigma_{\max}`$ | `12.0`, `50.0` |
| `noise_start_loss_db`, `noise_end_loss_db` | $`L_{\sigma 0}`$, $`L_{\sigma 1}`$ | `23.5`, `37.5` |
| `gaussian_noise_mean_cm` | $`\mu`$ | `0.0` |
| `moving_outlier_probability`, `moving_outlier_mean_cm` | $`p_o`$, $`m_o`$ | `0.0`, `30.0` |
| `moving_outlier_min_speed_mps` | slowest speed of either end that counts as moving | `0.1` |
| **Dropout** | | |
| `max_link_loss_db` | $`L_{\max}`$ | `37.5` |
| `min_dropout_probability` | $`p_{\min}`$ | `0.02` |
| `dropout_center_loss_db`, `dropout_width_db` | $`L_c`$, $`w`$ | `35.5`, `1.4` |
| `enable_nlos_dropout` | obstacles affect dropout | `true` |
| **Obstacles** | | |
| `nlos_endpoint_margin_m` | ignored length at each segment end | `0.02` |
| `nlos_min_loss_db` | NLOS threshold on $`L_{\text{obs}}`$ | `3.0` |
| `body_shadow_max_loss_db` | $`L_{\text{body}}`$ | `10.0` |
| **Materials** | | |
| `enable_material_attenuation` | material tags on/off | `false` |
| `carrier_frequency_ghz` | $`f`$ (DW1000 channel 2) | `4.0` |
| `material_<name>_permittivity` | $`\varepsilon_{r,m}`$ of a [custom material](#custom-materials) (required) | -- |
| `material_<name>_loss_tangent` | $`\tan\delta_m`$ of a [custom material](#custom-materials) (required); $`\alpha_m`$ is computed from it at $`f`$ | -- |
| `material_metal_detour_loss_db` | $`L_{\text{metal}}`$ | `20.0` |
| `enable_dielectric_delay` | dielectric-delay term on/off | `false` |
| **Persistent bias** | | |
| `apply_pair_bias` | random persistent bias on/off (offsets set in the layout always apply) | `false` |
| `bias_min_cm`, `bias_max_cm` | $`b_{\min}`$, $`b_{\max}`$ | `-27.0`, `20.0` |
| `power_bias_cm_per_db`, `power_bias_ref_loss_db` | $`k_P`$, $`L_P`$ | `0.0`, `0.0` |
| `random_seed` | noise/bias seed; `0` = fixed default seed | `0` |

Custom materials aren't shown in the setup GUI; add them to a preset by hand. The built-in materials' values are fixed (see the [Material table](#material-table)).

## Material table

Attenuation rates $`\alpha`$ (dB/m) at DW1000 channels 2 and 5, and relative permittivity:

| Material | $`\varepsilon_r`$ | $`\alpha`$, 4 GHz | $`\alpha`$, 6.5 GHz | Source |
| --- | ---: | ---: | ---: | --- |
| `generic` (untagged) | 1.00 | 31.0 | 48.8 | plasterboard rate, no excess delay |
| `plasterboard` | 2.73 | 31.0 | 48.8 | ITU-R P.2040 |
| `concrete` | 5.24 | 97.7 | 142.8 | ITU-R P.2040 |
| `wood` | 1.99 | 24.1 | 40.5 | ITU-R P.2040 |
| `glass` | 6.31 | 15.0 | 28.8 | ITU-R P.2040 |
| `plastic` | 2.50 | 5.8 | 9.3 | $`\tan\delta = 0.01`$ |
| `cardboard` | 1.20 | 1.2 | 1.9 | $`\tan\delta = 0.003`$ (mostly air) |
| `foam` | 1.05 | 0.2 | 0.3 | $`\tan\delta = 0.0005`$ |
| `metal` | -- | -- | -- | detour: 20 dB loss |

The plastic, cardboard and foam loss tangents and the 20 dB metal detour loss aren't from a standard: they're assumptions, tested on UTIL's NLOS objects and flights. Some resulting links with `eliko_twr`'s curves and `enable_nlos_dropout: true`:

| Link | $`L_{\text{obs}}`$ (dB) | $`L`$ (dB) | Regime | $`\sigma`$ (cm) | $`p`$ |
| --- | ---: | ---: | --- | ---: | ---: |
| LOS, 5 m / 40 m / 70 m | 0 | 14.0 / 32.0 / 36.9 | LOS | 12.0 / 28.7 / 47.0 | 0.020 / 0.112 / 0.908 |
| wood 0.3 m, 5 m | 7.2 | 21.2 | Soft NLOS | 12.0 | 0.020 |
| concrete 0.2 m, 5 m | 19.5 | 33.5 | Hard NLOS | 33.3 | 0.255 |
| metal, 5 m | 20.0 | 34.0 | Hard NLOS | 34.9 | 0.330 |
| generic 1.0 m, 3.7 m | 31.0 | 42.4 | Blackout | -- | 1 |

With `enable_nlos_dropout: false`, as in `lps_tdoa`, $`\sigma`$ is as shown, but $`p`$ follows distance alone, so an obstacle never causes a blackout.

## Custom materials

You can define materials that aren't in the [Material table](#material-table). **No data backs them:** the simulation is only as good as the values you give, and the plugin logs each one as uncalibrated at startup.

A custom material is given by the same two physical constants as the built-in plastic, cardboard and foam, both required:

- `material_<name>_permittivity`: relative permittivity $`\varepsilon_r`$ (at least 1).
- `material_<name>_loss_tangent`: loss tangent $`\tan\delta`$.

Values for common materials are easy to find in datasheets and the literature. The plugin computes the attenuation rate at `carrier_frequency_ghz`, $`\alpha = 90.96\, f\, \sqrt{\varepsilon_r}\, \tan\delta`$ dB/m, so it follows a channel change like every built-in rate. Then tag obstacles with the name as for any material (`<uwb:material>brick</uwb:material>` or `wall__material_brick`), and set `enable_material_attenuation: true`:

```yaml
enable_material_attenuation: true
carrier_frequency_ghz: 4.0
# Illustrative values, not measurements: 14.6 dB/m at 4 GHz, 23.6 dB/m at 6.5 GHz.
material_brick_permittivity: 4.0
material_brick_loss_tangent: 0.02
```

Things to know:

- **Give constants, not a rate.** There is no dB/m parameter: a dB/m value only holds at one frequency. A `material_<name>_attenuation_db_per_m` key is ignored with a warning.
- **$`\tan\delta`$ is assumed constant over frequency**, so the rate grows linearly with $`f`$. That's a fair approximation across the UWB band, but it's still an approximation.
- **The permittivity has two roles:** it enters the rate, and with `enable_dielectric_delay: true` it also sets the excess delay $`\ell\, (\sqrt{\varepsilon_r} - 1)`$.
- A custom material behaves like a dielectric: the signal goes through it and loses $`\alpha \ell`$. There is no custom equivalent of `metal`'s detour.
- **Built-in materials can't be changed.** Any `material_<name>_*` key with a built-in name (e.g. `material_concrete_permittivity`) is ignored with a warning. If the built-in values don't fit your obstacle, define a custom material under a new name (e.g. `dense_concrete`) and tag the obstacle with it. Only metal's detour loss stays adjustable, through `material_metal_detour_loss_db`.
- Names must be lowercase.
- A custom material missing either constant is ignored with a warning, and obstacles tagged with it count as `generic`.
- Check the startup log for a line like `Custom material 'brick' (uncalibrated): tan_delta=0.02, eps_r=4 -> 14.5536 dB/m at 4 GHz`.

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
