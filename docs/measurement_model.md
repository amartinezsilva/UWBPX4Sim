# Measurement model

New to UWB? Start with [UWB basics](uwb_basics.md), which explains ranging, TWR and TDoA, and the usual setups.

The `UWBGazeboPlugin` system simulates UWB measurements between anchors and tags with a **link budget**. At every update (`update_rate_hz`, 10 Hz by default) it computes, for each tag-anchor link, the excess loss $`L`$ (in dB) from free-space path loss plus every obstacle the line of sight crosses; $`L`$ sets the noise standard deviation $`\sigma`$ and the dropout probability $`p`$. It then publishes a ground truth and a simulated measurement: one link per TWR range, two links per TDOA value. Because distance and obstacles add up in the same dB budget, their relative influence follows from physical magnitudes: doubling the distance costs 6 dB, a 25 cm interior wall about 8 dB, and a 20 cm concrete wall about 20 dB (at 4 GHz).

Parameters are introduced below as `code` next to the symbol they set; all of them are listed in [Parameter reference](#parameter-reference). They live in a preset under `uwb_gazebo_plugin/presets/` (a plain `key: value` file; keys left out use the compiled-in defaults), which `./setup_simulator.sh` syncs into the plugin's block in PX4's `server.config` on every run -- pick one with `--params <name>`, in the setup GUI's "Plugin Parameters" tab, or from the terminal picker. The six shipped presets, one per system and mode, are `eliko_twr` (Eliko TWR, the default under `-y`), `lps_tdoa` (Bitcraze Loco Positioning TDOA, calibrated from the [UTIL](https://utiasdsl.github.io/util-uwb-dataset/) dataset [1]), `lps_twr` (Loco Positioning TWR, calibrated from flights by Pfeiffer et al. [2]), `dwm3000evb_twr` (Qorvo DWM3000EVB TWR, DW3000-based) and `dws1000_twr` (Qorvo DWS1000 TWR, DW1000-based), both static line of sight only and calibrated from Santamaria-Pedrón et al.'s dataset [9], and `dwm1001dev_twr` (Qorvo DWM1001-DEV TWR, DW1000-based, line of sight, static and slow ground motion only, calibrated from Morón et al.'s dataset [10]); see [Calibration](validation.md#calibration). They are read-only from the GUI: tune one and save it under a new name.

## Contents

- [Ranging modes and topics](#ranging-modes-and-topics)
- [Measurement rate](#measurement-rate)
- [Link geometry and budget](#link-geometry-and-budget)
  - [Link geometry](#link-geometry)
  - [Link budget](#link-budget)
- [Noise, dropout and bias](#noise-dropout-and-bias)
  - [Noise standard deviation and dropout probability](#noise-standard-deviation-and-dropout-probability)
  - [Noise field](#noise-field)
  - [Moving outliers](#moving-outliers)
  - [Carrier shadow](#carrier-shadow)
  - [Deterministic bias](#deterministic-bias)
- [TWR measurement](#twr-measurement)
- [TDOA measurement](#tdoa-measurement)
- [Parameter reference](#parameter-reference)
- [Material table](#material-table)
- [Custom materials](#custom-materials)
- [References](#references)

How each preset was calibrated and how well it reproduces real data is on a separate page: [Preset calibration and validation](validation.md).

## Ranging modes and topics

`uwb_mode` selects the ranging scheme for the whole simulation:

- **`twr`** (default) -- one range per anchor-tag pair, published on `<topic>/aItJ` and `<ground_truth_topic>/aItJ` (anchor `I`, tag `J`; defaults `/uwb_gz_simulator/distances[_ground_truth]`). The offboard nodes re-package them into `eliko_messages/DistancesList`, the same format as the real Eliko driver.
- **`tdoa`** -- differences of distances between anchor pairs (downlink TDoA, as in Bitcraze's Loco Positioning System), paired as `tdoa_pairing` sets (see [TDOA measurement](#tdoa-measurement)), published on `<tdoa_topic>/aIaKtJ` and `<tdoa_ground_truth_topic>/aIaKtJ` (pair `I`, `K`, tag `J`; defaults `/uwb_gz_simulator/tdoa[_ground_truth]`). There's no `eliko_messages` equivalent, so these stay on GZ topics only.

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

A mesh can model a hollow object by its actual walls and shelves, but with the current presets, a solid shape is the better model for furniture: the presets were calibrated on solid boxes (see [Static data](validation.md#static-data)). Chord lengths are merged per material, so overlapping collisions or links of one wall aren't counted twice:

- $`\ell_m`$ -- chord length through obstacles of material $`m`$. Untagged obstacles are the `generic` material. With `enable_material_attenuation: true`, an obstacle's material comes from a `<uwb:material>` element inside one of its `<collision>`s or its `<model>`, or else from a `__material_<name>` suffix on its link or model name, e.g. `wall_1__material_concrete`. The most specific one wins: collision, link name, model, then model name. `<uwb:material>` is a custom SDF element, so declare its prefix on the root, `<sdf version="1.9" xmlns:uwb="https://github.com/amartinezsilva/UWBPX4Sim">` (SDF's own `<material>` only describes appearance). Names are case-insensitive. The built-in materials are in the [Material table](#material-table). You can add your own, see [Custom materials](#custom-materials). Any other name logs a warning once and counts as `generic`.
- $`\ell_{\text{body}}`$ -- chord length through the vehicles' `base_link`s (the carrier's own included). It adds no loss; it decides where the [carrier shadow](#carrier-shadow) applies.

### Link budget

```math
L = \underbrace{10\, n \log_{10} \max(d, 1\,\mathrm{m})}_{L_d} \;+\; \underbrace{\sum_{m} \alpha_m \ell_m \;+\; L_{\text{metal}}\, \mathbf{1}[\ell_{\text{metal}} > 0]}_{L_{\text{obs}}}
```

- $`L_d`$ is free-space path loss relative to 1 m, with path-loss exponent $`n`$ = `path_loss_exponent` (2 in free space).
- $`\alpha_m`$ is material $`m`$'s attenuation rate in dB/m at the carrier frequency $`f`$ = `carrier_frequency_ghz`. For ITU-R P.2040 [5] building materials (concrete, plasterboard, wood, glass), with relative permittivity $`\varepsilon_r = a`$ and conductivity $`\sigma_c = c\, f^{d}`$ S/m from that recommendation's Table 3, $`\alpha = 1636\, \sigma_c / \sqrt{\varepsilon_r}`$; for the other dielectrics, $`\alpha = 90.96\, f\, \sqrt{\varepsilon_r}\, \tan\delta`$ from their loss tangent. The resulting rates are in the [Material table](#material-table). For what these parameters mean and how the rate grows with carrier frequency, see [UWB basics: Signals through obstacles](uwb_basics.md#signals-through-obstacles). Built-in materials can't be changed; to use other values, define a [custom material](#custom-materials) under a new name.
- Metal isn't penetrated (see [UWB basics](uwb_basics.md#signals-through-obstacles)): the first path detours around it, costing $`L_{\text{metal}}`$ = `material_metal_detour_loss_db` (20 dB, see the [Material table](#material-table)) once per link however many metal obstacles it crosses.
- The vehicles' own bodies add no loss, so they never make a link NLOS: what they do is modelled by the [carrier shadow](#carrier-shadow). (Earlier versions added the generic rate times $`\ell_{\text{body}}`$, capped at `body_shadow_max_loss_db`; that parameter is now ignored with a warning.)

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

### Noise field

Part of a real link's noise isn't new at every measurement: it's a pattern fixed in space. A tag passing the same spot twice gets almost the same error, and the error changes as the tag moves about half a metre. This is consistent with multipath: reflections that arrive within the radio's resolution (about $`c/B`$ = 0.6 m for a 500 MHz channel) shift the detected first path, by an amount set by the tag's and the anchor's positions in the room. With `noise_field_share` $`f > 0`$, the Gaussian noise of each link is split into this field and a white part, keeping its variance:

```math
n = \mu + \sigma\left(\sqrt{f}\, g_{jt}(\mathbf{x}) + \sqrt{1-f}\, w\right), \qquad w \sim \mathcal{N}(0, 1), \qquad
\operatorname{corr}\left(g_{jt}(\mathbf{x}), g_{jt}(\mathbf{x}')\right) = e^{-|\mathbf{x} - \mathbf{x}'| / \ell_g}
```

- $`g_{jt}`$ is a unit-variance random field, one per link (anchor $`j`$, tag $`t`$), over $`\mathbf{x}`$, the tag's and the anchor's positions stacked. With a fixed anchor it varies with the tag's position only. $`\ell_g`$ = `noise_field_length_m`.
- It's drawn once per link (64 random Fourier features) from `noise_field_seed` and the link's name, separately from the rest of the noise. By default it follows `random_seed`, so a new seed is a new room, or the same room with things moved; set `noise_field_seed` to keep one room across runs with fresh noise. The field is a statistical model of multipath, not a ray-traced one: it doesn't know where the walls are, and it doesn't reproduce a dataset's actual error map.
- The total spread is unchanged, but the noise becomes correlated in motion, changes faster on a faster tag, and is smaller around a still tag's offset (only the white part remains, around a constant $`\sigma\sqrt{f}\,g`$).
- Folding in NLOS and the moving outliers act as before.
- Off by default ($`f = 0`$, which leaves the noise draw unchanged).

### Moving outliers

While either end of a link moves faster than `moving_outlier_min_speed_mps` (default 10 cm/s, 1 cm per update at 10 Hz), the link reads long in zones fixed in space: a share $`p_o`$ = `moving_outlier_probability` of positions, by an excess of mean $`m_o`$ = `moving_outlier_mean_cm`. In the measurement equations below this is the term

```math
o = m_o\,\frac{\left(h_{jt}(\mathbf{x}) - z\right)_+}{\varphi(z)/p_o - z}, \qquad z = \Phi^{-1}(1 - p_o) \text{ while moving (otherwise } o = 0\text{)},
```

where $`h_{jt}`$ is a second unit-variance field per link, built like the [noise field](#noise-field)'s (same length $`\ell_g`$, same room seed, independent of $`g_{jt}`$), and $`\Phi`$, $`\varphi`$ are the standard normal distribution and density. The link reads long wherever $`h`$ exceeds its $`1 - p_o`$ quantile, more so towards a zone's centre; dividing by the mean excursion above $`z`$ makes the excess average $`m_o`$, and its distribution is close to exponential. A tag passing through a zone gets a run of long readings, and the same ones again when it comes back: in UTIL's and Pfeiffer's flights, long readings come in runs (45-48 % of them in runs of 10 or more) and their rate at a place repeats between flights. A link with both ends still is never affected, because UTIL's static recordings have almost no such samples while its flights do. UTIL's anchors never move. In the LPS TWR flights, outliers also occur while hovering, so `lps_twr` lowers the threshold to 2 mm/s: in PX4 SITL that counts a hovering drone (2-41 mm/s) as moving and a parked robot (at most 1 mm/s) as still. Off by default ($`p_o = 0`$). Please note this is an empirical term: it reproduces the error distribution, but the physical cause isn't established.

### Carrier shadow

A tag mounted below or beside a drone's body ranges through that body whenever the anchor is on the other side of it. With `body_shadow_probability_per_db` $`k_s > 0`$ and `body_shadow_mean_cm` $`m_s > 0`$, a link whose segment crosses a vehicle's `base_link` collisions ($`\ell_{\text{body}} > 0`$), while either end moves (the same test as the [moving outliers](#moving-outliers)), reads long in zones fixed in space:

```math
o_s = m_s\,\frac{\left(h^{s}_{jt}(\mathbf{x}) - z_s\right)_+}{\varphi(z_s)/p_s - z_s}, \qquad z_s = \Phi^{-1}(1 - p_s), \qquad p_s = \min\left(1,\ k_s L_d\right)
```

- $`h^{s}_{jt}`$ is a third unit-variance field per link, built like the [noise field](#noise-field)'s (same length $`\ell_g`$, same room seed, independent of the other two). As with the moving outliers, a shadowed link reads long over a share $`p_s`$ of positions, by an excess of mean $`m_s`$, in runs that repeat when the tag returns.
- The share grows with the distance loss $`L_d`$: longer links are shadowed more often at the same geometry. It doesn't depend on how much of the body the segment crosses, only on whether it crosses.
- Where it applies follows from geometry: the vehicle model's collision shapes and where the tag is mounted. A tag on top of the body, ranging to anchors above it, is never shadowed. Vehicles are found as models carrying a UWB link; their main body is the link named `base_link`.
- What it does comes from one dataset (MILUV [11]: tags on a quadcopter's legs, below the rotors). There, links whose line passes through the carrier's own body at about rotor height read long 35-45 % of the time in flight, by up to 1 m, in runs; the lower part of their error distribution doesn't move, so it's a mixture, not a shift. Their share rises with link length, doesn't depend on speed, and is weaker on the ground. *Assumption*: the same values for other airframes and radios.
- Added after the NLOS folding, like the moving outliers. Off by default ($`k_s = 0`$ or $`m_s = 0`$); `dwm1000_twr` sets $`k_s`$ = 0.045 per dB and $`m_s`$ = 40 cm. On MILUV the real effect is wider than a body: drone-side lines that miss the body read long too, and steep lines through it rarely do, so the term reproduces about half of it (see [DWM1000 TWR preset](validation.md#dwm1000-twr-preset-dwm1000_twr)).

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

- $`\mu`$ = `gaussian_noise_mean_cm`. With a [noise field](#noise-field), part of $`n`$ is fixed in space; its marginal distribution stays $`\mathcal{N}(\mu, \sigma^2)`$.
- $`o = o_m + o_s`$: the moving-outlier excess ([Moving outliers](#moving-outliers), written $`o`$ there) and the [carrier shadow](#carrier-shadow)'s, both added after the NLOS folding.
- $`b_{jt}`$ is the pair's fixed offset. If the anchor or the tag has one set (`bias_cm` in the layout, see [Layout files](advanced_setup.md#layout-files)), $`b_{jt}`$ is the sum of the two, a missing one counting as 0, since a real TWR offset is both antenna delays together. Otherwise $`b_{jt} \sim \mathcal{U}(b_{\min}, b_{\max})`$, with $`b_{\min}, b_{\max}`$ = `bias_min_cm`, `bias_max_cm`, is drawn once per pair and kept for the whole run when `apply_pair_bias` is on (0 otherwise). Set offsets always apply. **Every preset centres $`b_{\min}, b_{\max}`$ on zero**: it models a system whose antenna delays have been calibrated, which takes one line-of-sight measurement at a known distance. What a preset keeps is the spread of offsets between units, which one common antenna delay can't remove. Each preset's measured mean is given in its [Calibration](validation.md#calibration) section; to simulate uncalibrated hardware, shift both bounds by it.
- Folding $`n`$ in NLOS models the first path arriving late, never early: for $`\mu = 0`$ it adds a mean of $`\sigma\sqrt{2/\pi} \approx 0.8\sigma`$ on top of the deterministic $`\beta`$.

**An alternative: Pfeiffer et al.'s model.** For the Loco TWR flights used by `lps_twr`, Pfeiffer et al. [2] model the range error $`e`$ as a mixture, without distance dependence or anchor offsets:

```math
e \sim \frac{1}{1+s}\,\mathcal{N}(\mu_g, \sigma_g^2) + \frac{s}{1+s}\,\Gamma(k, \lambda)
```

with $`\mu_g = \sigma_g = 10`$ cm, $`s = 0.2`$, $`k = 2`$ and $`\lambda = 3.5`$ m⁻¹. Its Gamma term plays the role of our exponential excess. On the same flights, our model is the only one of the two that reproduces each anchor's persistent offset, and it fits the noise around each anchor's median better (see [Loco Positioning TWR preset](validation.md#loco-positioning-twr-preset-lps_twr)).

## TDOA measurement

Which anchor pairs $`(i, j)`$ are measured is set by `tdoa_pairing`:

- **`reference`** (default): every anchor $`j`$ against the anchor $`i`$ with the lowest numeric id, as in a centralised deployment.
- **`consecutive`**: each anchor against the next one in id order, and the last against the first ($`(0,1), (1,2), \dots, (N-1,0)`$), as in Loco Positioning's TDoA2, where anchors transmit in id-ordered slots and the tag differences consecutive arrivals.

Clock synchronisation isn't simulated. Each leg $`k`$ (tag to anchor $`k`$) is evaluated once per tag per cycle, as a link of its own, with error

```math
e_k = \tilde n_k + o_k + \beta_k + b_k
```

($`\tilde n_k`$ folded in NLOS and $`o_k`$ the leg's moving-outlier and carrier-shadow excess, as above; $`b_k`$ is anchor $`k`$'s offset if set in the layout, otherwise drawn once per anchor from $`\mathcal{U}(b_{\min}, b_{\max})`$ when `apply_pair_bias` is on. The tag's offset cancels in the difference.). For each pair $`(i, j)`$, the ground truth ([1], Eq. 1) and the measurement are

```math
d_{ij} = \lVert \mathbf{p}_t - \mathbf{a}_j \rVert - \lVert \mathbf{p}_t - \mathbf{a}_i \rVert, \qquad
\tilde d_{ij} = d_{ij} + e_j - e_i .
```

- **Legs are shared.** Each leg's arrival and error $`e_k`$ are drawn once per tag per cycle and enter every pair containing anchor $`k`$. A leg that drops out (probability $`p_k`$) loses all of those pairs that cycle: with `reference`, losing the reference leg loses every pair; with `consecutive`, losing one leg loses its two neighbouring pairs. Marginally, $`P(\text{lost}) = 1 - (1 - p_i)(1 - p_j)`$.
- **Errors are correlated across pairs**, as on real TDOA hardware: pairs sharing anchor $`k`$ share $`e_k`$ (with `reference`, $`\mathrm{Cov}(\tilde d_{ij}, \tilde d_{ik}) = \mathrm{Var}(e_i)`$, a correlation of 0.5 when all legs have equal $`\sigma`$; with `consecutive`, neighbouring pairs correlate by -0.5, and the ring's values sum to zero).
- **NLOS errors keep their sign.** NLOS on anchor $`j`$'s leg pushes up the pair where $`j`$ comes second ($`\tilde d_{ij}`$) and pulls down the pair where it comes first ($`\tilde d_{jk}`$); with `reference`, NLOS on the reference leg pulls *every* pair down.
- $`\mu`$ and the tag's own antenna delay cancel in the difference, which is why the persistent bias is per anchor ($`b_j - b_i`$), not per pair.
- For LOS legs, $`\mathrm{Var}(\tilde d_{ij}) = \sigma_i^2 + \sigma_j^2`$, which is why `lps_tdoa` derives its per-link $`\sigma`$ as the measured TDOA spread divided by $`\sqrt{2}`$. Both modes share the same per-link model, but its values can differ between modes on the same hardware: on one Loco Positioning installation, TDOA legs were noisier than TWR ranges (see [A second installation](validation.md#a-second-installation)), so each mode has its own preset.

## Parameter reference

| Parameter | Symbol or role | Default |
| --- | --- | --- |
| **Ranging mode and topics** | | |
| `uwb_mode` | `twr` or `tdoa` | `twr` |
| `tdoa_pairing` | TDOA anchor pairs: `reference` (all against the lowest id) or `consecutive` (each against the next, as LPS TDoA2) | `reference` |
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
| `noise_field_share`, `noise_field_length_m` | $`f`$ (0-1), $`\ell_g`$ ([Noise field](#noise-field)) | `0.0`, `0.5` |
| **Dropout** | | |
| `max_link_loss_db` | $`L_{\max}`$ | `37.5` |
| `min_dropout_probability` | $`p_{\min}`$ | `0.02` |
| `dropout_center_loss_db`, `dropout_width_db` | $`L_c`$, $`w`$ | `35.5`, `1.4` |
| `enable_nlos_dropout` | obstacles affect dropout | `true` |
| **Obstacles** | | |
| `nlos_endpoint_margin_m` | ignored length at each segment end | `0.02` |
| `nlos_min_loss_db` | NLOS threshold on $`L_{\text{obs}}`$ | `3.0` |
| `body_shadow_probability_per_db`, `body_shadow_mean_cm` | $`k_s`$, $`m_s`$ ([Carrier shadow](#carrier-shadow)) | `0.0`, `0.0` |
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
| `noise_field_seed` | the [noise field](#noise-field)'s seed (the room); `0` = `random_seed` | `0` |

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
11. M. A. Shalaby, S. S. Ahmed, N. Dahdah, C. C. Cossette, J. Le Ny, J. R. Forbes, "MILUV: A Multi-UAV Indoor Localization dataset with UWB and Vision", *IJRR*, vol. 45, no. 11, 2026. Data: https://doi.org/10.25452/figshare.plus.28386041.v1
