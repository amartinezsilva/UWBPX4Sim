# Measurement model

New to UWB? Start with [UWB basics](uwb_basics.md), which explains ranging, TWR and TDoA, and the usual setups.

The `UWBGazeboPlugin` system simulates UWB measurements between anchors and tags with a **link budget**. At every update (`update_rate_hz`, 10 Hz by default) it computes, for each tag-anchor link, the excess loss $`L`$ (in dB) from free-space path loss plus every obstacle the line of sight crosses. The distance part sets the dropout probability $`p`$, the obstacle part the noise standard deviation $`\sigma`$, and the whole $`L`$ the received-power bias. It then publishes a ground truth and a simulated measurement: one link per TWR range, two links per TDOA value. Because distance and obstacles add up in the same dB budget, their relative influence follows from physical magnitudes: doubling the distance costs 6 dB, a 25 cm interior wall about 8 dB, and a 20 cm concrete wall about 20 dB (at 4 GHz).

Parameters are introduced below as `code` next to the symbol they set; all of them are listed in [Parameter reference](#parameter-reference). They live in a preset under `uwb_gazebo_plugin/presets/` (a plain `key: value` file; keys left out use the compiled-in defaults), which `./setup_simulator.sh` syncs into the plugin's block in PX4's `server.config` on every run -- pick one with `--params <name>`, in the setup GUI's "Plugin Parameters" tab, or from the terminal picker. The seven shipped presets, one per system and mode, are listed with their hardware and data in the [README](../README.md#calibration-datasets); `eliko_twr` is the default under `-y`. How each was calibrated is in [Calibration](validation.md#calibration). They are read-only from the GUI: tune one and save it under a new name.

## Contents

- [Ranging modes and topics](#ranging-modes-and-topics)
- [Measurement rate](#measurement-rate)
- [Link geometry and budget](#link-geometry-and-budget)
  - [Link geometry](#link-geometry)
  - [Link budget](#link-budget)
- [Noise, dropout and bias](#noise-dropout-and-bias)
  - [Noise standard deviation and dropout probability](#noise-standard-deviation-and-dropout-probability)
  - [Noise field](#noise-field)
  - [Outlier zones](#outlier-zones)
  - [Late lock](#late-lock)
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
- $`\ell_{\text{body}}`$ -- chord length through the vehicles' `base_link`s (the carrier's own included). It adds no loss; it decides, with metal, where the [late lock](#late-lock) applies.

### Link budget

```math
L = \underbrace{10\, n \log_{10} \max(d, 1\,\mathrm{m})}_{L_d} \;+\; \underbrace{\sum_{m} \alpha_m \ell_m \;+\; L_{\text{metal}}\, \mathbf{1}[\ell_{\text{metal}} > 0]}_{L_{\text{obs}}}
```

- $`L_d`$ is free-space path loss relative to 1 m, with path-loss exponent $`n`$ = `path_loss_exponent` (2 in free space).
- $`\alpha_m`$ is material $`m`$'s attenuation rate in dB/m at the carrier frequency $`f`$ = `carrier_frequency_ghz`. For ITU-R P.2040 [5] building materials (concrete, plasterboard, wood, glass), with relative permittivity $`\varepsilon_r = a`$ and conductivity $`\sigma_c = c\, f^{d}`$ S/m from that recommendation's Table 3, $`\alpha = 1636\, \sigma_c / \sqrt{\varepsilon_r}`$; for the other dielectrics, $`\alpha = 90.96\, f\, \sqrt{\varepsilon_r}\, \tan\delta`$ from their loss tangent. The resulting rates are in the [Material table](#material-table). For what these parameters mean and how the rate grows with carrier frequency, see [UWB basics: Signals through obstacles](uwb_basics.md#signals-through-obstacles). Built-in materials can't be changed; to use other values, define a [custom material](#custom-materials) under a new name.
- Metal isn't penetrated (see [UWB basics](uwb_basics.md#signals-through-obstacles)): the first path detours around it, costing $`L_{\text{metal}}`$ = `material_metal_detour_loss_db` (30 dB, see the [Material table](#material-table)) once per link however many metal obstacles it crosses.
- The vehicles' own bodies add no loss, so they never make a link NLOS: what they do is modelled by the [late lock](#late-lock).

A link is **LOS** if its line crosses no obstacle ($`L_{\text{obs}} = 0`$) and **NLOS** otherwise. The NLOS regime depends on the obstacle alone, not on distance:

| Regime | Condition | Effect |
| --- | --- | --- |
| LOS | $`L_{\text{obs}} = 0`$ | distance only |
| Soft NLOS | $`0 < L_{\text{obs}} < L_h`$ | power bias only; $`\sigma`$, $`p`$ unchanged |
| Hard NLOS | $`L_{\text{obs}} \ge L_h`$ | power bias; $`\sigma`$ doubles every $`L_2`$ dB above $`L_h`$; behind metal, [late lock](#late-lock) while moving; $`p`$ unchanged |

With $`L_h`$ = 4 dB, soft NLOS covers light obstacles (cardboard, foam, up to about 13 cm of plasterboard); furniture, walls and metal are hard. By default obstacles add noise and bias but never drop a measurement (see [the option](#noise-standard-deviation-and-dropout-probability) to change it): dropout follows distance alone, and a link goes silent only when $`L_d \ge L_{\max}`$. In UTIL's flights, metal-blocked pairs keep 78-99 % of their sample rate. A 1.2 m generic wall (37 dB) still measures, with $`\sigma`$ 2.2 times its LOS value. The [Material table](#material-table) lists more examples by material.

## Noise, dropout and bias

### Noise standard deviation and dropout probability

```math
\sigma = \sigma_{\text{LOS}}\; 2^{\max(0,\ L_{\text{obs}} - L_h) / L_2},
\qquad
\sigma_{\text{LOS}}^2 = \sigma_{\min}^2 + \sigma_{\text{SNR}}^2,
\qquad
\sigma_{\text{SNR}} = \sigma_{\min}\, 10^{(L_d - L_s)/20}
```

```math
p =
\begin{cases}
1 & L_d \ge L_{\max} \\
1 - (1 - p_{\min}) \left(1 - \dfrac{s(L_d)}{s(L_{\max})}\right) & \text{otherwise}
\end{cases}
\qquad
s(L_d) = \frac{1}{1 + e^{-(L_d - L_c)/w}}
```

- By default, in line of sight, $`\sigma`$ is $`\sigma_{\min}`$ = `min_noise_stddev_cm` at any distance: in every dataset with long static links (out to 63 m) the line-of-sight noise stays flat. The exception is `dws1000_twr`, whose real noise grows mildly (see [its preset](validation.md#dws1000-twr-preset-dws1000_twr)).
- *Option, no evidence in the six datasets:* $`\sigma_{\text{SNR}}`$, set by `snr_noise_loss_db` $`L_s > 0`$ ($`L_s = 0`$, the default, drops it, and $`\sigma_{\text{LOS}} = \sigma_{\min}`$). It adds a second, independent noise source to the radio's floor $`\sigma_{\min}`$ (clock jitter, timestamp quantisation): the part limited by thermal noise. The time-of-arrival error can't fall below $`c / (2\sqrt{2}\,\pi\,\beta\sqrt{\text{SNR}})`$ [12], and the received power falls by $`L_d`$ dB, so it grows as $`10^{L_d/20}`$, doubling every 6 dB (every doubling of distance in free space). $`L_s`$ is where the two parts are equal: below it $`\sigma_{\text{LOS}}`$ stays near $`\sigma_{\min}`$ (×1.05 at $`L_s - 10`$ dB), at it $`\sqrt{2}\,\sigma_{\min}`$, and beyond it it doubles every 6 dB (×2.2 at $`L_s + 6`$, ×4.1 at $`L_s + 12`$). It reads $`L_d`$ only, so it doesn't overlap the hard-NLOS growth below. Use it for a radio whose noise grows towards the end of its range, such as Eliko's figures of 12 cm at short range and about 50 cm near 75 m [7] ($`L_s \approx`$ 25 dB: 17 cm at 18 m, 26 cm at 36 m). Fit it from a static survey's noise against $`L_d`$ (`tools/calibration/dws1000/03_noise.py` is an example).
- Behind an obstacle with $`L_{\text{obs}} \ge L_h`$ = `hard_nlos_loss_db`, $`\sigma`$ doubles every $`L_2`$ = `nlos_noise_doubling_db` dB of obstacle loss beyond it ($`L_2 = 0`$ keeps it flat). 4 and 29 dB are fitted on UTIL's static obstacle tests, where they reproduce each object's change of spread (metal: +2.3 cm simulated against +1.9 cm real); *Assumption:* the other presets use the same values.
- $`p`$ has two independent causes, and a measurement survives only if it escapes both, which gives the $`(1 - p_{\min})(1 - \dots)`$ product:
  - **Random packet loss:** a fixed probability $`p_{\min}`$ = `min_dropout_probability`, whatever the loss.
  - **Link failure:** as the budget runs out, the signal gets too weak to decode. This follows the S-shaped logistic curve $`s(L)`$: near 0 at low loss, rising steeply, then flattening towards 1. $`L_c`$ = `dropout_center_loss_db` sets *where* the rise happens: it's the centre of the S, where $`s`$ = 0.5. $`w`$ = `dropout_width_db` sets *how abrupt* it is: most of the rise happens within $`\pm 2w`$ of $`L_c`$ (about $`\pm 3`$ dB in the presets).
  - **Closing the link:** at $`L_{\max}`$ = `max_link_loss_db` the link is closed, but the S alone would only have reached 0.81 there. Dividing by $`s(L_{\max})`$ stretches it to reach exactly 1, so $`p`$ rises into blackout without a jump. In our preset, p=0.63 at $`L_c`$ (35.5 dB, 60 m) and 0.5 at about 34.9 dB (56 m).
- By default $`p`$ uses $`L_d`$ only, so obstacles don't drop measurements.
- *Option, no evidence in the six datasets:* `enable_nlos_dropout` lets $`p`$ read the total loss $`L_d + L_{\text{obs}}`$, so an obstacle can silence a link. A packet is lost when the received power is too low to decode, whatever weakened it, and walls attenuate tens of dB at UWB frequencies (concrete, brick: [5]); in one office test, a tag behind several walls received the anchors too weakly to measure at all [13]. The one dataset with obstacles argues against it for metal and furniture: in UTIL's flights, metal-blocked pairs keep 78-99 % of their sample rate, while with the option on the simulation keeps 5-7 %. The first path is detected through obstacles at far lower power than line-of-sight sensitivity suggests [14]. Use it for thick walls or floors between anchor and tag, where links are known to go silent.

Figure 1 shows both curves.

![Noise standard deviation against obstacle loss and dropout probability against distance loss](images/link_budget_curves.png)

*Figure 1: Noise standard deviation against the obstacle loss, and dropout probability against the distance loss, with the `eliko_twr` values.*

### Noise field

Part of a real link's noise isn't new at every measurement: it's a pattern fixed in space. A tag passing the same spot twice gets almost the same error, and the error changes as the tag moves about half a metre. This is consistent with multipath: reflections that arrive within the radio's resolution (about $`c/B`$ = 0.6 m for a 500 MHz channel) shift the detected first path, by an amount set by the tag's and the anchor's positions in the room. With `noise_field_share` $`f > 0`$, the Gaussian noise of each link is split into this field and a white part, keeping its variance:

```math
n = \sigma\left(\sqrt{f}\, g_{jt}(\mathbf{x}) + \sqrt{1-f}\, w\right), \qquad w \sim \mathcal{N}(0, 1), \qquad
\operatorname{corr}\left(g_{jt}(\mathbf{x}), g_{jt}(\mathbf{x}')\right) = e^{-|\mathbf{x} - \mathbf{x}'| / \ell_g}
```

- $`g_{jt}`$ is a unit-variance random field, one per link (anchor $`j`$, tag $`t`$), over $`\mathbf{x}`$, the tag's and the anchor's positions stacked. With a fixed anchor it varies with the tag's position only. $`\ell_g`$ = `noise_field_length_m`.
- It's drawn once per link (64 random Fourier features) from `noise_field_seed` and the link's name, separately from the rest of the noise. By default it follows `random_seed`, so a new seed is a new room, or the same room with things moved; set `noise_field_seed` to keep one room across runs with fresh noise. The field is a statistical model of multipath, not a ray-traced one: it doesn't know where the walls are, and it doesn't reproduce a dataset's actual error map.
- The total spread is unchanged, but the noise becomes correlated in motion, changes faster on a faster tag, and is smaller around a still tag's offset (only the white part remains, around a constant $`\sigma\sqrt{f}\,g`$).
- The outlier zones act on top as before.
- On a still tag the field is each position's own persistent error. Santamaria-Pedrón et al.'s static surveys show it on both radios (link medians spreading by 8-13 cm around each anchor's, following the CIR's first path against its peak), and moving data show it in UTIL, Pfeiffer, TIERS and MILUV.
- *Limit:* in flight (UTIL, MILUV) the real correlation falls at the same rate as the field's but starts lower, as if part of the flight noise decorrelated within 0.1 m. One field with one length can't give that, and a lower share, tried on both presets, loses the noise level they were fitted on (still tags, clear links).
- Off by default ($`f = 0`$, which leaves the noise draw unchanged).

### Outlier zones

A link reads long in zones fixed in space: a share $`p_o`$ = `outlier_probability` of positions, by an excess of mean $`m_o`$ = `outlier_mean_cm`. In the measurement equations below this is the term

```math
o = m_o\,\frac{\left(h_{jt}(\mathbf{x}) - z\right)_+}{\varphi(z)/p_o - z}, \qquad z = \Phi^{-1}(1 - p_o),
```

where $`h_{jt}`$ is a second unit-variance field per link, built like the [noise field](#noise-field)'s (same length $`\ell_g`$, same room seed, independent of $`g_{jt}`$), and $`\Phi`$, $`\varphi`$ are the standard normal distribution and density. The link reads long wherever $`h`$ exceeds its $`1 - p_o`$ quantile, more so towards a zone's centre; dividing by the mean excursion above $`z`$ makes the excess average $`m_o`$, and its distribution is close to exponential. A tag passing through a zone gets a run of long readings, and the same ones again when it comes back: in UTIL's and Pfeiffer's flights, long readings come in runs (45-48 % of them in runs of 10 or more) and their rate at a place repeats between flights. A link with both ends still is affected too: a still tag inside a zone reads long all the time, which a static recording sees as that link's offset rather than as outliers. That is why UTIL's static tests show almost no outliers while its flights do, and their results are the same with or without zones. Real outliers occur with nothing moving as well (TIERS, Santamaria-Pedrón et al.'s static data) and while hovering (UTIL, LPS TWR). Off by default ($`p_o = 0`$). Please note this is an empirical term: it reproduces the error distribution, but the physical cause isn't established.

### Late lock

When a conductor blocks the direct path, a receiver in flight often times on a later, stronger path instead. With `late_lock_probability_per_db` $`k_l > 0`$ and `late_lock_mean_cm` $`m_l > 0`$, a link whose segment crosses a conductor, metal ($`\ell_{\text{metal}} > 0`$) or a vehicle's body (frame, motors, battery: its `base_link` collisions, $`\ell_{\text{body}} > 0`$), while either end moves (faster than 2 mm/s, fixed: a hovering SITL drone moves at 2-41 mm/s, a parked one at most 1 mm/s, and the replays give the same results with any threshold up to 2 mm/s), reads long in zones fixed in space:

```math
o_l = m_l\,\frac{\left(h^{l}_{jt}(\mathbf{x}) - z_l\right)_+}{\varphi(z_l)/p_l - z_l}, \qquad z_l = \Phi^{-1}(1 - p_l), \qquad p_l = \min\left(1,\ k_l L_d\right)
```

- $`h^{l}_{jt}`$ is a third unit-variance field per link, built like the [noise field](#noise-field)'s (same length $`\ell_g`$, same room seed, independent of the other two). As with the outlier zones, a blocked link reads long over a share $`p_l`$ of positions, by an excess of mean $`m_l`$, in runs that repeat when the tag returns.
- The share grows with the distance loss $`L_d`$: longer links lock late more often at the same geometry. It doesn't depend on how much of the body or the metal the segment crosses, only on whether it crosses.
- A body counts as a conductor here, but not in the [link budget](#link-budget): it adds no loss. The direct path through MILUV's drone is 2-4.5 dB weaker, against 10.7-15.7 dB behind UTIL's metal cabinet, so the 30 dB metal detour doesn't fit it, and its measured loss would stay below $`L_h`$. A trial that charged bodies as metal improved MILUV's spread slightly (noise W1 4.6 → 4.1 cm, within the replicates' range) but contradicts that measurement.
- Where it applies follows from geometry: the vehicle model's collision shapes, where the tag is mounted, and the obstacles tagged `metal`. A tag on top of the body, ranging to anchors above it, is never blocked by it. Vehicles are found as models carrying a UWB link; their main body is the link named `base_link`.
- Two datasets show it, both only in flight. On MILUV [11] (tags on a quadcopter's legs, below the rotors), links whose line passes through the carrier's own body at about rotor height read long 35-45 % of the time in flight, by up to 1 m, in runs; the lower part of their error distribution doesn't move, so it's a mixture, not a shift. Their share rises with link length, doesn't depend on speed, and is weaker on the ground (1.7 %). On UTIL [1], the leg blocked by a metal cabinet reads long by 1.5-2.1 m on about 25 % of its samples in flight, hovering included, in runs that repeat in place; the static tests behind the same cabinet have none. *Assumption*: the same values for other airframes, metal objects and radios.
- Added to the noise, like the outlier zones. Off by default ($`k_l = 0`$ or $`m_l = 0`$). `dwm1000_twr` sets $`k_l`$ = 0.045 per dB and $`m_l`$ = 40 cm (fitted on the drone body), `lps_tdoa` 0.035 per dB and 100 cm (fitted behind metal), both moving from 2 mm/s. On MILUV the real effect is wider than a body: drone-side lines that miss the body read long too, and steep lines through it rarely do, so the term reproduces about half of it (see [DWM1000 TWR preset](validation.md#dwm1000-twr-preset-dwm1000_twr)). Behind metal the real jumps cluster at about +1.7 m, while the zones' excess is spread out with the right mean.

### Deterministic bias

Each link also carries a deterministic range bias $`\beta`$ from its received power:

```math
\beta = k_P \left(L - L_P\right)
```

- **Received power** -- the DW1000 timestamps weaker signals later, so they read longer (Decawave APS011 [6], Section 3 and Table 2). This is modelled as linear in the loss: $`k_P (L - L_P)`$, with $`k_P`$ = `power_bias_cm_per_db` and $`L_P`$ = `power_bias_ref_loss_db`. $`L_P`$ is the loss at which the bias is zero: the loss at which the preset's offsets were measured, so that the offsets and the power bias don't count the same error twice (in TDOA it cancels between the two legs). It's 0 unless a preset sets it: `lps_tdoa` fits 0.98 cm/dB on UTIL's LOS distance test, `lps_twr` 0.99 on Pfeiffer's flights, `dwm1001dev_twr` 1.0 on TIERS's data and `dwm3000evb_twr` 0.6 on Santamaria-Pedrón et al.'s. `dws1000_twr` and `dwm1000_twr` measure none, and Eliko's changes sign between ground and flight, so `eliko_twr` keeps 0. APS011's curve saturates, so the linear form holds only over the fitted range (1-6.5 m).
- **Obstacles have no delay term of their own.** A dielectric slows the signal to $`c/\sqrt{\varepsilon_r}`$, but on UTIL's NLOS data, where the obstacles are mostly-hollow objects represented as solid boxes, that excess delay over-predicted their shifts. Metal has no bias parameter either. Its 30 dB detour loss already produces a received-power bias, which on UTIL's static tests reproduces metal's shift (-27.9 cm simulated against -28.1 cm real).

## TWR measurement

For anchor $`j`$ and tag $`t`$, the ground truth $`d_{jt}`$ is always published. With probability $`p`$ no simulated range is published that cycle; otherwise

```math
\tilde r_{jt} = \max\left(0,\ d_{jt} + n + o + \beta + b_{jt}\right), \qquad
n \sim \mathcal{N}(0, \sigma^2)
```

- With a [noise field](#noise-field), part of $`n`$ is fixed in space; its marginal distribution stays $`\mathcal{N}(0, \sigma^2)`$.
- $`o = o_m + o_l`$: the outlier zones' excess ([Outlier zones](#outlier-zones), written $`o`$ there) and the [late lock](#late-lock)'s.
- $`b_{jt}`$ is the pair's fixed offset. If the anchor or the tag has one set (`bias_cm` in the layout, see [Layout files](advanced_setup.md#layout-files)), $`b_{jt}`$ is the sum of the two, a missing one counting as 0, since a real TWR offset is both antenna delays together. Otherwise $`b_{jt} \sim \mathcal{U}(b_{\min}, b_{\max})`$, with $`b_{\min}, b_{\max}`$ = `bias_min_cm`, `bias_max_cm`, is drawn once per pair and kept for the whole run when `apply_pair_bias` is on (0 otherwise). Set offsets always apply. **Every preset centres $`b_{\min}, b_{\max}`$ on zero**: it models a system whose antenna delays have been calibrated, which takes one line-of-sight measurement at a known distance. What a preset keeps is the spread of offsets between units, which one common antenna delay can't remove. Each preset's measured mean is given in its [Calibration](validation.md#calibration) section; to simulate uncalibrated hardware, shift both bounds by it.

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
e_k = n_k + o_k + \beta_k + b_k
```

($`n_k`$ the leg's noise and $`o_k`$ its outlier and late-lock excess, as above; $`b_k`$ is anchor $`k`$'s offset if set in the layout, otherwise drawn once per anchor from $`\mathcal{U}(b_{\min}, b_{\max})`$ when `apply_pair_bias` is on. The tag's offset cancels in the difference.). For each pair $`(i, j)`$, the ground truth ([1], Eq. 1) and the measurement are

```math
d_{ij} = \lVert \mathbf{p}_t - \mathbf{a}_j \rVert - \lVert \mathbf{p}_t - \mathbf{a}_i \rVert, \qquad
\tilde d_{ij} = d_{ij} + e_j - e_i .
```

- **Legs are shared.** Each leg's arrival and error $`e_k`$ are drawn once per tag per cycle and enter every pair containing anchor $`k`$. A leg that drops out (probability $`p_k`$) loses all of those pairs that cycle: with `reference`, losing the reference leg loses every pair; with `consecutive`, losing one leg loses its two neighbouring pairs. Marginally, $`P(\text{lost}) = 1 - (1 - p_i)(1 - p_j)`$.
- **Errors are correlated across pairs**, as on real TDOA hardware: pairs sharing anchor $`k`$ share $`e_k`$ (with `reference`, $`\mathrm{Cov}(\tilde d_{ij}, \tilde d_{ik}) = \mathrm{Var}(e_i)`$, a correlation of 0.5 when all legs have equal $`\sigma`$; with `consecutive`, neighbouring pairs correlate by -0.5, and the ring's values sum to zero).
- **NLOS biases keep their sign.** NLOS on anchor $`j`$'s leg pushes up the pair where $`j`$ comes second ($`\tilde d_{ij}`$) and pulls down the pair where it comes first ($`\tilde d_{jk}`$); with `reference`, NLOS on the reference leg pulls *every* pair down.
- The tag's own antenna delay cancels in the difference, which is why the persistent bias is per anchor ($`b_j - b_i`$), not per pair.
- For LOS legs, $`\mathrm{Var}(\tilde d_{ij}) = \sigma_i^2 + \sigma_j^2`$, which is why `lps_tdoa` derives its per-link $`\sigma`$ as the measured TDOA spread divided by $`\sqrt{2}`$. Both modes share the same per-link model, but its values can differ between modes on the same hardware: on one Loco Positioning installation, TDOA legs were noisier than TWR ranges (see [A second installation](validation.md#a-second-installation)), so each mode has its own preset.

## Parameter reference

*Kind* says what a parameter describes, and so what to refit for your own system:
- **Radio**: the hardware and firmware (module, antenna, channel, ranging scheme). Keep the value from the preset for your hardware.
- **Environment**: the room and the installation (layout, multipath, obstacles). Refit it from your own data.
- **Mixed**: both, in one value.
- **Setup**: your choice, not a property of the system.

Each preset comes from one system in one environment, so the split is the physics' expectation, not something the data separate (see [Calibration](validation.md#calibration)).

| Parameter | Symbol or role | Kind | Default |
| --- | --- | --- | --- |
| **Ranging mode and topics** | | | |
| `uwb_mode` | `twr` or `tdoa` | Setup | `twr` |
| `tdoa_pairing` | TDOA anchor pairs: `reference` (all against the lowest id) or `consecutive` (each against the next, as LPS TDoA2) | Setup | `reference` |
| `topic`, `ground_truth_topic` | TWR measurements, ground truth | Setup | `/uwb_gz_simulator/distances`, `/uwb_gz_simulator/distances_ground_truth` |
| `update_rate_hz` | measurement rate, 1-75 Hz | Setup | `10.0` |
| `tdoa_topic`, `tdoa_ground_truth_topic` | TDOA measurements, ground truth | Setup | `/uwb_gz_simulator/tdoa`, `/uwb_gz_simulator/tdoa_ground_truth` |
| **Link budget** | | | |
| `path_loss_exponent` | $`n`$: how fast the signal weakens with distance in the room (2 in free space; below 2 in a corridor that guides it) | Environment | `2.0` |
| **Noise** | | | |
| `min_noise_stddev_cm` | $`\sigma_{\min}`$; with a noise field, its white part $`\sigma_{\min}\sqrt{1-f}`$ is the radio's and the rest the room's | Mixed | `12.0` |
| `snr_noise_loss_db` | $`L_s`$ (0 = flat in distance) | Radio | `0.0` |
| `hard_nlos_loss_db`, `nlos_noise_doubling_db` | $`L_h`$, $`L_2`$ (0 = flat): how the receiver's first-path detection degrades behind obstacles | Radio | `4.0`, `29.0` |
| `outlier_probability`, `outlier_mean_cm` | $`p_o`$, $`m_o`$ | Environment | `0.0`, `30.0` |
| `noise_field_share`, `noise_field_length_m` | $`f`$ (0-1), $`\ell_g`$ ([Noise field](#noise-field)) | Mixed, Environment | `0.0`, `0.5` |
| **Dropout** | | | |
| `max_link_loss_db` | $`L_{\max}`$ | Radio | `37.5` |
| `min_dropout_probability` | $`p_{\min}`$ | Radio | `0.02` |
| `dropout_center_loss_db`, `dropout_width_db` | $`L_c`$, $`w`$ | Radio | `35.5`, `1.4` |
| `enable_nlos_dropout` | dropout reads $`L_d + L_{\text{obs}}`$ instead of $`L_d`$ | Environment | `false` |
| **Obstacles** | | | |
| `nlos_endpoint_margin_m` | ignored length at each segment end | Setup | `0.02` |
| `late_lock_probability_per_db`, `late_lock_mean_cm` | $`k_l`$, $`m_l`$ ([Late lock](#late-lock)): the receiver, the airframe and the metal around it | Mixed | `0.0`, `0.0` |
| **Materials** | | | |
| `enable_material_attenuation` | material tags on/off | Setup | `false` |
| `carrier_frequency_ghz` | $`f`$ (DW1000 channel 2) | Radio | `4.0` |
| `material_<name>_permittivity` | $`\varepsilon_{r,m}`$ of a [custom material](#custom-materials) (required) | Environment | -- |
| `material_<name>_loss_tangent` | $`\tan\delta_m`$ of a [custom material](#custom-materials) (required); $`\alpha_m`$ is computed from it at $`f`$ | Environment | -- |
| `material_metal_detour_loss_db` | $`L_{\text{metal}}`$ | Environment | `30.0` |
| **Persistent bias** | | | |
| `apply_pair_bias` | random persistent bias on/off (offsets set in the layout always apply) | Setup | `false` |
| `bias_min_cm`, `bias_max_cm` | $`b_{\min}`$, $`b_{\max}`$: the spread of antenna delays between units | Radio | `-27.0`, `20.0` |
| `power_bias_cm_per_db` | $`k_P`$ | Radio | `0.0` |
| `power_bias_ref_loss_db` | $`L_P`$: the loss at which the offsets were measured (zero power bias) | Radio | `0.0` |
| `random_seed` | noise/bias seed; `0` = fixed default seed | Setup | `0` |
| `noise_field_seed` | the [noise field](#noise-field)'s seed (the room); `0` = `random_seed` | Setup | `0` |

Custom materials aren't shown in the setup GUI; add them to a preset by hand. The built-in materials' values are fixed (see the [Material table](#material-table)).

## Material table

Attenuation rates $`\alpha`$ (dB/m) at DW1000 channels 2 and 5, and relative permittivity:

| Material | $`\varepsilon_r`$ | $`\alpha`$, 4 GHz | $`\alpha`$, 6.5 GHz | Source |
| --- | ---: | ---: | ---: | --- |
| `generic` (untagged) | 2.73 | 31.0 | 48.8 | plasterboard's rate |
| `plasterboard` | 2.73 | 31.0 | 48.8 | ITU-R P.2040 |
| `concrete` | 5.24 | 97.7 | 142.8 | ITU-R P.2040 |
| `wood` | 1.99 | 24.1 | 40.5 | ITU-R P.2040 |
| `glass` | 6.31 | 15.0 | 28.8 | ITU-R P.2040 |
| `plastic` | 2.50 | 5.8 | 9.3 | $`\tan\delta = 0.01`$ |
| `cardboard` | 1.20 | 1.2 | 1.9 | $`\tan\delta = 0.003`$ (mostly air) |
| `foam` | 1.05 | 0.2 | 0.3 | $`\tan\delta = 0.0005`$ |
| `metal` | -- | -- | -- | detour: 30 dB loss |

The plastic, cardboard and foam loss tangents and the 30 dB metal detour loss aren't from a standard: they're assumptions, tested on UTIL's NLOS objects and flights. Some resulting links with `eliko_twr`'s curves:

| Link | $`L_{\text{obs}}`$ (dB) | $`L`$ (dB) | Regime | $`\sigma`$ (cm) | $`p`$ |
| --- | ---: | ---: | --- | ---: | ---: |
| LOS, 5 m / 40 m / 70 m | 0 | 14.0 / 32.0 / 36.9 | LOS | 12.0 | 0.020 / 0.115 / 0.908 |
| plasterboard 0.1 m, 5 m | 3.1 | 17.1 | Soft NLOS | 12.0 | 0.020 |
| wood 0.3 m, 5 m | 7.2 | 21.2 | Hard NLOS | 13.0 | 0.020 |
| concrete 0.2 m, 5 m | 19.5 | 33.5 | Hard NLOS | 17.4 | 0.020 |
| metal, 5 m | 30.0 | 44.0 | Hard NLOS | 22.3 | 0.020 |
| generic 1.0 m, 3.7 m | 31.0 | 42.4 | Hard NLOS | 22.9 | 0.020 |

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
10. P. Torrico Morón, S. Salimpour, L. Fu, X. Yu, J. Peña Queralta, T. Westerlund, "Benchmarking UWB-Based Infrastructure-Free Positioning and Multi-Robot Relative Localization: Dataset and Characterization", *IEEE Sensors Applications Symposium (SAS)*, 2023. https://ieeexplore.ieee.org/document/10254018/. Data: https://github.com/TIERS/uwb-relative-localization-dataset
11. M. A. Shalaby, S. S. Ahmed, N. Dahdah, C. C. Cossette, J. Le Ny, J. R. Forbes, "MILUV: A Multi-UAV Indoor Localization dataset with UWB and Vision", *IJRR*, vol. 45, no. 11, 2026. https://doi.org/10.1177/02783649251405898. Website: https://www.decar.ca/miluv/. Data: https://doi.org/10.25452/figshare.plus.28386041.v1
12. S. Gezici, H. V. Poor, "Position Estimation via Ultra-Wide-Band Signals", *Proceedings of the IEEE*, vol. 97, no. 2, pp. 386-403, 2009. https://doi.org/10.1109/JPROC.2008.2008840 (preprint: https://arxiv.org/abs/0807.2730)
13. A. Liu, S. Lin, J. Wang, X. Kong, "A Method for Non-line of Sight Identification and Delay Correction for UWB Indoor Positioning", *IEEE Conference on Industrial Electronics and Applications (ICIEA)*, 2022, pp. 9-14. https://opus.lib.uts.edu.au/handle/10453/165671
14. D. Neirynck, M. O'Duinn, C. McElroy (DecaWave), *Characterisation of the NLOS Performance of an IEEE 802.15.4a Receiver*. https://qorvo.com/resources/d/characterisation-of-the-nlos-performance-of-an-ieee-802-15-4a-receiver
