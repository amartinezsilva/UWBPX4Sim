# Measurement model

New to UWB? Start with [UWB basics](uwb_basics.md), which explains ranging, TWR and TDoA, and the usual setups.

The `UWBGazeboPlugin` system simulates UWB measurements between anchors and tags with a **link budget**. At every update (`update_rate_hz`, 10 Hz by default) it computes, for each tag-anchor link, the excess loss $`L`$ (in dB) from free-space path loss plus every obstacle the line of sight crosses. The distance part sets the dropout probability $`p`$, the obstacle part scales the noise, and the whole $`L`$ the received-power bias. It then publishes a ground truth and a simulated measurement: one link per TWR range, two links per TDOA value. Because distance and obstacles add up in the same dB budget, their relative influence follows from physical magnitudes: doubling the distance costs 6 dB, a 25 cm interior wall about 8 dB, and a 20 cm concrete wall about 20 dB (at 4 GHz).

Parameters are introduced below as `code` next to the symbol they set; all of them are listed in [Parameter reference](#parameter-reference). They live in a preset under `uwb_gazebo_plugin/presets/` (a plain `key: value` file; keys left out use the compiled-in defaults), which `./setup_simulator.sh` syncs into the plugin's block in PX4's `server.config` on every run -- pick one with `--params <name>`, in the setup GUI's "Plugin Parameters" tab, or from the terminal picker. The seven shipped presets, one per system and mode, are listed with their hardware and data in the [README](../README.md#calibration-datasets); `eliko_twr` is the default under `-y`. How each was calibrated is in [Calibration](validation.md#calibration). They are read-only from the GUI: tune one and save it under a new name.

## Contents

- [Ranging modes and topics](#ranging-modes-and-topics)
- [Measurement rate](#measurement-rate)
- [Link geometry and budget](#link-geometry-and-budget)
  - [Link geometry](#link-geometry)
  - [Link budget](#link-budget)
- [Error of one link](#error-of-one-link)
  - [Noise](#noise)
  - [Multipath effects](#multipath-effects): [direct path detected](#direct-path-detected-multipath-error), [direct path not detected](#direct-path-not-detected)
  - [Power bias](#power-bias)
  - [Fixed offset](#fixed-offset)
  - [Dropout](#dropout)
- [TWR measurement](#twr-measurement)
- [TDOA measurement](#tdoa-measurement)
- [Parameter reference](#parameter-reference)
- [Material table](#material-table)
- [Custom materials](#custom-materials)
- [Options without evidence](#options-without-evidence)
- [References](#references)

How each preset was calibrated and how well it reproduces real data is on a separate page: [Preset calibration and validation](validation.md).

## Ranging modes and topics

`uwb_mode` selects the ranging scheme for the whole simulation:

- **`twr`** (default) -- one range per anchor-tag pair, published on `<topic>/aItJ` and `<ground_truth_topic>/aItJ` (anchor `I`, tag `J`; defaults `/uwb_gz_simulator/distances[_ground_truth]`). The offboard nodes re-package them into `eliko_messages/DistancesList`, the same format as the real Eliko driver.
- **`tdoa`** -- differences of distances between anchor pairs (downlink TDoA, as in Bitcraze's Loco Positioning System), paired as `tdoa_pairing` sets (see [TDOA measurement](#tdoa-measurement)), published on `<tdoa_topic>/aIaKtJ` and `<tdoa_ground_truth_topic>/aIaKtJ` (pair `I`, `K`, tag `J`; defaults `/uwb_gz_simulator/tdoa[_ground_truth]`). There's no `eliko_messages` equivalent, so these stay on GZ topics only.

## Measurement rate

`update_rate_hz` sets how often every link is measured, from 1 to 75 Hz (default 10 Hz); values outside are clamped with a warning. Updates follow simulation time on a fixed schedule, so the rate is exact even when it doesn't divide the physics step.

- **Hardware limit:** Eliko tags update at up to 75 Hz [2]. Bitcraze doesn't publish per-mode rates for its Loco Positioning System; one user reports about 62.5 updates per second with TDoA2 and 8 anchors [3].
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
- $`\ell_{\text{body}}`$ -- chord length through the vehicles' `base_link`s (the carrier's own included). It adds no loss; it decides, with metal, where [shadowing](#direct-path-not-detected) applies.

### Link budget

```math
L = \underbrace{10\, n \log_{10} \max(d, 1\,\mathrm{m})}_{L_d} \;+\; \underbrace{\sum_{m} A_m(\ell_m)}_{L_{\text{obs}}},
\qquad
A_m(\ell) = \begin{cases} \alpha_m\, \ell & \text{dielectrics} \\ L_{\text{metal}} & \text{metal},\ \ell > 0 \end{cases}
```

Each material contributes $`A_m(\ell_m)`$, from the length $`\ell_m`$ the line crosses in it: a dielectric loses $`\alpha_m`$ per metre, while metal, which the signal can't penetrate, costs a fixed detour once crossed.

- $`L_d`$ is free-space path loss relative to 1 m, with path-loss exponent $`n`$ = `path_loss_exponent` (2 in free space).
- $`\alpha_m`$ is material $`m`$'s attenuation rate in dB/m at the carrier frequency $`f`$ = `carrier_frequency_ghz`. For ITU-R P.2040 [4] building materials (concrete, plasterboard, wood, glass), with relative permittivity $`\varepsilon_r = a`$ and conductivity $`\sigma_c = c\, f^{d}`$ S/m from that recommendation's Table 3, $`\alpha = 1636\, \sigma_c / \sqrt{\varepsilon_r}`$; for the other dielectrics, $`\alpha = 90.96\, f\, \sqrt{\varepsilon_r}\, \tan\delta`$ from their loss tangent. The resulting rates are in the [Material table](#material-table). For what these parameters mean and how the rate grows with carrier frequency, see [UWB basics: Signals through obstacles](uwb_basics.md#signals-through-obstacles). Built-in materials can't be changed; to use other values, define a [custom material](#custom-materials) under a new name.
- Metal isn't penetrated (see [UWB basics](uwb_basics.md#signals-through-obstacles)): the first path detours around it, costing $`L_{\text{metal}}`$ = `material_metal_detour_loss_db` (30 dB, see the [Material table](#material-table)) once per link, however many metal obstacles it crosses.
- The vehicles' own bodies add no loss, so they never make a link NLOS: what they do is modelled as [shadowing](#direct-path-not-detected).

A link is **LOS** if its line crosses no obstacle ($`L_{\text{obs}} = 0`$) and **NLOS** otherwise. The NLOS regime depends on the obstacle alone, not on distance:

| Regime | Condition | Effect |
| --- | --- | --- |
| LOS | $`L_{\text{obs}} = 0`$ | distance only |
| Soft NLOS | $`0 < L_{\text{obs}} < L_h`$ | power bias only; $`\sigma`$, $`p`$ unchanged |
| Hard NLOS | $`L_{\text{obs}} \ge L_h`$ | power bias; $`\sigma`$ doubles every $`L_2`$ dB above $`L_h`$; behind metal, [shadowing](#direct-path-not-detected) while moving; $`p`$ unchanged |

With $`L_h`$ = 4 dB, soft NLOS covers light obstacles (cardboard, foam, up to about 13 cm of plasterboard); furniture, walls and metal are hard. Obstacles add noise and bias but don't drop measurements: dropout follows distance alone, and a link goes silent only when $`L_d \ge L_{\max}`$. In UTIL's flights, metal-blocked pairs keep 78-99 % of their sample rate. A 1.2 m generic wall (37 dB) still measures, with $`\sigma`$ 2.2 times its LOS value. The [Material table](#material-table) lists more examples by material.

## Error of one link

Each link measures its true distance $`d`$ plus four error terms, or nothing at all if it drops out:

```math
\tilde r = d + n + u + \beta + b \quad \text{with probability } 1 - p
```

| Term | What it is | Changes with |
| --- | --- | --- |
| $`n`$, [noise](#noise) | Receiver noise plus the multipath error; long or short | Every measurement, and position |
| $`u`$, [undetected-path excess](#direct-path-not-detected) | The receiver misses the direct path and times a later one; long only, 0 in most places | Position |
| $`\beta`$, [power bias](#power-bias) | Weaker signals are timestamped later | Distance and obstacles |
| $`b`$, [fixed offset](#fixed-offset) | Antenna delays left after calibration | Nothing: constant for the whole run |
| $`p`$, [dropout](#dropout) | Probability that the link gives no measurement | Distance |

Both ranging modes are built from this error: [TWR](#twr-measurement) publishes $`\tilde r`$ itself, [TDOA](#tdoa-measurement) the difference between two links.

### Noise

The noise of a link is the sum of two independent parts, both zero-mean Gaussian:

```math
n = \kappa \left(\sigma_r\, \eta + \sigma_{mp}\, g(\mathbf{x})\right),
\qquad
\kappa = 2^{\max(0,\ L_{\text{obs}} - L_h) / L_2}
```

- **Receiver noise**, $`\sigma_r`$ = `receiver_noise_stddev_cm`: $`\eta \sim \mathcal{N}(0, 1)`$ is new at every measurement (timestamp jitter, clocks, thermal noise). It's what a still tag shows.
- **[Multipath error](#direct-path-detected-multipath-error)**, $`\sigma_{mp}`$ = `multipath_stddev_cm`: $`g(\mathbf{x})`$ is fixed in space, so it only changes as an end moves.

A moving tag sees both, with total standard deviation $`\sigma = \kappa\sqrt{\sigma_r^2 + \sigma_{mp}^2}`$.

- **Telling them apart:** measure $`\sigma_r`$ as a still tag's spread, and $`\sigma_{mp}`$ from how much the error changes between positions. That second part also takes in anything else that depends on position, such as survey errors, so it's an upper bound on the multipath. Where the data can't separate them (`eliko_twr`), $`\sigma_r`$ holds the total.
- **Line of sight:** $`\kappa = 1`$, and the noise is the same at any distance: every dataset's static LOS noise stays flat, out to 63 m (`dws1000_twr`'s grows mildly, a known limit).
- **Hard NLOS:** beyond $`L_h`$ = `hard_nlos_loss_db` of obstacle loss, both parts double every $`L_2`$ = `nlos_noise_doubling_db` dB ($`L_2 = 0`$ keeps them flat). 4 and 29 dB are fitted on UTIL's static obstacles (metal's spread: +2.3 cm simulated, +1.9 cm real); *Assumption:* the same values in the other presets.

### Multipath effects

Indoors the signal arrives along many paths, and the receiver times whichever it detects first. Multipath causes two kinds of error [10]: the direct path is detected but distorted, or it isn't detected at all.

| Direct path | What happens | Size | Parameters |
| --- | --- | --- | --- |
| [Detected](#direct-path-detected-multipath-error): multipath error | Reflections arriving within the radio's resolution blur its pulse and shift where it's detected | cm, long or short, at every position | `multipath_stddev_cm`, `multipath_length_m` |
| [Not detected](#direct-path-not-detected), in line of sight | It's missed with nothing in the way, and a later path is taken for it | tens of cm, long only, at some places | `undetected_path_probability`, `undetected_path_mean_cm` |
| [Not detected](#direct-path-not-detected), shadowing | A body or metal on the line weakens it, and a later, stronger path is detected | tens of cm to 2 m, long only, at some places | `shadowing_probability_per_db`, `shadowing_mean_cm` |

The multipath error is part of the [noise](#noise) $`n`$. An undetected direct path adds an excess $`u = u_{\text{los}} + u_{\text{sh}}`$ on top, zero wherever the direct path is detected. They are separate terms because one is small, symmetric and always there, and the other large, one-sided and only in places. Both are fixed in space: a tag passing the same spot gets the same error again.

#### Direct path detected: multipath error

Reflections that arrive within the radio's resolution (about $`c/B`$ = 0.6 m for a 500 MHz channel) shift where the receiver detects the direct path, by an amount set by the tag's and the anchor's positions in the room. So a tag passing the same spot twice gets almost the same error, which changes as the tag moves about half a metre. The plugin models it statistically, as $`\sigma_{mp}\, g`$, with $`g`$ a Gaussian field fixed in space:

```math
\mathrm{corr}\left(g_{jt}(\mathbf{x}), g_{jt}(\mathbf{x}')\right) = e^{-|\mathbf{x} - \mathbf{x}'| / \ell_g}
```

- $`g_{jt}`$ is a unit-variance random field, one per link (anchor $`j`$, tag $`t`$), over $`\mathbf{x}`$, the tag's and the anchor's positions stacked; $`\ell_g`$ = `multipath_length_m`. Off by default ($`\sigma_{mp} = 0`$).
- **Effect:** the error is correlated in motion and changes faster on a faster tag. A still tag sees only the receiver noise, around its position's own persistent error $`\sigma_{mp}\, g`$.
- **The room:** each link's fields (this one and those of the [undetected direct path](#direct-path-not-detected)) are drawn once (64 random Fourier features) from `room_seed`, by default `random_seed`: a new seed is a new room. Set `room_seed` to keep one room across runs with fresh noise. It's a statistical model of multipath, not ray tracing: it doesn't know where the walls are.
- **Evidence:** persistent errors per position on Santamaria-Pedrón et al.'s still tags (both radios, following the CIR's first path against its peak), and errors fixed in space on UTIL's, Pfeiffer et al.'s, TIERS's and MILUV's moving tags.
- *Limit:* in flight (UTIL, MILUV) the real correlation starts lower than the field's, as if part of it decorrelated within 0.1 m; one length can't give that.

#### Direct path not detected

When the direct path falls below the receiver's detection threshold, the receiver takes a later path for it and the range reads long. The plugin places these readings in zones fixed in space: a link reads long wherever a second unit-variance field $`h_{jt}(\mathbf{x})`$ (built like the multipath error's: same length $`\ell_g`$, same room seed, independent of it) exceeds its $`1 - p`$ quantile, by an excess of mean $`m`$:

```math
Z(h;\, p, m) = m\,\frac{\left(h - z\right)_+}{\varphi(z)/p - z}, \qquad z = \Phi^{-1}(1 - p)
```

with $`\Phi`$, $`\varphi`$ the standard normal distribution and density. A share $`p`$ of positions reads long, more so towards a zone's centre; the excess averages $`m`$ and is close to exponential. A tag passing through a zone gets a run of long readings, and the same ones again when it comes back. A still tag inside a zone reads long all the time, which a static recording sees as that link's offset.

**In line of sight**, on every link:

```math
u_{\text{los}} = Z\left(h_{jt}(\mathbf{x});\, p_{\text{los}},\, m_{\text{los}}\right)
```

with $`p_{\text{los}}`$ = `undetected_path_probability` and $`m_{\text{los}}`$ = `undetected_path_mean_cm`. Off by default ($`p_{\text{los}} = 0`$).

- **Evidence:** in UTIL's and Pfeiffer et al.'s flights, long readings come in runs (45-48 % in runs of 10 or more) and their rate at a place repeats between flights; UTIL's static tests show almost none, as the zones predict.
- **Cause:** plausible, not established. The term reproduces the error distribution, and on MILUV's clear links the long readings report a stronger path than the direct one, as shadowed links do.

**Shadowing**, on a link whose line crosses a conductor (a body or metal) while an end moves, and 0 otherwise:

```math
u_{\text{sh}} = Z\left(h^{\text{sh}}_{jt}(\mathbf{x});\, p_{\text{sh}},\, m_{\text{sh}}\right), \qquad p_{\text{sh}} = \min\left(1,\ k_{\text{sh}} L_d\right)
```

with $`k_{\text{sh}}`$ = `shadowing_probability_per_db`, $`m_{\text{sh}}`$ = `shadowing_mean_cm` and $`h^{\text{sh}}_{jt}`$ a field of its own, independent of $`g_{jt}`$ and $`h_{jt}`$. Off by default ($`k_{\text{sh}} = 0`$ or $`m_{\text{sh}} = 0`$).

- **When it applies:** the segment crosses metal ($`\ell_{\text{metal}} > 0`$) or a vehicle's body (its `base_link` collisions, $`\ell_{\text{body}} > 0`$), and either end moves faster than 2 mm/s (fixed: a hovering SITL drone moves at 2-41 mm/s, a parked one at most 1 mm/s). It depends on whether the segment crosses, not on how much.
- **Where it applies follows from geometry:** the vehicle model's collision shapes, where the tag is mounted, and the obstacles tagged `metal`. Vehicles are found as models carrying a UWB link, their body as the link named `base_link`. A tag on top of the body, ranging to anchors above it, is never blocked by it.
- **Longer links are shadowed more often:** $`p_{\text{sh}}`$ grows with the distance loss $`L_d`$.
- **A body is a conductor here but adds no loss** in the [link budget](#link-budget): the direct path through MILUV's drone is only 2-4.5 dB weaker, against 10.7-15.7 dB behind UTIL's metal cabinet, below $`L_h`$.
- **Evidence:** two datasets, both in flight. On MILUV, links through the drone's own body read long 35-45 % of the time, by up to 1 m, in runs, growing with link length; on UTIL, the leg behind a metal cabinet reads long by 1.5-2.1 m on about 25 % of its samples in flight, and never in the static tests behind the same cabinet. `dwm1000_twr` sets 0.045 per dB and 40 cm, `lps_tdoa` 0.035 per dB and 100 cm. *Assumption:* the same values for other airframes, metal objects and radios.
- **Limit:** on MILUV the real effect is wider than the body (drone-side lines that miss it read long too), so the term reproduces about half of it (see [DWM1000 TWR preset](validation.md#dwm1000-twr-preset-dwm1000_twr)).

### Power bias

Each link reads longer the weaker its signal, by a fixed amount for a given loss:

```math
\beta = k_P \left(L - L_P\right)
```

- **Received power:** the DW1000 timestamps weaker signals later, so they read longer (Decawave APS011 [5]); modelled as linear in the loss, with $`k_P`$ = `power_bias_cm_per_db`. APS011's curve saturates, so the line holds over the fitted range (1-16 m).
- $`L_P`$ = `power_bias_ref_loss_db` is the loss with zero bias: where the preset's offsets were measured, so the two don't count the same error twice. In TDOA it cancels between the legs.
- **Presets:** 0.6-1.0 cm/dB where the data shows a slope (Loco, DWM1001-DEV, DWM3000EVB), 0 where it doesn't (see each preset in [Calibration](validation.md#calibration)).
- **No separate obstacle delay:** the obstacle's loss already gives a power bias, which reproduces UTIL's metal shift (-27.9 cm simulated, -28.1 cm real). An explicit dielectric delay over-predicted UTIL's shifts.

### Fixed offset

The antenna delays of an anchor and a tag shift every range between them by a constant $`b`$, kept for the whole run:

- **Set in the layout:** give an anchor or a tag its own `bias_cm` (see [Layout files](advanced_setup.md#layout-files)). It always applies.
- **Drawn at random** otherwise, when `apply_pair_bias` is on (0 when it's off): $`b \sim \mathcal{U}(b_{\min}, b_{\max})`$, with $`b_{\min}, b_{\max}`$ = `bias_min_cm`, `bias_max_cm`.
- **In TWR, one per anchor-tag pair**, since a real offset is both antenna delays together. If either end has a set offset, $`b`$ is the sum of the two, a missing one counting as 0.
- **In TDOA, one per anchor:** the tag's own delay cancels in the difference.
- **Every preset centres $`b_{\min}, b_{\max}`$ on zero**: it models a system whose antenna delays have been calibrated, which takes one line-of-sight measurement at a known distance. What a preset keeps is the spread of offsets between units, which one common antenna delay can't remove. Each preset's measured mean is given in its [Calibration](validation.md#calibration) section; to simulate uncalibrated hardware, shift both bounds by it.

### Dropout

With probability $`p`$ a link gives no measurement in that cycle:

```math
p =
\begin{cases}
1 & L_d \ge L_{\max} \\
1 - (1 - p_{\min}) \left(1 - \dfrac{s(L_d)}{s(L_{\max})}\right) & \text{otherwise}
\end{cases}
\qquad
s(L_d) = \frac{1}{1 + e^{-(L_d - L_c)/w}}
```

- **Two independent causes**, hence the product: random packet loss, $`p_{\min}`$ = `min_dropout_probability` at any loss; and link failure as the budget runs out, a logistic $`s`$ centred at $`L_c`$ = `dropout_center_loss_db` with width $`w`$ = `dropout_width_db` (most of the rise within $`\pm 2w`$), stretched to reach 1 at $`L_{\max}`$ = `max_link_loss_db`, so $`p`$ rises into blackout without a jump.
- **$`p`$ reads $`L_d`$ only:** obstacles don't drop measurements (UTIL's metal-blocked pairs keep 78-99 % of their rate).

Figure 1 shows the noise and dropout curves.

![Noise standard deviation against obstacle loss and dropout probability against distance loss](images/link_budget_curves.png)

*Figure 1: Noise standard deviation against the obstacle loss, and dropout probability against the distance loss, with the `eliko_twr` values.*

## TWR measurement

Each range is one link. For anchor $`j`$ and tag $`t`$, the published range is the [link's](#error-of-one-link) true distance plus its error, never below zero:

```math
\tilde r_{jt} = \max\left(0,\ d_{jt} + n + u + \beta + b\right)
```

The ground truth $`d_{jt}`$ is published at every update; a link that drops out publishes no range in that cycle.

## TDOA measurement

Which anchor pairs $`(i, j)`$ are measured is set by `tdoa_pairing`:

- **`reference`** (default): every anchor $`j`$ against the anchor $`i`$ with the lowest numeric id, as in a centralised deployment.
- **`consecutive`**: each anchor against the next one in id order, and the last against the first ($`(0,1), (1,2), \dots, (N-1,0)`$), as in Loco Positioning's TDoA2, where anchors transmit in id-ordered slots and the tag differences consecutive arrivals.

Clock synchronisation isn't simulated. Each leg $`k`$ (tag to anchor $`k`$) is a [link](#error-of-one-link) of its own, with error

```math
e_k = n_k + u_k + \beta_k + b_k
```

For each pair $`(i, j)`$, the ground truth ([1], Eq. 1) and the measurement are

```math
d_{ij} = \lVert \mathbf{p}_t - \mathbf{a}_j \rVert - \lVert \mathbf{p}_t - \mathbf{a}_i \rVert, \qquad
\tilde d_{ij} = d_{ij} + e_j - e_i .
```

- **Legs are shared.** Each leg's arrival and error $`e_k`$ are drawn once per tag per cycle and enter every pair containing anchor $`k`$. A leg that drops out (probability $`p_k`$) loses all of those pairs that cycle: with `reference`, losing the reference leg loses every pair; with `consecutive`, losing one leg loses its two neighbouring pairs. Marginally, $`P(\text{lost}) = 1 - (1 - p_i)(1 - p_j)`$.
- **Errors are correlated across pairs**, as on real TDOA hardware: pairs sharing anchor $`k`$ share $`e_k`$ (with `reference`, $`\mathrm{Cov}(\tilde d_{ij}, \tilde d_{ik}) = \mathrm{Var}(e_i)`$, a correlation of 0.5 when all legs have equal $`\sigma`$; with `consecutive`, neighbouring pairs correlate by -0.5, and the ring's values sum to zero).
- **NLOS biases keep their sign.** NLOS on anchor $`j`$'s leg pushes up the pair where $`j`$ comes second ($`\tilde d_{ij}`$) and pulls down the pair where it comes first ($`\tilde d_{jk}`$); with `reference`, NLOS on the reference leg pulls *every* pair down.
- For LOS legs, $`\mathrm{Var}(\tilde d_{ij}) = \sigma_i^2 + \sigma_j^2`$, which is why `lps_tdoa` derives its per-leg noise as the measured TDOA spread divided by $`\sqrt{2}`$. Both modes share the same per-link model, but its values can differ between modes on the same hardware: on one Loco Positioning installation, TDOA legs were noisier than TWR ranges (see [A second installation](validation.md#a-second-installation)), so each mode has its own preset.

## Parameter reference

*Kind* says what a parameter describes, and so what to refit for your own system:
- **Radio**: the hardware and firmware (module, antenna, channel, ranging scheme). Keep the value from the preset for your hardware.
- **Environment**: the room and the installation (layout, multipath, obstacles). Refit it from your own data.
- **Radio and environment**: both, in one value that the data don't separate.
- **Setup**: your choice, not a property of the system.

The shipped presets tag each key the same way (`# radio`, `# environment`, ...). Each preset comes from one system in one environment, so the split is the physics' expectation, not something the data separate (see [Calibration](validation.md#calibration)).

The older names `min_noise_stddev_cm` (the total, split by `multipath_share`), `noise_field_*`, `outlier_*` and `late_lock_*` are still read, with a warning.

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
| `receiver_noise_stddev_cm` | $`\sigma_r`$: a still tag's noise (in `eliko_twr`, the total) | Radio | `12.0` |
| `hard_nlos_loss_db`, `nlos_noise_doubling_db` | $`L_h`$, $`L_2`$ (0 = flat): how the receiver's first-path detection degrades behind obstacles | Radio | `4.0`, `29.0` |
| `undetected_path_probability`, `undetected_path_mean_cm` | $`p_{\text{los}}`$, $`m_{\text{los}}`$ ([Direct path not detected](#direct-path-not-detected), in line of sight) | Environment | `0.0`, `30.0` |
| `multipath_stddev_cm`, `multipath_length_m` | $`\sigma_{mp}`$, $`\ell_g`$ ([Multipath error](#direct-path-detected-multipath-error)) | Environment | `0.0`, `0.5` |
| **Dropout** | | | |
| `max_link_loss_db` | $`L_{\max}`$ | Radio | `37.5` |
| `min_dropout_probability` | $`p_{\min}`$ | Radio | `0.02` |
| `dropout_center_loss_db`, `dropout_width_db` | $`L_c`$, $`w`$ | Radio | `35.5`, `1.4` |
| **Obstacles** | | | |
| `nlos_endpoint_margin_m` | ignored length at each segment end | Setup | `0.02` |
| `shadowing_probability_per_db`, `shadowing_mean_cm` | $`k_{\text{sh}}`$, $`m_{\text{sh}}`$ ([Shadowing](#direct-path-not-detected)): the receiver, the airframe and the metal around it | Radio and environment | `0.0`, `0.0` |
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
| `room_seed` | the room: seed of the [multipath error](#direct-path-detected-multipath-error) and the [undetected direct path](#direct-path-not-detected); `0` = `random_seed` | Setup | `0` |
| **[Options without evidence](#options-without-evidence)** (off in every preset) | | | |
| `snr_noise_loss_db` | $`L_s`$ (0 = flat in distance) | Radio | `0.0` |
| `enable_nlos_dropout` | dropout reads $`L_d + L_{\text{obs}}`$ instead of $`L_d`$ | Environment | `false` |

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

## Options without evidence

Two effects known from the literature or a datasheet, but not seen in any of the six datasets. Both are off in every preset, and the equations above leave them out.

### Noise growing with distance

`snr_noise_loss_db` $`L_s > 0`$ adds the part of the receiver noise limited by thermal noise: $`\sigma_r`$ becomes $`\sigma_r\sqrt{1 + 10^{(L_d - L_s)/10}}`$. The time-of-arrival error is bounded by $`c / (2\sqrt{2}\,\pi\,\beta\sqrt{\text{SNR}})`$ [7], so it grows as $`10^{L_d/20}`$, doubling every 6 dB. At $`L_s`$ the receiver noise is $`\sqrt{2}\,\sigma_r`$, and 2.2 times $`\sigma_r`$ at $`L_s + 6`$. Use it for a radio documented to grow, such as Eliko's 12 cm at short range and about 50 cm near 75 m [6] ($`L_s \approx`$ 25 dB), and fit it from a static survey's noise against $`L_d`$ (`tools/calibration/dws1000/03_noise.py`).

### Obstacles that drop measurements

`enable_nlos_dropout` lets $`p`$ read $`L_d + L_{\text{obs}}`$, so an obstacle can silence a link. Walls attenuate tens of dB [4], and a tag behind several walls can fail to range at all [8]; but the first path is detected through obstacles at far lower power than LOS sensitivity suggests [9], and on UTIL the option keeps 5-7 % of the metal-blocked readings against 78-99 % real. Use it for thick walls or floors between anchor and tag.

## References

1. W. Zhao, A. Goudar, X. Qiao, A. P. Schoellig, "UTIL: An Ultra-Wideband Time-Difference-of-Arrival Indoor Localization Dataset", *IJRR*, 2024. Data: https://github.com/utiasDSL/util-uwb-dataset
2. Eliko, *UWB RTLS: Ultra-Wideband Real-Time Location System* (tag update rate). https://eliko.tech/uwb-rtls-ultra-wideband-real-time-location-system/
3. Bitcraze discussion #1076 (TDoA2 update rate with 8 anchors, user report). https://github.com/orgs/bitcraze/discussions/1076
4. ITU-R Recommendation P.2040-3, *Effects of building materials and structures on radiowave propagation above about 100 MHz*.
5. Decawave, *APS011 Application Note: Sources of Error in DW1000 Based Two-Way Ranging (TWR) Schemes*, v1.0, 2014.
6. A. Martínez-Silva, D. Alejo, L. Merino, F. Caballero, "UWBPX4Sim: Ultra-Wideband simulator for multi-robot applications", Robot Meets Ranging workshop, ICRA 2026.
7. S. Gezici, H. V. Poor, "Position Estimation via Ultra-Wide-Band Signals", *Proceedings of the IEEE*, vol. 97, no. 2, pp. 386-403, 2009. https://doi.org/10.1109/JPROC.2008.2008840 (preprint: https://arxiv.org/abs/0807.2730)
8. A. Liu, S. Lin, J. Wang, X. Kong, "A Method for Non-line of Sight Identification and Delay Correction for UWB Indoor Positioning", *IEEE Conference on Industrial Electronics and Applications (ICIEA)*, 2022, pp. 9-14. https://opus.lib.uts.edu.au/handle/10453/165671
9. D. Neirynck, M. O'Duinn, C. McElroy (DecaWave), *Characterisation of the NLOS Performance of an IEEE 802.15.4a Receiver*. https://qorvo.com/resources/d/characterisation-of-the-nlos-performance-of-an-ieee-802-15-4a-receiver
10. B. Alavi, K. Pahlavan, "Modeling of the TOA-based distance measurement error using UWB indoor radio measurements", *IEEE Communications Letters*, vol. 10, no. 4, pp. 275-277, 2006.
