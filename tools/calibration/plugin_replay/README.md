# Plugin replay harness

Runs the UWB plugin's real code, without Gazebo's simulation loop, on static setups, so a preset can be compared with the real data it was calibrated on. Shared by every preset's calibration scripts (`tools/calibration/<preset>/`).

`harness_twr` builds the entities Gazebo would create (a world, one model and link per transceiver), calls the plugin's `Configure` and then `PreUpdate` at the preset's rate, and prints every range the plugin publishes. TWR mode only; no obstacles.

## Building

It needs the container's Gazebo libraries. From the host, with the simulator's container running:

```
bash tools/calibration/plugin_replay/build.sh
```

The binary goes to `build/harness_twr` (gitignored). It compiles `uwb_gazebo_plugin/UWBGazeboSystem.cpp` in, so rebuild after any change to the plugin.

## Running

Inside the container:

```
harness_twr <params.txt> <jobs.txt> <seconds>
```

- `params.txt`: the preset as one line of SDF elements, `<key>value</key>...` (booleans as `true`/`false`).
- `jobs.txt`: one job per line, `<setup file> <seed> <label>`. Each job builds a new plugin instance with `<random_seed>` set to the seed.
- Setup file: one transceiver per line, `anchor <id> x y z [bias_cm]` or `tag <id> x y z` (metres). One tag. The optional `bias_cm` is the anchor's fixed offset: the harness sets it on the anchor's link as `<uwb:bias_cm>`, as a world file would, and the plugin then uses it instead of a random pair offset.
- `seconds`: simulated time per job.

Output, on stdout:

- `R <label> <anchor id> <true distance cm> <range cm>`: one line per published range.
- `N <label> <anchor id> <updates> <published>`: per anchor, how many updates ran and how many ranges were published (the rest were dropped).

**Random offsets are drawn per job.** Each job is a new plugin instance, so with `apply_pair_bias: true` and no `bias_cm`, every setup gets new offsets. To replay a campaign where the same anchors serve every point, draw one offset per anchor and replicate and pass it as `bias_cm` in every setup of that replicate.

**Seeds.** The plugin's random generator is `std::default_random_engine` (`minstd_rand0` in GCC's library, a linear congruential generator), whose first draws grow almost linearly with small consecutive seeds (1, 2, 3, ...). Use well-spread seeds, e.g. drawn from another generator.

## History

Written on 2026-11-18 for the `dwm3000evb_twr` replay (Figure 7 in `docs/measurement_model.md`) and recovered from that session's record after its working copy was lost. Since then: the optional `bias_cm` field (2026-12-18).
