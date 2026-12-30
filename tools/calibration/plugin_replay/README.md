# Replay harness

Runs the plugin's real code on a dataset's geometry, for the comparisons in [docs/validation.md](../../../docs/validation.md). `replay.py` writes its inputs and `compare.py` turns its output into the metrics and figures.

`harness` runs the plugin's real code without Gazebo's simulation loop, on static or moving setups: it builds the entities Gazebo would create (a world, one model and link per transceiver), calls the plugin's `Configure` and then `PreUpdate` at the preset's rate, and prints every measurement the plugin publishes: TWR ranges, or TDOA when the preset sets `uwb_mode: tdoa`. Obstacles come from a world file, so a replay sees the same ones as the demo using that world.

## Building

It needs the simulator container's Gazebo libraries. From the host, with the container running:

```
bash tools/calibration/plugin_replay/build.sh
```

The binary goes to `tools/calibration/plugin_replay/build/harness` (gitignored). It compiles `uwb_gazebo_plugin/UWBGazeboSystem.cpp` in, with warnings as errors like PX4's build, so rebuild it after any change to the plugin.

## Running

Inside the container:

```
harness <params.txt> <jobs.txt> <seconds>
```

- `params.txt`: the preset as one line of SDF elements, `<key>value</key>...` (booleans as `true`/`false`).
- `jobs.txt`: one job per line, `<setup file> <seed> <label>`. Each job builds a new plugin instance with `<random_seed>` set to the seed.
- Setup file: one transceiver per line, `anchor <id> x y z [bias_cm]` or `tag <id> x y z` (metres). One tag. The optional `bias_cm` is the anchor's fixed offset: the harness sets it on the anchor's link as `<uwb:bias_cm>`, as a world file would, and the plugin then uses it instead of a random pair offset. Instead of `x y z`, `track <file>` moves a transceiver along a recorded path: lines `t x y z` (s, m), interpolated linearly at each update. Lines `t x y z qx qy qz qw` also give the attitude (body to world), interpolated by slerp; every line of a track has it or none does. A line `carrier sx sy sz dx dy dz` mounts the tag on a vehicle body: a box of size `s` (m) centred at `d` from the tag in the body frame, built as the `base_link` of the tag's model, which is what the plugin's late lock tests. The track's attitude turns it. A line `field_seed <n>` sets the plugin's `noise_field_seed`, so setups of one room share a field. A line `world <file.sdf>` adds that world's models as obstacles, built as Gazebo builds them (model, link and collision entities with their poses, geometry and SDF, so `<uwb:material>` tags apply). Nested models and poses with `relative_to` are refused.
- `seconds`: simulated time per job.
- `HARNESS_VERBOSITY=3` in the environment shows the plugin's messages, such as each link's blocked lengths (default 1: errors only).

## Output

On stdout:

- `M <label> <anchor id> <t s> <true distance cm> <range cm>`: one line per published range, with its update's simulation time.
- `D <label> <anchor id> <t s> <true distance cm>`: one line per update whose range was dropped.
- `N <label> <anchor id> <updates> <published>`: per anchor, how many updates ran and how many ranges were published.

In TDOA mode the same lines describe anchor pairs, named `a<A>a<B>` in place of the anchor id and paired as the preset's `tdoa_pairing` sets (see [TDOA measurement](../../../docs/measurement_model.md#tdoa-measurement)): the true and measured values are the TDOA $`d_B - d_A`$ in cm.

The plugin stamps each message with its update's simulation time, so the harness matches ranges and true distances by stamp; in-process delivery is asynchronous. After a job's last update it waits until every update's true distance has arrived, or stops with an error.

## Random offsets

They are drawn per job. Each job is a new plugin instance, so with `apply_pair_bias: true` and no `bias_cm`, every setup gets new offsets. To replay a campaign where the same anchors serve every point, draw one offset per anchor and replicate and pass it as `bias_cm` in every setup of that replicate.
