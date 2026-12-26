# All comparisons at once, and the ablation

Runs every preset's replay and comparison in one go, with the presets as they are (the baseline) or with one model term switched off (a variant), and checks each term's effect on metrics named in advance ([validation](../../../docs/validation.md#metrics)).

| File | What it is |
| --- | --- |
| `run.py VARIANT [--jobs A,B]` | Runs the jobs (below) with the variant's presets; skips jobs the variant doesn't change. Output: `build/<VARIANT>/` with `presets/`, `figures/<job>/`, `logs/` and `metrics.jsonl` (every reported metric). Inside the container |
| `variants.yaml` | The variants: preset values that switch a term off (`baseline` changes nothing) |
| `targets.yaml` | Per term: its variant, the jobs where it's active, and the metrics tied to its physics |
| `summarize.py VARIANT ... \| all` | Each term's targets, variant against baseline, with a verdict per metric and per term; also `build/<VARIANT>/summary.csv`. Host or container |

Jobs: `santamaria-dws1000`, `santamaria-dwm3000evb`, `tiers`, `pfeiffer`, `util-static`, `util-flights`, `miluv`, `miluv-lps_twr` (out of sample), `eliko`: each the dataset's own replay and comparison scripts, unchanged. The datasets are read from `UWB_DATA_DIR` (default `/home/jazzy/datasets`).

How it works:

- `run.py` writes modified copies of every preset and points the replays at them (`UWB_PRESETS_DIR`, read by `plugin_replay/replay.py`); the comparisons save figures to the variant's folder (`UWB_FIGURE_DIR`) instead of `docs/images/`, and append every metric to a JSON file (`UWB_METRICS_JSON`; `plugin_replay/compare.py`, `figure_path` and `record`).
- Every replay has a fixed master seed, so a variant sees the same random draws as the baseline: their difference is the term's.
- Replays write to their usual build folders, so after a variant run those hold the variant's output; run `baseline` again to restore them.
- Verdict (`summarize.py`): a distance metric (W1, KS) is worse if the variant's median is above the baseline's 95th percentile over replicates; any other metric is worse if the variant's median leaves the baseline's 5-95 % range and moves away from the real value. A term is significant if any of its targets is worse in any of its jobs.

Typical use, inside the container (`/home/jazzy/ros2_ws/src/UWBPX4Sim/tools/calibration/ablation`):

```
source /opt/ros/jazzy/setup.bash      # the TIERS replay reads a ROS 2 bag
python3 run.py baseline
python3 run.py no_noise_field
python3 summarize.py no_noise_field
```

The repo files belong to the host user, so run `run.py` as root (`docker exec -u 0 -e HOME=/tmp ...`) and give the outputs back afterwards (`chown -R` on `build/` and the replays' build folders); `summarize.py` needs no numpy and runs on the host. A term's target count includes the jobs the variant didn't rerun, which read the baseline and so always tie.

- **NLOS folding** has no preset value to switch it off. Its variant (`no_folding`) names its own harness and jobs (`harness`, `jobs` in `variants.yaml`; the harness reaches the replays as `UWB_HARNESS`), built from a patch kept outside the repo, in `build/no_folding/` (`build.sh` there). The soft and hard NLOS regimes have no parameter of their own: they follow from the noise ramp and the dropout curve.
- **NLOS dropout** is checked the other way round (`nlos_dropout_on`, UTIL): the presets that have it on have no obstacles in their data.
- **The NLOS threshold** is swept rather than switched off (`nlos_threshold_0`, `nlos_threshold_6`, on `lps_tdoa` only, the one preset whose jobs have obstacles).
- **No refit:** a variant changes one term and keeps every other value, so it measures what the term does in the current calibration. Some terms were fitted together (folding and the metal detour; the noise field and $`\sigma_{\min}`$; the outlier zones and the field). A term that is proposed for dropping or merging is judged again with its coupled parameter refitted, under the revert rule.
