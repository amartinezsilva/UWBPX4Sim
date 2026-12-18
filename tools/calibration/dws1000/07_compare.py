#!/usr/bin/env python3
"""Step 7: real against simulated (06_replay.py's output), for dws1000_twr.

See tools/calibration/plugin_replay/compare.py for the checks. Here:

- the real errors have the campaign's mean offset removed (+80.9 cm, the
  four anchors' mean at 2 m, 05_bias_offsets.py), since the preset sets it
  to zero (see the README);
- the noise is also compared without anchor 2 (about 3x noisier; the
  preset describes a typical unit).

Saves docs/images/dws1000_static.png. Runs inside the container.

Usage: python3 07_compare.py [path/to/data.zip]
"""

import sys
from pathlib import Path

import dataset

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parent / "plugin_replay"))
import compare  # noqa: E402

if __name__ == "__main__":
    zip_path = Path(sys.argv[1]) if len(sys.argv) > 1 else dataset.DEFAULT_ZIP
    compare.run(dataset, zip_path, HERE / "build" / "replay" / "sim.txt",
                HERE.parents[2] / "docs" / "images" / "dws1000_static.png",
                mean_offset_cm=80.9, split_anchor=2)
