#!/usr/bin/env python3
"""Step 4: real against simulated (03_replay.py's output), for dwm3000evb_twr.

See tools/calibration/plugin_replay/compare.py for the checks. The real
errors are the rebuilt ranges without the corrupted exchanges (dataset.py),
with no offset removed: the DW3000's antenna delays were calibrated, and the
preset keeps the anchors' measured mean (-1.2 cm).

Saves docs/images/dw3000_static.png (Figure 7). Runs inside the container.

Usage: python3 04_compare.py [path/to/data.zip]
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
                HERE.parents[2] / "docs" / "images" / "dw3000_static.png")
