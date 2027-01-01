#!/usr/bin/env python3
"""Step 3: replay the campaign's geometry through the plugin with dwm3000evb_twr.

Every lab and corridor point and the seven face-to-face distances, 20
replicates, each anchor keeping one offset at every point; see
tools/calibration/plugin_replay/replay.py. Output in build/replay/
(gitignored). Runs inside the container.

Usage: python3 03_replay.py [path/to/data.zip]
"""

import sys
from pathlib import Path

import dataset

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parent / "plugin_replay"))
import replay  # noqa: E402

if __name__ == "__main__":
    zip_path = Path(sys.argv[1]) if len(sys.argv) > 1 else dataset.DEFAULT_ZIP
    replay.run("dwm3000evb_twr", dataset, HERE / "build" / "replay", zip_path)
