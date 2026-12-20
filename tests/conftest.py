"""Import paths for the tests: the repository root (reachy_collision, demo, robot), the shared ground-truth helpers
(experiments/shared) and the experiments whose modules the tests reuse (lag models, rods scene)."""

import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
for p in ("experiments/06_rods", "experiments/05_filter_v2", "experiments/03_lag_tracking", "experiments/shared", ""):
    if str(ROOT / p) not in sys.path:
        sys.path.insert(0, str(ROOT / p))
