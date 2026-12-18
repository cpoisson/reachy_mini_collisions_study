"""``python -m reachy_mini_safeshell.check``: the move checker CLI (same as ``reachy-collision-check``)."""

import sys

from reachy_collision.check import main

if __name__ == "__main__":
    sys.exit(main())
