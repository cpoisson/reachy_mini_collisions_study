"""``python -m reachy_mini_safeshell.build_geometry``: build the rim60 shell pieces into the user cache."""

import sys

from reachy_collision.build_geometry import build, main  # noqa: F401

if __name__ == "__main__":
    sys.exit(main())
