"""reachy-mini-safeshell: head/shell collision protection for Reachy Mini apps.

Community project, not affiliated with or endorsed by Pollen Robotics.

    import reachy_mini_safeshell as safeshell

    traj = safeshell.protect("dying1")        # filtered library move, cached on disk
    print(safeshell.check("curious1"))        # OK / near the margin / hits the model
    f = safeshell.SafePoseFilter()            # per-tick filter for live targets
    safeshell.play(traj, mini)                # set_target loop through the reachy_mini SDK

This package re-exports the public API of ``reachy_collision`` (the implementation package).
"""

from reachy_collision import Envelope, Trajectory, __version__, available_profiles  # noqa: F401
from reachy_collision.api import SafePoseFilter, Verdict, check, load, play, protect, to_dataset  # noqa: F401

__all__ = ["Envelope", "SafePoseFilter", "Trajectory", "Verdict", "__version__", "available_profiles", "check", "load",
           "play", "protect", "to_dataset"]
