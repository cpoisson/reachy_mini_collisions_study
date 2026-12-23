"""Head/shell collision protection for Reachy Mini apps (community project, not affiliated with or endorsed
by Pollen Robotics). This is the study's library; an app uses the package, ``reachy_mini_safeshell``:

    import reachy_mini_safeshell as safeshell

    verdict = safeshell.check("curious1")     # OK / near the margin / hits the model
    traj = safeshell.adjust("dying1")         # filtered library move (cached on disk)
    safeshell.play(traj, mini)                # set_target loop through the reachy_mini SDK
    safe = safeshell.guard(mini)              # live targets: once, before the control loop
    sent = safe.set_target(head_pose, antennas, body_yaw)

Study API: ``reachy_collision.api`` (the package's first version, where ``adjust`` is ``protect``), ``Envelope``
(signed head/shell clearance), geometry profiles, frames.
"""

__version__ = "0.1.0"

# ``check`` (the function) is exported by reachy_mini_safeshell; here ``reachy_collision.check`` stays the checker module
from .api import SafePoseFilter, Verdict, load, play, protect, to_dataset  # noqa: E402
from .envelope import Contact, Envelope  # noqa: E402
from .frames import body_to_world, pose_from_xyzrpy, world_to_body, xyzrpy_from_pose  # noqa: E402
from .geometry import GeometryProfile, available_profiles, get_profile, load_manifest, register_profile  # noqa: E402
from .moves import Trajectory  # noqa: E402

__all__ = ["Contact", "Envelope", "GeometryProfile", "SafePoseFilter", "Trajectory", "Verdict", "available_profiles",
           "body_to_world", "get_profile", "load", "load_manifest", "play", "pose_from_xyzrpy", "protect",
           "register_profile", "to_dataset", "world_to_body", "xyzrpy_from_pose"]
