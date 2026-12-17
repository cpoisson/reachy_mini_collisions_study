"""Head/shell collision envelope and reference safety filter for Reachy Mini.

    from reachy_collision import Envelope
    env = Envelope("pollen-coarse")
    c = env.clearance(head_pose_4x4, body_yaw)   # Contact(signed_mm, witness_head, witness_shell, normal, piece)

See README.md and docs/filter_b2a.md.
"""

from .envelope import Contact, Envelope
from .frames import body_to_world, pose_from_xyzrpy, world_to_body, xyzrpy_from_pose
from .geometry import GeometryProfile, available_profiles, get_profile, load_manifest, register_profile

__all__ = ["Contact", "Envelope", "GeometryProfile", "available_profiles", "body_to_world", "get_profile",
           "load_manifest", "pose_from_xyzrpy", "register_profile", "world_to_body", "xyzrpy_from_pose"]
__version__ = "0.1.0"
