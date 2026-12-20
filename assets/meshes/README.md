# Meshes derived from Pollen's design files

Convex pieces and hulls computed from the Reachy Mini meshes shipped in the `reachy_mini` package (1.15.1). They are
Pollen Robotics' geometry, decomposed or re-hulled by this study; they carry Pollen's licence, not the repository's
(see [LICENSE.md](LICENSE.md)).

| folder | what | made by |
|---|---|---|
| `shell_rim_60/` | 60 convex pieces of the visual shell near the rim (the `rim60` profile of `reachy_collision`) | `experiments/02_convex_geometry/decompose.py shell --threshold 0.02` |
| `shell_rim_174/` | 174 finer pieces of the same band (comparison only) | `decompose.py shell --threshold 0.01` |
| `head_lower/` | 39 pieces of the lower head (not adopted) | `decompose_head.py` |
| `deep_sleep/` | the head at mini-deep-sleep's deepest frame, visual mesh and exact hull, for the deck | `deep_sleep.py` |

Each folder holds one STL per piece (body_down frame for the shell, metres) and `all_pieces.obj` for display. The
method and the measurements are in [experiments/02_convex_geometry](../../experiments/02_convex_geometry/README.md).
`reachy_collision` reads `shell_rim_60/` in a checkout of this repository; an installed package builds the same pieces
from the installed meshes instead (`python -m reachy_collision.build_geometry`).
