# Draft issue for pollen-robotics/reachy_mini: coarse collision meshes vs the 1.15.1 visual meshes

> Draft, never sent. **Not planned** (2026-12-23): only the MuJoCo simulation uses the coarse meshes. The robot does not, and Placo's optional check uses boxes and cylinders. Kept for its measurements. Suggested title: **Coarse collision meshes: observations on one unit, and an offer of a finer rim decomposition**
> Tracked as E5 in [`docs/plan.md`](../plan.md).

Hello, and thank you for Reachy Mini and for publishing the URDF, the MuJoCo model and the collision meshes. That work is what made this comparison possible. We are studying head/shell contact on one Reachy Mini and used your coarse collision meshes as the starting point of a per-tick clearance check. While doing so we compared them with your visual meshes of the same release. Below are our observations, each with a command that reproduces it, and an offer to contribute what we built. Everything is offline geometry work on the released assets, run against `reachy_mini==1.15.1`.

Scope: the numbers describe the 1.15.1 assets. The contact labels mentioned in (d) come from one robot unit, so they may not carry over to other units or revisions. We may well be misreading the intended use of these meshes. Please correct us where that is the case.

## 1. Context: what the coarse meshes are used for

`descriptions/reachy_mini/urdf/assets/collision/coarse` has one convex hull for the head (`head_one_3dprint_collider_0.stl`, 70 vertices) and 7 convex blocks for the body's top shell (`body_top_3dprint_collider_front_0..2`, `back_0..3`).

- **MuJoCo.** `mjcf/reachy_mini.xml` places all 8 as collision geoms.
- **Placo (`--kinematics-engine Placo --check-collision`).** `robot_simple_collision.urdf` carries the same 8 placements, but in a commented-out block, with a note that Placo does not work well with complex shapes. The live `<collision>` elements there are 5 boxes and cylinders. So the coarse meshes are not what Placo checks in 1.15.1. We read the commented block as the record of how the meshes are placed.

Our study evaluates the coarse meshes with the GJK implementation in `coal`, placed as in that commented block, as a per-tick clearance check between the head and the shell rim.

## 2. Findings

All distances are in mm, in the body frame, for reachy_mini 1.15.1. "Rim band" means 0 to 25 mm below the local crest of the shell, which is not flat: about 150 mm at the front, 132 at the back, 100 at the sides. The gap is measured with rays between a model surface and the visual mesh surface (method: [`experiments/02_convex_geometry/README.md`](../../experiments/02_convex_geometry/README.md)).

Setup for every command: Python 3.12, `pip install -r requirements.txt trimesh coacd shapely networkx manifold3d rtree`, then from the repository root with `PYTHONPATH=.`. The full run takes a few minutes. The output of each command is in `experiments/02_convex_geometry/results/fit_coarse.txt` and `experiments/02_convex_geometry/results/eval_refined.txt`.

### (a) The head hull vs the 1.15.1 visual head

Over the lower 40 mm of the head, at the neutral pose, `head_one_3dprint_collider_0` is not a hull of the 1.15.1 head parts (`head_front`, `head_back`, `head_mic`, `glasses_dolder`, antenna holders, lens caps):

- The real head pokes out of the hull by up to **7.2 mm** (about 4.6 mm for `head_front` on the lower sides, 4.7 mm for the glasses holder).
- In other places the hull is bigger than the head by up to 12.9 mm (p95 3.8 mm); mean absolute gap 1.73 mm.
- For comparison, the exact convex hull of the same visual parts has 2,233 vertices, a mean gap of 0.29 mm, a p95 of 1.0 mm, and is never smaller than the head. It is bigger by up to 15.7 mm only in the lens hollows.

```sh
PYTHONPATH=. python experiments/02_convex_geometry/compare_to_pollen.py head
```

A possible explanation is that the hull was made for an earlier head revision (see question 2).

### (b) The 7 shell blocks vs the visual shell in the rim band

Compared with `body_top_3dprint.stl` (made watertight by removing one duplicated and one sliver face; `experiments/02_convex_geometry/geom.py`):

- The blocks sit **4.5 mm** from the real inner wall on average (p95 11 mm).
- They intrude into the opening by up to **13.7 mm**, at the back and back-right. They are 3.8 mm too small at most.
- At the front-right and the left, the block tops are below the real crest by up to 25 mm. Over the whole rim the median is 2.2 mm and the p95 is 6.3 mm. For example, the real contact point of one recorded run (lonely1) is at the front-right crest, z ≈ 145 mm, 4 mm above the block tops.
- 11 % of rays through the rim band pass through no block.
- Below the rim band, the blocks bulge up to 20 mm into the opening.
- Gaps between adjacent blocks are 0.9 to 3.3 mm (`experiments/02_convex_geometry/results/seams.txt`). We did not find these to matter for a head-sized convex shape.

```sh
PYTHONPATH=. python experiments/02_convex_geometry/compare_to_pollen.py shell
```

### (c) Placement comes from a commented-out block

Both the head and the shell placements for the coarse meshes are in a commented-out block of `robot_simple_collision.urdf` (shell: `xyz="0 0 0.195" rpy="5.72119e-18 0 -3.14159"`, head on `xl_330`: `xyz="-0.0535717 -0.0190178 0.0256147" rpy="1.79194 -1.01151 -1.23139"`). We used those values, and they agree with the poses in `mjcf/reachy_mini.xml` to within numerical precision. They also use the same origins as the matching visual meshes. So we think the placement itself is correct, and the differences in (a) and (b) are in the shapes. We mention (c) because the only URDF place that documents the placement is commented out.

```sh
PYTHONPATH=. python experiments/02_convex_geometry/compare_to_pollen.py placement
```

### (d) Effect on poses that Pollen's own motions use

Clearance is the shortest distance between the head shape and the nearest shell piece, negative when they overlap. Poses where the head retracts into the shell opening read as colliding with the coarse meshes, although the robot is meant to take them. Minimum over the frames:

| pose | coarse meshes | with the refined model of section 3 |
|---|---:|---:|
| SDK sleep pose | −5.9 | −0.8 |
| `waiting` (measured on our unit) | −4.8 | −1.7 |
| `mini-deep-sleep` (emotions library target) | −4.6 | −1.8 |
| `toc-toc-toc` (emotions library target) | −4.5 | −1.7 |

So the retract poses, which include sleep and mini-deep-sleep, read between −4.5 and −5.9 mm, i.e. "in collision". At the deepest frame of `mini-deep-sleep` (z −46 mm, pitch 29°), block `back_0` reaches 2.4 mm into the head hull, with material up to 8.9 mm away from the real wall (`experiments/02_convex_geometry/results/deep_sleep.txt`). The real visual meshes clear the shell there by only 0.4 mm, so this looks like model error, not contact.

```sh
PYTHONPATH=. python experiments/02_convex_geometry/compare_to_pollen.py rest
```

The refined values are not zero. The remaining −0.8 to −1.8 mm comes from the exact head hull spanning the lens hollows and from pieces that are up to 1.6 mm too big. Values are from measured or commanded poses, not from physical contact.

For context, a threshold on this clearance would need to treat these poses as safe while flagging real contacts. On our unit, 6 of 13 recorded runs were labelled by us as touching the shell. With the coarse meshes, a margin that flags those also flags the retract poses. We take that as a sign that model error is a significant part of the −4.5 to −5.9 mm.

## 3. What we can offer

All of it is derived from your meshes. We did not draw any geometry of our own.

- **Rim decomposition, 60 pieces** (`assets/meshes/shell_rim_60/`, `piece_00.stl` to `piece_59.stl`, plus `all_pieces.obj`; 556 KB). Frame: `body_down_3dprint`, metres, same placement as `body_top_3dprint`. Built by running CoACD (threshold 0.02, no remeshing) on the watertight `body_top_3dprint.stl`, keeping the part from the crest down to z = 65 mm, then re-hulling each piece so it is exactly convex and watertight (`experiments/02_convex_geometry/decompose.py`, about 7 s). A finer variant of 174 pieces (threshold 0.01) is in `assets/meshes/shell_rim_174/`.
- **Exact head hull.** The convex hull of all outer head parts of 1.15.1, in the `xl_330` frame (`real_head_hull()` in `experiments/02_convex_geometry/geom.py`). It is not stored as a file yet; we would export it as an STL for a PR.
- **Fit numbers** (rim band, against the visual shell; `experiments/02_convex_geometry/results/fit_refined60_hull.txt`):

| | Pollen coarse | refined 60 | refined 174 |
|---|---:|---:|---:|
| inner wall, mean / p95 abs gap | 4.5 / 11.0 | 0.56 / 1.0 | 0.18 / 0.41 |
| inner wall, max too big | 13.7 | 1.6 | 1.0 |
| inner wall, max too small | 3.8 | 0 | 0 |
| crest too low, p95 / max | 6.3 / 25 | 0 / 0 | 0 / 0 |
| rays through no piece | 11 % | 0 | 0 |
| head hull, lower 40 mm, mean abs gap | 1.73 | 0.29 | |

- **Cost.** With `coal` on a Mac, a margin check takes a median of 20 µs for the coarse meshes and 53 µs for the refined model (full distance: 25 vs 105 µs). On the CM4 we estimate about 0.6 ms (Mac × 11; an estimate, we did not measure it). The refined model has 61 convex shapes against 8, so it would be heavier for a physics engine; we have only measured it for a distance check.
- **Reproduce the pieces:** `PYTHONPATH=. python experiments/02_convex_geometry/decompose.py shell --threshold 0.02 --out assets/meshes/shell_rim_60`, then `PYTHONPATH=. python experiments/02_convex_geometry/fit.py --shell assets/meshes/shell_rim_60 --head hull`.

**Licensing.**

- Your repository is licensed under Apache 2.0, and its README says "Hardware design files are licensed under Creative Commons BY-SA-NC". The source meshes (`body_top_3dprint.stl`, `head_*_3dprint.stl`) are part of the hardware design under that second statement, as we read it. We have not found a separate licence file for the mesh assets.
- The pieces are derived from those meshes, so we would treat them under the same terms as the source meshes (BY-SA-NC as stated in your README), and ask you to confirm which licence you want for them if they go in your repository.
- The study repository (cpoisson/reachy_mini_collisions_study) does not yet carry a licence file. The scripts will get one before anything is offered; the derived pieces would follow your terms as above.
- CoACD is an open-source library (MIT, to our knowledge) used as a tool; it adds no terms to the output.

**Files we would offer** (all in this repository):

- `assets/meshes/shell_rim_60/piece_00.stl` … `piece_59.stl`, `all_pieces.obj`
- the exact head hull as an STL (to be exported)
- optionally `assets/meshes/shell_rim_174/`
- `experiments/02_convex_geometry/decompose.py`, `experiments/02_convex_geometry/fit.py`, `experiments/02_convex_geometry/compare_to_pollen.py` (scripts and numbers)

## 4. Questions

1. Is the commented-out placement in `robot_simple_collision.urdf` intended to stay commented, with the coarse meshes mainly serving MuJoCo? Or would you like them back in the URDF?
2. Which head revision does `head_one_3dprint_collider_0` target? Is it expected to enclose the 1.15.1 head parts?
3. Would you like the pieces as a pull request on the URDF assets (for example as a `collision/rim` folder next to `coarse`, without replacing it), or would you rather keep the coarse meshes as they are and only use this report? Which licence should the pieces carry?

Thank you for your time. We can adapt the format, split the work into smaller PRs, or re-run the comparison on another revision if that helps.
