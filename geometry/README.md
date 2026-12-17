# A1b: refined rim geometry

Offline study, reachy_mini 1.15.1. No robot was used.

## Attribution

The convex-block approach and the coarse collision meshes are Pollen's. They are the 7 shell blocks `body_top_3dprint_collider_*` and the 70-vertex head hull `head_one_3dprint_collider_0` in `assets/collision/coarse`, placed by a commented-out block of `robot_simple_collision.urdf`. Pollen's blocks have gaps between them. The visual shell and head meshes used as the reference (`body_top_3dprint.stl`, `head_*_3dprint.stl`, …) are also Pollen's, from `robot.urdf`. This study only refines Pollen's geometry near the rim: it decomposes Pollen's visual shell mesh with CoACD and takes the exact convex hull of Pollen's visual head parts. It does not contribute any geometry of its own.

## Method

- **Placement check.** The coarse blocks and the visual `body_top_3dprint` use the same origin on `body_down_3dprint` (z 0.195 m, yaw π). The coarse head hull and the visual head parts use the same origin on `xl_330`. The placement matches. The visual shell STL becomes watertight once one duplicated face and one sliver face at the front crest are removed (`geom.py`).
- **The rim is not flat.** Its crest is at z 150 mm at the front, about 132 mm at the back and about 100 mm on the sides (body frame). Fit is therefore measured as depth below the local crest. "Rim band" means 0–25 mm below the crest.
- **Fit (`fit.py`).** For the shell, rays are cast outward from the shell axis (every 0.5° and 1 mm) and downward onto the crest. For the head, rays are cast inward onto the lower 40 mm of the head, at the neutral pose. The gap is the distance between where a ray hits the model and where it hits the real mesh. A model that is "too big" is conservative; "too small" is optimistic.
- **Refined shell (`decompose.py`).** CoACD (threshold 0.02, no remeshing) on the watertight visual shell, kept from the crest down to z = 65 mm. In the library, the head's lowest point never goes below z ≈ 80 mm, including the reachable z −46 mm / 35° tilt poses. The result is 60 pieces (`shell_rim_60/`). A finer variant (threshold 0.01) gives 174 pieces (`shell_rim_174/`). Every piece is re-hulled, so it is exactly convex and watertight.
- **Head.** The exact convex hull of all outer head parts has 2,233 vertices and is never smaller than the real head. A lower-head decomposition into 39 pieces (`head_lower/`, `decompose_head.py`) needs a voxel remesh first, because `head_back` and `head_mic` have non-manifold edges. The remesh inflates it, so it fits worse than the hull (mean 0.67 vs 0.29 mm) and was not kept.
- **Evaluation (`eval_refined.py`, `deep_sleep.py`, `seams.py`, `bench_geo.py`, `sdf_eval.py`).** Same data as `real_eval.py` and `plane_eval.py`, with coal GJK/EPA and a bounding-sphere broad-phase.

## Fit

| rim band (0–25 mm below the crest) | Pollen coarse blocks | refined 60 | refined 174 |
|---|---:|---:|---:|
| inner wall, mean / p95 abs gap | 4.5 / 11.0 mm | 0.56 / 1.0 mm | 0.18 / 0.41 mm |
| inner wall, max too big (intrudes into the opening) | 13.7 mm (back, back-right) | 1.6 mm | 1.0 mm |
| inner wall, max too small | 3.8 mm | 0 | 0 |
| crest too low (median / p95 / max) | 2.2 / 6.3 / 25 mm (front-right, left) | 0 / 0 / 0 (max 1.2 mm too high) | 0 (0.8 mm too high) |
| rim-band rays that pass through no piece | 11 % | 0 | 0 |

Below the rim band, Pollen's coarse blocks bulge up to 20 mm into the opening.

**Head, lower 40 mm.** Pollen's 70-vertex hull is not a hull of the 1.15.1 head. The real head pokes out of it by up to 7 mm: head_front by 4.6 mm on the lower sides, and the glasses holder by 4.7 mm. In other places it is too big by up to 13 mm (p95 3.8 mm). The exact hull has a mean gap of 0.29 mm and a p95 of 1.0 mm. It is too big by up to 16 mm only in the lens hollows, and it is never too small.

**Seams.** The gaps between Pollen's adjacent blocks measure 0.9–3.3 mm. The widest is 3.3 mm, between front_0 and front_1 and between front_1 and front_2, at z ≈ 128. The refined pieces touch their neighbours (≤ 0.001 mm), and no ray passes between them.

## Results (worst measured frame per labelled run, clearance in mm)

| | Pollen coarse | refined 60 + exact head hull |
|---|---:|---:|
| hits: dying1 / dance2 / dance3 / side_peekaboo / lonely1 | −6.8 / −1.7 / −1.1 / −0.2 / 0.7 | −8.4 / −4.3 / −3.9 / −2.2 / −1.5 |
| hit: **fear1** | **3.5** | **2.7** |
| no-hits: curious1 / amazed1 / downcast1 / welcoming2 / relief1 / proud3 | 12.7 / 15.8 / 7.5 / 9.9 / 7.4 / 8.0 | 11.2 / 13.0 / 5.3 / 6.6 / 6.9 / 8.6 |
| known safe: SDK sleep / waiting / mini-deep-sleep / toc-toc-toc | −5.9 / −4.8 / −4.6 / −4.5 | **−0.8 / −1.7 / −1.8 / −1.7** |
| labels correct at 0 / 3 / 5 mm | 10 / 11 / 12 of 13 | 11 / 12 / 12 of 13 |
| reachable library frames flagged at 3 / 5 mm | 10.5 / 12.0 % | 12.1 / 14.6 % |
| Mac, check at 3 mm (median / p99) | 20 / 45 µs | 53 / 149 µs |
| Mac, full distance | 25 / 53 µs | 105 / 315 µs |
| CM4 (**estimate**, Mac × 11) | ≈ 0.23 ms | ≈ 0.6 ms (3 % of a 20 ms tick) |

Notes on these results:

- **Measured vs target poses.** mini-deep-sleep and toc-toc-toc are library targets. All the other labelled values are measured poses.
- **The 174-piece variant** gives the same verdicts as the 60-piece model (known safe −0.8 to −1.7) and costs 83 µs per check.
- **Refined shell with Pollen's head hull** reads −1.1 to +0.2 on the known-safe poses. That only looks better because that hull is too small (optimistic).
- **Range lost.** Compared with the coarse model at 5 mm, the refined model newly flags 3.2 % of reachable library frames and releases 0.7 %. The extra flags come from the real crest, which is higher than Pollen's block tops.

**Rest poses.** At mini-deep-sleep's deepest frame (z −46 mm, pitch 29°), the real visual meshes clear the shell by only 0.4 mm. The glasses holder grazes the front-left and front-right walls, 2–5 mm below the crest. The head does go down inside the opening, and the closest approach is lateral, against the rim walls. Pollen's blocks intrude into the space the head occupies there. Block back_0 (back-right, 5 mm below the crest) reaches up to 2.4 mm into the head hull, with material up to 8.9 mm away from the real wall. front_2 and front_1 add 1.3 mm and 0.8 mm. The refined pieces intrude by ≤ 0.6 mm and stay within 0.6 mm of the real wall. The remaining −0.8 to −1.8 mm on the refined model comes from two sources: the head hull spans the lens hollows, and the pieces are up to 1.6 mm too big. Exported for the presentation: `presentation/mini_deep_sleep_deepest.json` (pose, transforms, clearances), plus the posed head (visual STL and exact hull OBJ, body_down frame, metres).

**fear1** stays a missed hit. The exact visual meshes give +2.7 mm as well: head_back against the back-left crest at z ≈ 129. The error is not in the shell model. Likely causes are the measured-pose error (FK of present joints, backlash), unit tolerances, or a contact by a part outside the head/shell model. Hand-guided contacts (S1) should settle it.

**Seams do not matter here.** Gaps between adjacent pieces are accepted. The head is much wider than any seam (the exact hull is at least 59 mm wide 5 mm above its lowest point and 85 mm wide 20 mm up, against seams of at most 3.3 mm) and is wrapped in a single convex shape, so it cannot enter a seam without touching a neighbouring piece. No measurement contradicts this. Pollen's blocks do read optimistic on measured frames, by up to 5.7 mm on lonely1. But the real contact point there is at the front-right crest (z ≈ 145), 4 mm above the block tops: the cause is a crest that is too low, not a seam. In total, 291 measured frames come within 5 mm of real shell material that no block covers.

**SDF comparison only (`sdf_eval.py`).** A 1 mm grid of the real rim band (6.3 MB as int16) was queried at the exact hull's 2,233 vertices plus 16,677 edge samples. It gives the same verdicts (11 / 12 / 12; known safe −0.6 to −1.0; fear1 2.8). It is 1.7 ms per call on the Mac (≈ 19 ms on the CM4, estimated: about a whole tick), 30 times the GJK check. It also reads deep penetrations as safe, by up to 41 mm, because the wall is thin. And it cannot see a rim edge that enters a head face between samples. The SDF does not beat the convex decomposition.

## Recommendation

1. **Replace Pollen's coarse blocks and head hull in the study's model with the refined 60 pieces plus the exact head hull.** The new model fits within 1.6 mm, is never optimistic against the visual meshes, has no holes, and costs about 0.6 ms on the CM4 (estimated).
2. **It shrinks the rest-pose error from about 5 mm to under 2 mm, but it does not fix fear1** (+2.7 mm). A single margin still cannot separate hits (up to +2.7) from known-safe poses (down to −1.8). The overlap drops from 9.4 mm to 4.5 mm.
3. **Use a smaller lateral margin of 3 mm instead of 5 mm.** It flags all labelled hits, including fear1, but with only 0.3 mm to spare, and passes all labelled no-hits except waiting. The range lost is about the same as the coarse model at 5 mm (12.1 % vs 12.0 %).
4. **Handle the retracted rest region (sleep family, waiting) explicitly**, with a calibrated allowance of about −2 mm there. Do not lower the global margin.
5. **Confirm fear1 and the rest allowance with S1 hand contacts.**

## Reproduce

```sh
PYTHONPATH=. python geometry/decompose.py shell --threshold 0.02 --out geometry/shell_rim_60   # 7 s
PYTHONPATH=. python geometry/fit.py --json geometry/fit_coarse.json                            # Pollen coarse model
PYTHONPATH=. python geometry/fit.py --shell geometry/shell_rim_60 --head hull --json geometry/fit_refined60_hull.json
PYTHONPATH=. python geometry/eval_refined.py && PYTHONPATH=. python geometry/deep_sleep.py && PYTHONPATH=. python geometry/seams.py
OMP_NUM_THREADS=1 PYTHONPATH=. python geometry/bench_geo.py && PYTHONPATH=. python geometry/sdf_eval.py
```

Needs `trimesh coacd shapely networkx manifold3d rtree` on top of `requirements.txt`. Outputs are the `*.txt` and `*.json` files next to the scripts. Each `shell_rim_*/` folder holds one STL per piece (body_down frame, metres) and `all_pieces.obj` for display.
