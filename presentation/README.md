# Presentation: Reachy Mini head/shell collisions

HTML slides (50) with interactive three.js scenes, in five parts: product (the problem as perceived, why it matters, safe and expressive, scope), engineering (how a move reaches the motors, the head axes, the collision model with the Stewart rods, the study's moves, where to filter, the compute budget), the study (Pollen's stack and what the study adds, strategies, the rods at low cost, CM4 cost, distribution), results (operator retests, limitations, what's available now, the next step) and a conclusion. The appendix holds the dev plan and the detailed slides of the first pass: four strategies, margins, the prototype filter, the library study and the animation checker.

## Run

```sh
python3 -m http.server -d presentation 8000
# then open http://localhost:8000/   (slide n: http://localhost:8000/#n)
```

It needs an HTTP server (data and STL files are fetched) and network access for three.js 0.170, loaded from jsDelivr through an import map.

Keys: ← → or PageUp/PageDown, Home/End. Drag a 3D view to rotate it, scroll to zoom.

## Files

| file | role |
|---|---|
| `index.html` | slide text and tables |
| `assets/js/main.js` | navigation and the set-up of each slide |
| `assets/js/geom.js` | pose conventions of `experiments/shared/common.py`, and the signed distance between convex polyhedra: GJK when apart, minimum separating axis (faces and edge pairs) when overlapping |
| `assets/js/view3d.js` | three.js head and shell view; colours the head by clearance and each shell piece by its own distance (light red overlapping, orange inside the margin) |
| `assets/js/charts.js` | small SVG charts |
| `assets/js/plan-data.js` | plan data: goals, tickets and dependencies, critical path, sessions, safety rules. Edit it to update the plan slides; the graph is redrawn from `tickets[].deps`. |
| `assets/data/*.json` | data written by `build_assets.py` |
| `assets/export/*_corrected.json` | corrected animations from the checker slide, in the emotions dataset format |
| `assets/visual/*.stl` | visual meshes copied from the reachy_mini 1.15.1 package |
| `assets/fonts/`, `assets/brand/` | Archivo font (OFL) and PROTO/fish logo, from proto.fish |
| `build_assets.py` | all precomputation |
| `tools/check_distance.mjs` | JS distance vs coal on 415 poses |
| `tools/screenshots.cjs` | headless check of every slide, sandbox playback test, screenshots |
| `tools/rods_section.py` | the to-scale rods section of the "Collision model, part 2" slide (`assets/rods_section.svg`), from Pollen's meshes, the study's rod model and a recorded sway log; offline, no robot |

## Rebuild the data

With the study environment (`requirements.txt`: reachy_mini 1.15.1, coal, placo) and the emotions dataset revision pinned in `experiments/shared/motions.py` in the local Hugging Face cache:

```sh
python presentation/build_assets.py        # about 50 s; reads results/ and data/, writes only presentation/assets/
node presentation/tools/check_distance.mjs  # must stay under 0.5 mm
```

It needs the untracked tables from `experiments/01_envelopes/build_all.sh` (`experiments/01_envelopes/results/table_mesh_*.npz`) and `experiments/01_envelopes/results/trajectories.npz` from `experiments/01_envelopes/trajectories.py`.

What it computes for the slides, on top of what is in `results/`:

- per-strategy flags on the full library (36,815 emotion and dance frames at 5 mm) and on the 13 labelled runs;
- the tilt cone at 5 mm, the per-axis limits from single-axis sweeps, and 2D slices of the 6D and 4D tables;
- the prototype filter (hold, project + ramp, scale) on three runs, and project + ramp over every emotion, dance and speech gesture (first pass of L1);
- the animation checker on three moves, with a smoothed correction and a dataset-format export.

None of this is the final filter (B2); the slides label it as a prototype.

## Headless check

```sh
python3 -m http.server -d presentation 8000 &
npm i --prefix /tmp/pw playwright
NODE_PATH=/tmp/pw/node_modules node presentation/tools/screenshots.cjs http://localhost:8000/
```

It uses the installed Chrome, visits every slide, plays a recorded run in the sandbox and checks that shell pieces get highlighted, fails on any console error or HTTP error, and writes `screenshots/NN.png`.
