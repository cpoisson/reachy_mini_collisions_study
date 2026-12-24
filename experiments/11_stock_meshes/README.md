# 11 Stock meshes: can SafeShell use Pollen's collision meshes instead of rim60?

**Question.** SafeShell built its own shell shape, rim60, on every machine. `reachy_mini` ships two sets of convex
collision meshes, coarse and fine. Is one of them good enough?

**Conclusion.** Yes, the fine shell blocks with the exact head hull (`pollen-fine`). Record:
[DR-0011](../../docs/decisions/0011-pollen-fine-meshes-in-safeshell.md).

- **On the robot** (owner, 2026-12-22): "same behavior overall" between rim60 and the fine meshes, through the same live
  filter at 60 Hz. Slight touches remain with both. Not recorded move by move, and not blind.
- **Library** (`results/library.txt`): 107 moves through the live filter. On the poses sent, no head contact is left with either shape; the fine
  meshes change the motion by 1.51 mm on average, rim60 by 1.31 mm. This check does not see the slight touches
  observed on the robot: it looks at the poses sent, not at the poses reached.
- **Visual meshes** (`results/visual_mesh.txt`): at the closest frames of 15 moves, the coarse meshes read clear on three
  that touch (helpful1, enthusiastic2, relief2). The fine meshes and rim60 miss none.

| | |
|---|---|
| Commands | below |
| Runtime | seconds for `library.py`, about 2 minutes for `visual_mesh.py` (Mac) |
| Inputs | the emotions library in the Hugging Face cache, the dances library, `reachy_mini` 1.16.0 |
| Outputs | `results/library.txt`, `results/visual_mesh.txt` |

SafeShell at commit `4bbbf0b` has both shapes; later versions have only the fine meshes. The scripts therefore keep that
commit's names (`rim60`, `_native.FilterV2`) and do not run on a later version. In a separate environment:

```sh
pip install "reachy-mini-safeshell[geometry] @ git+https://github.com/cpoisson/reachy-mini-safeshell@4bbbf0b" reachy_mini==1.16.0
safeshell-build-geometry
HF_HUB_OFFLINE=1 python experiments/11_stock_meshes/library.py
HF_HUB_OFFLINE=1 python experiments/11_stock_meshes/visual_mesh.py
```

`shape_player.py` is the page the owner used on the robot. **It moves the robot**, and its "Original" button plays known
hits unfiltered: only the operator runs it. It runs on the robot itself because the Mac's Wi-Fi had gaps of about 100 ms.
