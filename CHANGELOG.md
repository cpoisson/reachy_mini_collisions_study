# Changelog

## 0.1.0 (unreleased)

First packaged release of the study's library as `reachy-mini-safeshell` (import `reachy_mini_safeshell`; the
implementation package stays `reachy_collision`). Community project, not affiliated with or endorsed by Pollen Robotics.

- Public API: `protect` (filter v2 on whole moves, cached in the user cache directory), `check` (the move checker),
  `SafePoseFilter` (per-tick filter v1, native when available), `play` and `to_dataset`.
- No mesh ships. `python -m reachy_mini_safeshell.build_geometry` builds the rim60 shell model from the installed
  `reachy_mini` meshes (CoACD, `geometry` extra) and verifies it against the study's reference; without it the
  package falls back to Pollen's coarse blocks with a warning.
- Pure-NumPy GJK/EPA backend where coal has no wheel (Windows, Python 3.14).
- Optional native wheel `reachy-mini-safeshell-native` (Rust, abi3, Linux x86_64/aarch64, macOS arm64/x86_64,
  Windows x86_64), built by `.github/workflows/wheels.yml`.
- Checker CLI: `reachy-collision-check` / `safeshell-check`.
- Filter v2 (#30): own approach-speed rule for rod 5 (robot's right side), front-left head bias 4.9 → 6.5 mm,
  and a smoothed head shaping envelope (`shape_smooth_ticks`, Python only for now).
- Filter v2 (#42, Python only until #44): a coupled tracking model, one rigid head on six servos
  (`data/tracking_model.json`, both channels), and a head margin that grows with the approach speed, per region
  (`head_static_mm`, `head_tau_s`, `head_cap_mm`, `head_vfloor_mm_s`, `head_margin_mm`). It replaces the static
  regional bias, which the native port keeps for now.
