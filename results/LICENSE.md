# Licence of the mesh-derived data in this folder

These files hold geometry taken from or fitted to Pollen Robotics' Reachy Mini meshes and collision primitives (shipped in the `reachy_mini` package):

- `plane_head32.npz`, `plane_head70.npz`: reduced head hulls and shell half-spaces, from the coarse collision meshes.
- `proxy_mesh.npz`: a capsule and spheres fitted to the coarse collision meshes.
- `proxy_simple.npz`: a capsule and spheres fitted to the primitives of `robot_simple_collision.urdf`.

They are derived from the Reachy Mini hardware design files by Pollen Robotics and are distributed under the same terms: CC BY-NC-SA (version not stated by Pollen; 4.0 assumed pending confirmation). Attribution: Reachy Mini design files © Pollen Robotics, https://github.com/pollen-robotics/reachy_mini. Licence text: https://creativecommons.org/licenses/by-nc-sa/4.0/

Every other file in this folder (clearances, timings, evaluations, labels) is the study's own output and falls under the repository's Apache 2.0 licence.
