//! Native head/shell signed clearance for Reachy Mini.
//!
//! Geometry (all vertices supplied from Python, loaded once):
//! * one convex head hull, expressed in the SDK *head* frame;
//! * N convex shell pieces, expressed in the *body_down* frame (rotating body).
//!
//! A query takes the SDK head pose (world frame, head_z_offset NOT removed is not
//! needed: the SDK convention of `create_head_pose` is used, i.e. z offset removed)
//! plus the body yaw, converts it to the rotating-body frame and returns the signed
//! minimum distance (mm): > 0 separated, < 0 penetration depth (GJK + EPA via
//! parry's `contact`; plain `distance` would give 0 on overlap).

use numpy::{PyArray1, PyArray2, PyReadonlyArrayDyn, PyUntypedArrayMethods};
use parry3d_f64::math::{Matrix, Pose, Rotation, Vector};
use parry3d_f64::query;
use parry3d_f64::shape::SupportMap;
use std::sync::atomic::{AtomicU32, Ordering};
use pyo3::exceptions::PyValueError;
use pyo3::prelude::*;

pub mod filter;
pub mod geom;
mod py_filter;
mod py_v2;
pub mod v2;

use geom::M4;

/// Result of one query. Lengths in millimetres, vectors in the body_down frame.
#[derive(Clone, Copy, Debug)]
pub struct Hit {
    pub signed_mm: f64,
    pub witness_head: [f64; 3],
    pub witness_shell: [f64; 3],
    /// Unit vector; moving the head along it increases the clearance.
    pub normal: [f64; 3],
    /// Index of the closest shell piece, -1 if the sphere quick-accept fired.
    pub piece: i64,
}

/// Convex hull with a hill-climbing support function on its vertex graph (exact on a convex polytope:
/// a vertex with no better neighbour maximises the linear function). parry's ConvexPolyhedron scans every
/// vertex, which is slow for the 2,233-vertex exact head hull. The last maximiser warm-starts the next call.
pub struct Hull {
    pts: Vec<Vector>,
    adj_off: Vec<u32>,
    adj: Vec<u32>,
    start: AtomicU32,
}

impl Hull {
    fn new(points: &[Vector]) -> Option<Hull> {
        let (pts, tris) = parry3d_f64::transformation::try_convex_hull(points).ok()?;
        if pts.len() < 4 || tris.is_empty() {
            return None;
        }
        let mut nb: Vec<Vec<u32>> = vec![vec![]; pts.len()];
        for t in &tris {
            for k in 0..3 {
                let (a, b) = (t[k], t[(k + 1) % 3]);
                if !nb[a as usize].contains(&b) {
                    nb[a as usize].push(b);
                }
                if !nb[b as usize].contains(&a) {
                    nb[b as usize].push(a);
                }
            }
        }
        let mut adj_off = vec![0u32];
        let mut adj = vec![];
        for n in nb {
            adj.extend(n);
            adj_off.push(adj.len() as u32);
        }
        Some(Hull { pts, adj_off, adj, start: AtomicU32::new(0) })
    }
}

impl SupportMap for Hull {
    fn local_support_point(&self, dir: Vector) -> Vector {
        self.climb(dir, &self.start)
    }
}

/// The head hull with its own warm start for one shell piece (the head's support directions toward a given
/// piece change little from one query to the next).
struct HeadFor<'a>(&'a Hull, &'a AtomicU32);

impl SupportMap for HeadFor<'_> {
    fn local_support_point(&self, dir: Vector) -> Vector {
        self.0.climb(dir, self.1)
    }
}

impl Hull {
    fn climb(&self, dir: Vector, start: &AtomicU32) -> Vector {
        let mut i = start.load(Ordering::Relaxed) as usize;
        let mut best = self.pts[i].dot(dir);
        loop {
            let mut moved = false;
            for &j in &self.adj[self.adj_off[i] as usize..self.adj_off[i + 1] as usize] {
                let d = self.pts[j as usize].dot(dir);
                if d > best {
                    best = d;
                    i = j as usize;
                    moved = true;
                }
            }
            if !moved {
                break;
            }
        }
        start.store(i as u32, Ordering::Relaxed);
        self.pts[i]
    }
}

struct Sphere {
    c: Vector,
    r: f64,
}

pub struct Core {
    head: Hull,
    head_start: Vec<AtomicU32>,
    head_sphere: Sphere,
    shell: Vec<Hull>,
    shell_sphere: Vec<Sphere>,
    shell_id: Pose,
    t_bd0_inv: M4,
    t_bd0: M4,
    z_offset: f64,
    /// narrow-phase calls since creation (cost accounting)
    pub calls: u64,
}

use geom::mm4;

/// A contact in the SDK body frame (z offset removed), as `reachy_collision.envelope.Contact`.
#[derive(Clone, Copy, Debug)]
pub struct Contact {
    pub signed_mm: f64,
    /// closest (or deepest) point on the head, body frame [m]
    pub witness_head: [f64; 3],
    /// unit vector, body frame: translating the head along it increases the clearance
    pub normal: [f64; 3],
}

fn rpy_to_m4(p: &[f64]) -> M4 {
    // extrinsic xyz euler: R = Rz(yaw) Ry(pitch) Rx(roll)
    let (sr, cr) = p[3].sin_cos();
    let (sp, cp) = p[4].sin_cos();
    let (sy, cy) = p[5].sin_cos();
    [
        [cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr, p[0]],
        [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr, p[1]],
        [-sp, cp * sr, cp * cr, p[2]],
        [0.0, 0.0, 0.0, 1.0],
    ]
}

fn to_pose(m: &M4) -> Pose {
    let rot = Matrix::from_cols_array(&[
        m[0][0], m[1][0], m[2][0], m[0][1], m[1][1], m[2][1], m[0][2], m[1][2], m[2][2],
    ]);
    // re-orthonormalise through the quaternion
    Pose::from_parts(Vector::new(m[0][3], m[1][3], m[2][3]), Rotation::from_mat3(&rot).normalize())
}

fn bounding_sphere(pts: &[Vector]) -> Sphere {
    let c = pts.iter().fold(Vector::ZERO, |a, p| a + *p) / pts.len() as f64;
    let r = pts.iter().map(|p| (*p - c).length()).fold(0.0, f64::max);
    Sphere { c, r }
}

impl Core {
    pub fn new(
        head_pts: &[[f64; 3]],
        shell_pieces: &[Vec<[f64; 3]>],
        t_bd0_inv: M4,
        z_offset: f64,
    ) -> Result<Self, String> {
        let v = |p: &[f64; 3]| Vector::new(p[0], p[1], p[2]);
        let hp: Vec<Vector> = head_pts.iter().map(v).collect();
        let head = Hull::new(&hp).ok_or("degenerate head hull")?;
        let head_sphere = bounding_sphere(&hp);
        let mut shell = vec![];
        let mut shell_sphere = vec![];
        for (i, s) in shell_pieces.iter().enumerate() {
            let sp: Vec<Vector> = s.iter().map(v).collect();
            shell.push(Hull::new(&sp).ok_or(format!("degenerate shell piece {i}"))?);
            shell_sphere.push(bounding_sphere(&sp));
        }
        let inv = nalgebra::Matrix4::from_fn(|i, j| t_bd0_inv[i][j]).try_inverse().ok_or("t_bd0_inv is singular")?;
        let t_bd0 = std::array::from_fn(|i| std::array::from_fn(|j| inv[(i, j)]));
        let head_start = (0..shell.len()).map(|_| AtomicU32::new(0)).collect();
        Ok(Core { head, head_start, head_sphere, shell, shell_sphere, shell_id: Pose::IDENTITY, t_bd0_inv, t_bd0, z_offset, calls: 0 })
    }

    /// GJK/EPA contact between the head at `pose_h` (shell frame) and shell piece `i`, world (shell) frame.
    fn contact(&self, pose_h: &Pose, i: usize) -> Option<query::Contact> {
        let pos12 = pose_h.inverse() * self.shell_id;
        let c = query::contact::contact_support_map_support_map(&pos12, &HeadFor(&self.head, &self.head_start[i]), &self.shell[i], 10.0)?;
        Some(query::Contact::new(*pose_h * c.point1, c.point2, pose_h.rotation * c.normal1, c.normal2, c.dist))
    }

    /// Head pose in the rotating body frame (SDK convention) -> head pose in the shell frame.
    fn head_in_shell(&self, t_body: &M4) -> M4 {
        let mut t = *t_body;
        t[2][3] += self.z_offset;
        mm4(&self.t_bd0_inv, &t)
    }

    /// Hits with the shell pieces, nearest-first with the sphere lower bounds. `within_mm = None`: the
    /// minimum only (exact pruning). `Some(w)`: every piece within `w` of the minimum, sorted by distance.
    fn hits(&mut self, m: &M4, within_mm: Option<f64>) -> Vec<Hit> {
        let pose_h = to_pose(m);
        let hc = pose_h * self.head_sphere.c;
        let mut order: Vec<(f64, usize)> = self
            .shell_sphere
            .iter()
            .enumerate()
            .map(|(i, s)| ((hc - s.c).length() - self.head_sphere.r - s.r, i))
            .collect();
        order.sort_by(|a, b| a.0.total_cmp(&b.0));
        let w = within_mm.unwrap_or(0.0);
        let mut best = f64::INFINITY;
        let mut out: Vec<Hit> = vec![];
        for (lb, i) in order {
            let lb = lb * 1e3;
            if (within_mm.is_none() && lb >= best) || lb > best + w {
                break;
            }
            // Tighter bound, still exact pruning: along the unit vector n between the sphere centres, the signed
            // distance is at least min_shell(n.y) - max_head(n.x) (two hill-climbing support calls, no GJK).
            if let Some(nv) = (self.shell_sphere[i].c - hc).try_normalize() {
                let hs = pose_h * self.head.climb(pose_h.rotation.inverse() * nv, &self.head_start[i]);
                let ps = self.shell[i].local_support_point(-nv);
                let lb2 = (nv.dot(ps) - nv.dot(hs)) * 1e3;
                if (within_mm.is_none() && lb2 >= best) || lb2 > best + w {
                    continue;
                }
            }
            self.calls += 1;
            let Some(c) = self.contact(&pose_h, i) else { continue };
            let d = c.dist * 1e3;
            let n = -c.normal1;
            let h = Hit {
                signed_mm: d,
                witness_head: [c.point1.x * 1e3, c.point1.y * 1e3, c.point1.z * 1e3],
                witness_shell: [c.point2.x * 1e3, c.point2.y * 1e3, c.point2.z * 1e3],
                normal: [n.x, n.y, n.z],
                piece: i as i64,
            };
            if within_mm.is_none() {
                if d < best {
                    best = d;
                    out = vec![h];
                }
            } else {
                best = best.min(d);
                out.push(h);
            }
        }
        if within_mm.is_some() {
            out.retain(|h| h.signed_mm <= best + w);
            out.sort_by(|a, b| a.signed_mm.total_cmp(&b.signed_mm));
        }
        out
    }

    fn to_body(&self, h: &Hit) -> Contact {
        let t = &self.t_bd0;
        let p = [h.witness_head[0] * 1e-3, h.witness_head[1] * 1e-3, h.witness_head[2] * 1e-3];
        let mut q = [0.0; 3];
        let mut n = [0.0; 3];
        for i in 0..3 {
            q[i] = t[i][0] * p[0] + t[i][1] * p[1] + t[i][2] * p[2] + t[i][3];
            n[i] = t[i][0] * h.normal[0] + t[i][1] * h.normal[1] + t[i][2] * h.normal[2];
        }
        q[2] -= self.z_offset;
        let l = geom::norm(&n);
        Contact { signed_mm: h.signed_mm, witness_head: q, normal: [n[0] / l, n[1] / l, n[2] / l] }
    }

    /// Signed clearance [mm] of a head pose given in the body frame.
    pub fn distance_body(&mut self, t_body: &M4) -> f64 {
        let m = self.head_in_shell(t_body);
        self.hits(&m, None).first().map_or(f64::INFINITY, |h| h.signed_mm)
    }

    /// Minimum contact (witness and normal in the body frame).
    pub fn contact_body(&mut self, t_body: &M4) -> Contact {
        let m = self.head_in_shell(t_body);
        let h = self.hits(&m, None);
        match h.first() {
            Some(h) => self.to_body(h),
            None => Contact { signed_mm: f64::NAN, witness_head: [f64::NAN; 3], normal: [f64::NAN; 3] },
        }
    }

    /// Contacts with every piece within `within_mm` of the minimum, sorted by distance.
    pub fn contacts_body(&mut self, t_body: &M4, within_mm: f64) -> Vec<Contact> {
        let m = self.head_in_shell(t_body);
        self.hits(&m, Some(within_mm)).iter().map(|h| self.to_body(h)).collect()
    }

    /// SDK world pose (4x4) + body yaw -> head frame -> body_down frame.
    pub fn head_in_body(&self, sdk: &M4, body_yaw: f64) -> M4 {
        let (s, c) = body_yaw.sin_cos();
        let rz = [[c, s, 0.0, 0.0], [-s, c, 0.0, 0.0], [0.0, 0.0, 1.0, 0.0], [0.0, 0.0, 0.0, 1.0]];
        let mut t = mm4(&rz, sdk);
        t[2][3] += self.z_offset;
        mm4(&self.t_bd0_inv, &t)
    }

    /// `accept_above_mm`: if the bounding-sphere lower bound of every piece exceeds it,
    /// return that lower bound without running GJK (piece = -1, witnesses zero).
    pub fn clearance(&self, sdk: &M4, body_yaw: f64, accept_above_mm: Option<f64>) -> Hit {
        let m = self.head_in_body(sdk, body_yaw);
        let pose_h = to_pose(&m);
        let hc = pose_h * self.head_sphere.c;
        // lower bound per piece from the spheres (metres)
        let mut order: Vec<(f64, usize)> = self
            .shell_sphere
            .iter()
            .enumerate()
            .map(|(i, s)| ((hc - s.c).length() - self.head_sphere.r - s.r, i))
            .collect();
        order.sort_by(|a, b| a.0.partial_cmp(&b.0).unwrap());
        if let Some(t) = accept_above_mm {
            if order[0].0 * 1e3 > t {
                return Hit { signed_mm: order[0].0 * 1e3, witness_head: [0.0; 3], witness_shell: [0.0; 3], normal: [0.0; 3], piece: -1 };
            }
        }
        let mut best = Hit { signed_mm: f64::INFINITY, witness_head: [0.0; 3], witness_shell: [0.0; 3], normal: [0.0; 3], piece: -1 };
        for (lb, i) in order {
            if lb * 1e3 >= best.signed_mm {
                break; // sorted: no later piece can beat the best
            }
            let Some(c) = self.contact(&pose_h, i) else { continue };
            let d = c.dist * 1e3;
            if d < best.signed_mm {
                // normal1 points from the head toward the shell when separated; flip so that
                // moving the head along `normal` increases the clearance.
                let n = -c.normal1;
                best = Hit {
                    signed_mm: d,
                    witness_head: [c.point1.x * 1e3, c.point1.y * 1e3, c.point1.z * 1e3],
                    witness_shell: [c.point2.x * 1e3, c.point2.y * 1e3, c.point2.z * 1e3],
                    normal: [n.x, n.y, n.z],
                    piece: i as i64,
                };
            }
        }
        best
    }
}

pub(crate) fn parse_m4(a: &[f64]) -> Result<M4, String> {
    match a.len() {
        16 => Ok([[a[0], a[1], a[2], a[3]], [a[4], a[5], a[6], a[7]], [a[8], a[9], a[10], a[11]], [0.0, 0.0, 0.0, 1.0]]),
        6 => Ok(rpy_to_m4(a)),
        n => Err(format!("pose must be a 4x4 matrix or xyzrpy (6), got {n} values")),
    }
}

pub(crate) fn pts3(a: PyReadonlyArrayDyn<f64>) -> PyResult<Vec<[f64; 3]>> {
    let s: Vec<f64> = a.as_array().iter().copied().collect(); // logical (C) order, any strides
    if a.shape().len() != 2 || a.shape()[1] != 3 {
        return Err(PyValueError::new_err("vertices must be (n,3)"));
    }
    Ok(s.chunks(3).map(|c| [c[0], c[1], c[2]]).collect())
}

#[pyclass(name = "Clearance", module = "reachy_collision_native")]
struct PyClearance {
    core: Core,
}

type PyHit = (f64, [f64; 3], [f64; 3], [f64; 3], i64);
fn tup(h: Hit) -> PyHit {
    (h.signed_mm, h.witness_head, h.witness_shell, h.normal, h.piece)
}

#[pymethods]
impl PyClearance {
    /// head_vertices (n,3) m in the SDK head frame; shell_pieces: list of (n,3) m in the
    /// body_down frame; t_bd0_inv (4,4): world -> body_down at yaw 0; head_z_offset in m.
    #[new]
    #[pyo3(signature = (head_vertices, shell_pieces, t_bd0_inv, head_z_offset=0.177))]
    fn new(
        head_vertices: PyReadonlyArrayDyn<f64>,
        shell_pieces: Vec<PyReadonlyArrayDyn<f64>>,
        t_bd0_inv: PyReadonlyArrayDyn<f64>,
        head_z_offset: f64,
    ) -> PyResult<Self> {
        let h = pts3(head_vertices)?;
        let s: Vec<Vec<[f64; 3]>> = shell_pieces.into_iter().map(pts3).collect::<PyResult<_>>()?;
        let t = parse_m4(&t_bd0_inv.as_array().iter().copied().collect::<Vec<_>>()).map_err(PyValueError::new_err)?;
        let core = Core::new(&h, &s, t, head_z_offset).map_err(PyValueError::new_err)?;
        Ok(PyClearance { core })
    }

    /// clearance(pose, body_yaw=0.0, accept_above_mm=None)
    /// -> (signed_mm, witness_head_mm, witness_shell_mm, normal, piece_index)
    #[pyo3(signature = (pose, body_yaw=0.0, accept_above_mm=None))]
    fn clearance(&self, pose: PyReadonlyArrayDyn<f64>, body_yaw: f64, accept_above_mm: Option<f64>) -> PyResult<PyHit> {
        let m = parse_m4(&pose.as_array().iter().copied().collect::<Vec<_>>()).map_err(PyValueError::new_err)?;
        Ok(tup(self.core.clearance(&m, body_yaw, accept_above_mm)))
    }

    /// poses (N,6) or (N,4,4); body_yaw float or (N,).
    /// -> (signed_mm (N,), witness_head (N,3), witness_shell (N,3), normal (N,3), piece (N,))
    #[pyo3(signature = (poses, body_yaw=None, accept_above_mm=None))]
    #[allow(clippy::type_complexity)]
    fn clearance_batch<'py>(
        &self,
        py: Python<'py>,
        poses: PyReadonlyArrayDyn<f64>,
        body_yaw: Option<PyReadonlyArrayDyn<f64>>,
        accept_above_mm: Option<f64>,
    ) -> PyResult<(Bound<'py, PyArray1<f64>>, Bound<'py, PyArray2<f64>>, Bound<'py, PyArray2<f64>>, Bound<'py, PyArray2<f64>>, Bound<'py, PyArray1<i64>>)> {
        let sh = poses.shape().to_vec();
        let w = match sh.as_slice() {
            [_, 6] => 6,
            [_, 4, 4] => 16,
            _ => return Err(PyValueError::new_err("poses must be (N,6) or (N,4,4)")),
        };
        let n = sh[0];
        let data: Vec<f64> = poses.as_array().iter().copied().collect();
        let yaws: Vec<f64> = match body_yaw {
            None => vec![0.0; n],
            Some(a) => {
                let s: Vec<f64> = a.as_array().iter().copied().collect();
                if s.len() == 1 { vec![s[0]; n] } else if s.len() == n { s } else {
                    return Err(PyValueError::new_err("body_yaw must be scalar or (N,)"));
                }
            }
        };
        let ms: Vec<M4> = (0..n).map(|i| parse_m4(&data[i * w..(i + 1) * w])).collect::<Result<_, _>>().map_err(PyValueError::new_err)?;
        let hits: Vec<Hit> = py.allow_threads(|| ms.iter().zip(&yaws).map(|(m, y)| self.core.clearance(m, *y, accept_above_mm)).collect());
        let d = PyArray1::from_iter(py, hits.iter().map(|h| h.signed_mm));
        let mk = |f: fn(&Hit) -> [f64; 3]| -> PyResult<Bound<'py, PyArray2<f64>>> {
            let v: Vec<Vec<f64>> = hits.iter().map(|h| f(h).to_vec()).collect();
            PyArray2::from_vec2(py, &v).map_err(|e| PyValueError::new_err(e.to_string()))
        };
        let p = PyArray1::from_iter(py, hits.iter().map(|h| h.piece));
        Ok((d, mk(|h| h.witness_head)?, mk(|h| h.witness_shell)?, mk(|h| h.normal)?, p))
    }
}

#[pymodule]
fn reachy_collision_native(m: &Bound<'_, PyModule>) -> PyResult<()> {
    m.add_class::<PyClearance>()?;
    m.add_class::<py_filter::PyFilter>()?;
    m.add_class::<py_v2::PyFilterV2>()?;
    Ok(())
}
