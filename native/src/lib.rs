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
use parry3d_f64::shape::ConvexPolyhedron;
use pyo3::exceptions::PyValueError;
use pyo3::prelude::*;

type M4 = [[f64; 4]; 4];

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

struct Sphere {
    c: Vector,
    r: f64,
}

pub struct Core {
    head: ConvexPolyhedron,
    head_sphere: Sphere,
    shell: Vec<ConvexPolyhedron>,
    shell_sphere: Vec<Sphere>,
    shell_id: Pose,
    t_bd0_inv: M4,
    z_offset: f64,
}

fn mm4(a: &M4, b: &M4) -> M4 {
    let mut o = [[0.0; 4]; 4];
    for i in 0..4 {
        for j in 0..4 {
            o[i][j] = (0..4).map(|k| a[i][k] * b[k][j]).sum();
        }
    }
    o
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
        let head = ConvexPolyhedron::from_convex_hull(&hp).ok_or("degenerate head hull")?;
        let head_sphere = bounding_sphere(&hp);
        let mut shell = vec![];
        let mut shell_sphere = vec![];
        for (i, s) in shell_pieces.iter().enumerate() {
            let sp: Vec<Vector> = s.iter().map(v).collect();
            shell.push(ConvexPolyhedron::from_convex_hull(&sp).ok_or(format!("degenerate shell piece {i}"))?);
            shell_sphere.push(bounding_sphere(&sp));
        }
        Ok(Core { head, head_sphere, shell, shell_sphere, shell_id: Pose::IDENTITY, t_bd0_inv, z_offset })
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
            let ct = query::contact(&pose_h, &self.head, &self.shell_id, &self.shell[i], 10.0);
            let Ok(Some(c)) = ct else { continue };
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

fn parse_m4(a: &[f64]) -> Result<M4, String> {
    match a.len() {
        16 => Ok([[a[0], a[1], a[2], a[3]], [a[4], a[5], a[6], a[7]], [a[8], a[9], a[10], a[11]], [0.0, 0.0, 0.0, 1.0]]),
        6 => Ok(rpy_to_m4(a)),
        n => Err(format!("pose must be a 4x4 matrix or xyzrpy (6), got {n} values")),
    }
}

fn pts3(a: PyReadonlyArrayDyn<f64>) -> PyResult<Vec<[f64; 3]>> {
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
    Ok(())
}
