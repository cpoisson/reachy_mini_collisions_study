// Head / shell geometry and signed distance between convex polytopes (no dependencies).
// Units: mm and degrees. Frames follow experiments/shared/common.py of the study:
//   relative pose q = [x, y, z, roll, pitch, yaw] of the head in the rotating body frame
//   (SDK convention, extrinsic xyz Euler, head_z_offset removed);
//   head-in-body (body_down_3dprint frame) X = T_bd0_inv · (T(q) + z offset) · T_head_xl.
// Separated pieces: GJK distance (exact up to tolerance). Overlapping pieces: penetration depth by
// the separating-axis theorem over face normals and edge×edge axes (exact for polytopes).

export const D2R = Math.PI / 180;

export function matMul(A, B) {
  const C = new Array(16).fill(0);
  for (let i = 0; i < 4; i++)
    for (let j = 0; j < 4; j++) {
      let s = 0;
      for (let k = 0; k < 4; k++) s += A[i * 4 + k] * B[k * 4 + j];
      C[i * 4 + j] = s;
    }
  return C;
}

export function flat(M) { return M.flat(); }

// SDK pose (extrinsic xyz: R = Rz(yaw) Ry(pitch) Rx(roll)), translation in mm
export function poseMatrix(q) {
  const [x, y, z, r, p, w] = q;
  const cr = Math.cos(r * D2R), sr = Math.sin(r * D2R);
  const cp = Math.cos(p * D2R), sp = Math.sin(p * D2R);
  const cw = Math.cos(w * D2R), sw = Math.sin(w * D2R);
  return [
    cw * cp, cw * sp * sr - sw * cr, cw * sp * cr + sw * sr, x,
    sw * cp, sw * sp * sr + cw * cr, sw * sp * cr - cw * sr, y,
    -sp, cp * sr, cp * cr, z,
    0, 0, 0, 1,
  ];
}

export function rotZ(deg) {
  const c = Math.cos(deg * D2R), s = Math.sin(deg * D2R);
  return [c, -s, 0, 0, s, c, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1];
}

// Euler (extrinsic xyz) of a matrix, degrees + translation mm
export function qFromMatrix(T) {
  const pitch = -Math.asin(Math.max(-1, Math.min(1, T[8])));
  const roll = Math.atan2(T[9], T[10]);
  const yaw = Math.atan2(T[4], T[0]);
  return [T[3], T[7], T[11], roll / D2R, pitch / D2R, yaw / D2R];
}

// world SDK pose + body yaw -> relative pose (Rz(-body_yaw) · T)
export function relativeQ(qWorld, bodyYaw) {
  return qFromMatrix(matMul(rotZ(-bodyYaw), poseMatrix(qWorld)));
}

export function transformPoints(T, V) {
  const out = new Array(V.length);
  for (let i = 0; i < V.length; i++) {
    const [x, y, z] = V[i];
    out[i] = [
      T[0] * x + T[1] * y + T[2] * z + T[3],
      T[4] * x + T[5] * y + T[6] * z + T[7],
      T[8] * x + T[9] * y + T[10] * z + T[11],
    ];
  }
  return out;
}

export function rotateVecs(T, V) {
  return V.map(([x, y, z]) => [
    T[0] * x + T[1] * y + T[2] * z,
    T[4] * x + T[5] * y + T[6] * z,
    T[8] * x + T[9] * y + T[10] * z,
  ]);
}

const dot = (a, b) => a[0] * b[0] + a[1] * b[1] + a[2] * b[2];
const sub = (a, b) => [a[0] - b[0], a[1] - b[1], a[2] - b[2]];
const cross = (a, b) => [a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]];

function support(V, d) {
  let best = -Infinity, k = 0;
  for (let i = 0; i < V.length; i++) {
    const s = V[i][0] * d[0] + V[i][1] * d[1] + V[i][2] * d[2];
    if (s > best) { best = s; k = i; }
  }
  return k;
}

// closest point to the origin on the convex hull of 1..4 points; returns {v, lam, idx}
function closestOnSimplex(P) {
  const k = P.length;
  let best = null;
  for (let mask = 1; mask < 1 << k; mask++) {
    const idx = [];
    for (let i = 0; i < k; i++) if (mask & (1 << i)) idx.push(i);
    const m = idx.length;
    let lam;
    if (m === 1) lam = [1];
    else {
      const p0 = P[idx[0]];
      const E = idx.slice(1).map((i) => sub(P[i], p0));
      const n = m - 1;
      const G = [], rhs = [];
      for (let a = 0; a < n; a++) {
        G.push(E.map((e) => dot(E[a], e)));
        rhs.push(-dot(E[a], p0));
      }
      const mu = solve(G, rhs);
      if (!mu) continue;
      lam = [1 - mu.reduce((s, x) => s + x, 0), ...mu];
    }
    if (lam.some((l) => l < -1e-12)) continue;
    const v = [0, 0, 0];
    idx.forEach((i, j) => { v[0] += lam[j] * P[i][0]; v[1] += lam[j] * P[i][1]; v[2] += lam[j] * P[i][2]; });
    const d2 = dot(v, v);
    if (!best || d2 < best.d2 - 1e-12 || (Math.abs(d2 - best.d2) <= 1e-12 && m < best.idx.length))
      best = { d2, v, lam, idx };
  }
  return best;
}

function solve(G, b) {
  const n = b.length;
  const A = G.map((r, i) => [...r, b[i]]);
  const scale = Math.max(1e-30, ...G.flat().map(Math.abs));
  for (let c = 0; c < n; c++) {
    let p = c;
    for (let r = c + 1; r < n; r++) if (Math.abs(A[r][c]) > Math.abs(A[p][c])) p = r;
    if (Math.abs(A[p][c]) < 1e-12 * scale) return null;
    [A[c], A[p]] = [A[p], A[c]];
    for (let r = 0; r < n; r++) {
      if (r === c) continue;
      const f = A[r][c] / A[c][c];
      for (let k = c; k <= n; k++) A[r][k] -= f * A[c][k];
    }
  }
  return A.map((r, i) => r[n] / r[i]);
}

// GJK distance between convex hulls of A and B (vertex arrays, same frame).
export function gjk(A, B) {
  let v = sub(A[0], B[0]);
  let W = [], WA = [], WB = [];
  let lam = [1];
  W = [v]; WA = [A[0]]; WB = [B[0]];
  for (let it = 0; it < 128; it++) {
    const vv = dot(v, v);
    if (vv < 1e-14) return { overlap: true };
    const ia = support(A, [-v[0], -v[1], -v[2]]);
    const ib = support(B, v);
    const w = sub(A[ia], B[ib]);
    if (vv - dot(v, w) <= 1e-9 * Math.max(1, vv)) break; // converged
    if (W.some((p) => Math.abs(p[0] - w[0]) + Math.abs(p[1] - w[1]) + Math.abs(p[2] - w[2]) < 1e-12)) break;
    W.push(w); WA.push(A[ia]); WB.push(B[ib]);
    const c = closestOnSimplex(W);
    if (c.idx.length === 4) return { overlap: true };
    if (c.d2 >= vv - 1e-12) break; // no progress
    W = c.idx.map((i) => W[i]); WA = c.idx.map((i) => WA[i]); WB = c.idx.map((i) => WB[i]);
    lam = c.lam; v = c.v;
    if (c.d2 < 1e-14) return { overlap: true };
  }
  const c = closestOnSimplex(W);
  const pA = [0, 0, 0], pB = [0, 0, 0];
  c.idx.forEach((i, j) => {
    for (let k = 0; k < 3; k++) { pA[k] += c.lam[j] * WA[i][k]; pB[k] += c.lam[j] * WB[i][k]; }
  });
  return { overlap: false, d: Math.sqrt(c.d2), pA, pB };
}

function hRange(V, n) {
  let mx = -Infinity, mn = Infinity, imx = 0, imn = 0;
  for (let i = 0; i < V.length; i++) {
    const s = V[i][0] * n[0] + V[i][1] * n[1] + V[i][2] * n[2];
    if (s > mx) { mx = s; imx = i; }
    if (s < mn) { mn = s; imn = i; }
  }
  return { mx, mn, imx, imn };
}

// penetration depth of overlapping convex polytopes A, B: min over candidate axes n of
// max_A a·n − min_B b·n (support function of A−B). Exact when the axes include every facet normal
// of the Minkowski difference: face normals of A, negated face normals of B, and the edge×edge
// cross products whose Gauss-map arcs intersect (Minkowski-face test); other pairs are skipped.
// EA/EB: edge vectors, GA/GB: the two adjacent outward face normals of each edge.
export function penetration(A, NA, EA, GA, B, NB, EB, GB) {
  let best = { h: Infinity };
  const test = (n) => {
    const a = hRange(A, n), b = hRange(B, n);
    const h = a.mx - b.mn;
    if (h < best.h) best = { h, n, pA: A[a.imx], pB: B[b.imn] };
  };
  for (const n of NA) test(n);
  for (const n of NB) test([-n[0], -n[1], -n[2]]);
  for (let i = 0; i < EA.length; i++) {
    const [a, b] = GA[i];
    const bxa = cross(b, a);
    for (let j = 0; j < EB.length; j++) {
      const c = [-GB[j][0][0], -GB[j][0][1], -GB[j][0][2]];
      const d = [-GB[j][1][0], -GB[j][1][1], -GB[j][1][2]];
      const cba = dot(c, bxa), dba = dot(d, bxa);
      const dxc = cross(d, c);
      const adc = dot(a, dxc), bdc = dot(b, dxc);
      if (!(cba * dba < 0 && adc * bdc < 0 && cba * bdc > 0)) continue;
      const e = cross(EA[i], EB[j]);
      const l = Math.hypot(e[0], e[1], e[2]);
      if (l < 1e-9) continue;
      const n = [e[0] / l, e[1] / l, e[2] / l];
      test(n);
      test([-n[0], -n[1], -n[2]]);
    }
  }
  return { d: -best.h, pA: best.pA, pB: best.pB, n: best.n };
}

// ---------------------------------------------------------------- model
export class HeadShellModel {
  constructor(geo) {
    this.geo = geo;
    this.Tbd0inv = flat(geo.T_bd0_inv);
    this.Thead = flat(geo.T_head_xl);
    this.zoff = geo.head_z_offset;
    this.headHull = HeadShellModel.hull(geo.head);
    this.pieces = geo.shell.map((s) => Object.assign(HeadShellModel.hull(s), { name: s.name }));
  }

  // {V, N, E (edge vectors), G (adjacent face normals per edge)} from an exported hull
  static hull(h) {
    return { V: h.v, N: h.n, E: h.e.map(([i, j]) => sub(h.v[j], h.v[i])), G: h.en };
  }

  // pose of the xl_330 head link in the body_down frame, for a relative pose q
  headInBody(q) {
    const T = poseMatrix(q);
    T[11] += this.zoff;
    return matMul(matMul(this.Tbd0inv, T), this.Thead);
  }

  // signed clearance [mm] (negative = penetration) + witness points (body_down frame) + piece index
  clearance(q, { all = false, hull = this.headHull } = {}) {
    const X = this.headInBody(q);
    const H = transformPoints(X, hull.V);
    let best = null;
    const per = [];
    for (let i = 0; i < this.pieces.length; i++) {
      const p = this.pieces[i];
      const g = gjk(H, p.V);
      let r;
      if (!g.overlap) r = { d: g.d, pA: g.pA, pB: g.pB };
      else {
        const NA = rotateVecs(X, hull.N), EA = rotateVecs(X, hull.E);
        const GA = hull.G.map(([a, b]) => rotateVecs(X, [a, b]));
        r = penetration(H, NA, EA, GA, p.V, p.N, p.E, p.G);
      }
      r.piece = i;
      per.push(r.d);
      if (!best || r.d < best.d) best = r;
    }
    if (all) best.per = per;
    best.X = X;
    return best;
  }
}
