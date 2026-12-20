"""Simplified head hull for rim60 (A3b): a vertex subset of the exact 2,233-vertex hull, with its exact inward
error (max distance of the exact hull to the subset hull; add it to the margin if the subset is used).

Usage: HF_HUB_OFFLINE=1 python experiments/08_native_cost/simplify_head.py   (prints vertices, error and native query cost)
Result on the Mac: 0.53 mm for 587 vertices gives only 1.4x per query, so the exact hull is kept.
"""
import os
import sys
import time

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path[:0] = [HERE, os.path.join(HERE, "..", ".."), os.path.join(HERE, "..", "..", "experiments", "shared")]
from scipy.spatial import ConvexHull
from glue import profile_vertices, build_filter
from reachy_collision.moves import load_move

def pt_tri(P, A, B, C):
    # exact distances from points P (n,3) to triangle ABC (Ericson closest point), vectorised over P
    ab, ac = B-A, C-A
    ap = P-A; d1 = ap@ab; d2 = ap@ac
    bp = P-B; d3 = bp@ab; d4 = bp@ac
    cp = P-C; d5 = cp@ab; d6 = cp@ac
    vc = d1*d4-d3*d2; vb = d5*d2-d1*d6; va = d3*d6-d5*d4
    den = va+vb+vc; den = np.where(den==0, 1e-30, den)
    v = vb/den; w = vc/den
    Q = A + np.outer(v, ab) + np.outer(w, ac)
    # regions
    m = (d1<=0)&(d2<=0); Q[m]=A
    m = (d3>=0)&(d4<=d3); Q[m]=B
    m = (d6>=0)&(d5<=d6); Q[m]=C
    m = (vc<=0)&(d1>=0)&(d3<=0); t=d1/np.where(d1-d3==0,1e-30,d1-d3); Q[m]=A+np.outer(t,ab)[m]
    m = (vb<=0)&(d2>=0)&(d6<=0); t=d2/np.where(d2-d6==0,1e-30,d2-d6); Q[m]=A+np.outer(t,ac)[m]
    m = (va<=0)&((d4-d3)>=0)&((d5-d6)>=0); t=(d4-d3)/np.where((d4-d3)+(d5-d6)==0,1e-30,(d4-d3)+(d5-d6)); Q[m]=B+np.outer(t,C-B)[m]
    return np.linalg.norm(P-Q, axis=1)

def simplify(V, eps):
    # farthest-point seed, then add the vertices farthest outside the subset hull until all are within eps
    idx = [int(np.argmax(np.linalg.norm(V-V.mean(0),axis=1)))]
    d = np.linalg.norm(V-V[idx[0]],axis=1)
    for _ in range(31):
        idx.append(int(np.argmax(d))); d = np.minimum(d, np.linalg.norm(V-V[idx[-1]],axis=1))
    while True:
        h = ConvexHull(V[idx])
        out = (h.equations[:, :3] @ V.T + h.equations[:, 3:]).max(0)  # plane distance (lower bound)
        if out.max() <= eps: break
        cand = np.argsort(-out)[:20]
        idx += [int(c) for c in cand if out[c] > eps]
    h = ConvexHull(V[idx]); S = V[idx]
    outside = (h.equations[:, :3] @ V.T + h.equations[:, 3:]).max(0) > 1e-12
    P = V[outside]
    err = np.full(len(P), np.inf)
    for tri in h.simplices:
        err = np.minimum(err, pt_tri(P, *S[tri]))
    return S[h.vertices], float(err.max()) if len(P) else 0.0

head, shell, p = profile_vertices("rim60")
poses=[]
for n in ["dying1","side_peekaboo","mini-deep-sleep","dance3"]:
    tr=load_move(n); poses += [(tr.head[k], tr.body_yaw[k]) for k in range(len(tr))]
for eps in [None, 0.5e-3, 0.25e-3, 0.1e-3]:
    if eps is None: S, err = head, 0.0
    else: S, err = simplify(head, eps)
    f = build_filter("rim60", head_vertices=S)
    t=time.perf_counter()
    for T,b in poses: f.clearance(T,b)
    dt=(time.perf_counter()-t)/len(poses)
    print(f"eps {eps} vertices {len(S)} exact inward error {err*1e3:.3f} mm, per query {dt*1e6:.1f} us")
