import sys
# ruff: noqa
exec(open(__import__('pathlib').Path(__file__).with_name('replay.py')).read().split("def main():")[0])
from reachy_mini.utils.interpolation import linear_pose_interpolation as L
w=load_move('waiting'); main='main' in sys.executable; print(sys.executable)
for T in (.6,1.0,1.7,3.0):
  for tagafter in ((None,'waiting') if main else (None,)):
    n=int(T*50); s=lambda x:x**3*(10-15*x+6*x*x)
    G=[L(w.head[-1],np.eye(4),s(k/n)) for k in range(1,n+1)]+[np.eye(4)]*200
    f=PredictiveFilter(PROF.native(),RM,causal=True,overrides=json.dumps(dict(rate_hz=50.,max_queries=600)))
    f.seed_measured(np.ascontiguousarray(w.head[0],float),float(w.body_yaw[0]))
    for h,y in zip(w.head,w.body_yaw): f.step(np.ascontiguousarray(h,float),float(y),0.,'waiting')
    y0=float(w.body_yaw[-1]); o=[];cl=[];g=[]
    for k,h in enumerate(G):
        p=f.step(np.ascontiguousarray(h,float),y0*(1-s(min(1,(k+1)/n))),0.,tagafter)[0]; o.append(np.array(p)); cl.append(('A' if 'allowed' in f.last['flags'] else '')+f.last['cls'][0]); g.append(f.last['target_head_mm'])
    e=np.array([np.linalg.norm(a[:3,3]-b[:3,3])*1e3 for a,b in zip(o,G)]); i=np.where(e>1)[0]
    print(f"glide {T}s tag after={tagafter}: max lag {e.max():.0f} mm, caught up {((i[-1]+1)*.02-T) if len(i) else -T:+.2f}s after glide end; z at end {o[n-1][2,3]*1e3:.0f}", ''.join(c[0] for c in cl[:n+30:4]), 'gap',[round(x,1) for x in g[:n+30:12]])
