# ruff: noqa
import json,glob,os,numpy as np,itertools
from reachy_mini_safeshell import Envelope
from reachy_mini_safeshell._core.frames import world_to_body
E=Envelope('pollen-fine')
M=lambda r,k:np.vstack([np.array(r[k]).reshape(3,4),[0,0,0,1]])
for f in sorted(glob.glob(__import__('sys').argv[1] + '/2*.jsonl')):
    R=[json.loads(x) for x in open(f)][1:]; o=[]
    for ph,g in itertools.groupby(R,lambda r:r['phase']):
        g=list(g)
        if ph in('approach','settle','between') or len(g)<5: continue
        t=np.array([r['t'] for r in g]); c=np.array([E.clearance_body(world_to_body(M(r,'measured'),r['measured_yaw']),witness=False) for r in g])
        v=np.zeros(len(c)); v[3:]=(c[:-3]-c[3:])/(t[3:]-t[:-3]); al=[r['t']-t[0] for r in g if 'allowed' in r['flags']]
        lag=max((abs(r['sent'][11]-r['asked'][11])*1e3 for r in g if r['sent']),default=0)
        z=np.array([r['measured'][11] for r in g])*1e3; s=np.array([r['sent'][11] if r['sent'] else np.nan for r in g])*1e3
        m=c<3; jit=np.std(np.diff(z[m],2)) if m.sum()>20 else np.nan
        o.append(f"{ph}: gap {c.min():.1f}, close<3 {v[m].max() if m.any() else 0:.0f}mm/s, <3mm {m.sum()*.02:.1f}s, rest from {al[0] if al else -1:.1f}s, dz {lag:.0f}, end z {z[-1]:.0f}, jitter {jit:.2f}")
    print(os.path.basename(f)[9:-6],'|',' || '.join(o))
