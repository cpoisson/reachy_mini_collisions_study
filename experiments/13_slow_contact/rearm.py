# ruff: noqa
import sys,json,os
import numpy as np
exec(open(__import__('pathlib').Path(__file__).with_name('replay.py')).read().split("def main():")[0])
def live(H,Y,T):
    f=PredictiveFilter(PROF.native(),RM,causal=True,overrides=json.dumps(dict(rate_hz=50.,max_queries=600,slow_rearm_s=T)))
    try: f.seed_measured(np.ascontiguousarray(H[0],float),float(Y[0]))
    except ValueError: pass
    r=dict(p=[],b=[],g=[],q=[],a=[],c=[],n=[])
    for h,y in zip(H,Y):
        o=f.step(np.ascontiguousarray(h,float),float(y),0.)[0]; l=f.last; ok=np.isfinite(o).all()
        r['p'].append(np.array(o) if ok else r['p'][-1] if r['p'] else h); b=np.asarray(l['body_pose']); r['b'].append(b if np.isfinite(b).all() else (r['b'][-1] if r['b'] else np.eye(4)))
        r['g'].append(l['target_head_mm']); r['q'].append(l['request_head_mm']); r['a'].append('allowed' in l['flags']); r['c'].append(l['cost_s']*1e6); r['n'].append(l['queries'])
    return {k:np.array(v) for k,v in r.items()}
names=[n.split(':',1)[1] for n in library_names()]; M={n:load_move(n) for n in names}; w=M['waiting']
Ts=(1e9,.5,1.,2.)
print('## previous move, then waiting: time until within 0.5 mm of its request (s) / max closing speed out mm/s / predicted head rule contacts while not touching')
for f in ('neutral','dying1','lonely1','curious1','headbanger_combo','fear1'):
    H=[np.eye(4)]*25 if f=='neutral' else list(M[f].head); Y=[0.]*25 if f=='neutral' else list(M[f].body_yaw); n=len(H); o=[]
    for T in Ts:
        r=live(H+list(w.head),Y+list(w.body_yaw),T); d=r['g'][n:]-r['q'][n:]; i=np.where(np.abs(d)<.5)[0]
        o.append(f"{T:g}: "+(f"{i[0]*.02:.2f}s" if len(i) else 'never')+f" vmax {closing(r['g'],np.r_[np.zeros(n,bool),np.ones(len(d),bool)]):.0f}")
    print(f,' | '.join(o))
print('## library live: moves whose output differs from the pure latch by more than 0.2 mm')
B={n:live(m.head,m.body_yaw,1e9) for n,m in M.items()}
for T in Ts[1:]:
    print('T',T)
    for n,m in M.items():
        r=live(m.head,m.body_yaw,T); d=np.linalg.norm(r['p'][:,:3,3]-B[n]['p'][:,:3,3],axis=1)*1e3
        if d.max()>.2:
            _,hr,rod=pred(r['b']); _,h0,rod0=pred(B[n]['b']); a=r['a']
            print(f" {n}: allowed {a.sum()*.02:.1f}s from {np.argmax(a)*.02:.1f}/{len(a)*.02:.1f}s, gap min {B[n]['g'].min():.1f}->{r['g'].min():.1f}, toggles {int((a[1:]!=a[:-1]).sum())}, vclose allowed {closing(r['g'],a)} pred, head pred<0 frames not allowed {int(((hr<0)&~a).sum())} (was {(h0<0).sum()}), rod<0 {(rod<0).sum()} (was {(rod0<0).sum()}), vclose any <6 {closing(r['g'],r['g']<6):.0f}")
