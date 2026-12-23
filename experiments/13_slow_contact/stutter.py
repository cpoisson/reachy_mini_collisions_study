# ruff: noqa
import json,glob,numpy as np
pit=lambda P:np.degrees(np.arctan2(-P[:,2,0],P[:,0,0]))
def st(f):
    R=[r for r in map(json.loads,list(open(f))[1:]) if r['phase']=='headbanger_combo']
    if len(R)<100: return
    X={k:np.array([r[k] for r in R]).reshape(-1,3,4) for k in('asked','sent','measured')}; t=np.array([r['t'] for r in R]); o=[]
    for k,P in X.items():
        for nm,s,th in(('z',P[:,2,3]*1e3,15),('pitch',pit(P),20)):
            v=np.diff(s)/.02; a=np.diff(v)/.02; ch=np.sign(v[np.abs(v)>th]); o.append(f"{k} {nm}: reversals {int((np.diff(ch)!=0).sum())} rms acc {np.sqrt((a**2).mean()):.0f}")
    s=X['sent']; same=np.abs(np.diff(s.reshape(len(s),-1),axis=0)).max(1)<2e-5; mov=np.abs(np.diff(X['asked'].reshape(len(s),-1),axis=0)).max(1)>1e-3
    print(f[-32:-6],'frozen ticks',int((same&mov).sum()),'late dt max %.0f ms'%(np.diff(t).max()*1e3)); print('   '+'\n   '.join(o))
for f in sorted(glob.glob(__import__('sys').argv[1] + '/*headbanger*')): st(f)
