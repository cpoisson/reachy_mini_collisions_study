import sys
# ruff: noqa
exec(open(__import__('pathlib').Path(__file__).with_name('replay.py')).read().split("def main():")[0])
from reachy_mini.utils.interpolation import linear_pose_interpolation as L
s=lambda x:x**3*(10-15*x+6*x*x); main='main' in sys.executable
rng=np.random.default_rng(1); bad={}; N={}; lag=[]
def scan(kind,H,Y,tag):
    for T in (.5,1.,2.,3.,5.):
        f=PredictiveFilter(PROF.native(),RM,causal=True,overrides=json.dumps(dict(rate_hz=50.,max_queries=600)))
        try: f.seed_measured(np.ascontiguousarray(H[0],float),float(Y[0]))
        except ValueError: pass
        for h,y in zip(H,Y): p=f.step(np.ascontiguousarray(h,float),float(y),0.,tag)[0]
        n=int(T*50); end=np.eye(4)
        for k in range(1,n+101):
            u=s(min(1,k/n)); p=np.array(f.step(np.ascontiguousarray(L(H[-1],end,u),float),float(Y[-1])*(1-u),0.)[0])
        e=np.linalg.norm(p[:3,3])*1e3 if np.isfinite(p).all() else 999; N[kind]=N.get(kind,0)+1
        if e>1: bad.setdefault(kind,[]).append((T,round(e)))
for n in library_names():
    n=n.split(':')[1]; m=load_move(n)
    for frac in (1.,.75,.5,.25): 
        k=max(5,int(len(m.head)*frac)); scan('library, cut at '+str(frac),m.head[max(0,k-150):k],m.body_yaw[max(0,k-150):k],n)
w=load_move('waiting').head[-1]
def R3(a):
    x,y,z=np.radians(a); c,q=np.cos,np.sin
    return np.array([[c(z),-q(z),0],[q(z),c(z),0],[0,0,1]])@np.array([[c(y),0,q(y)],[0,1,0],[-q(y),0,c(y)]])@np.array([[1,0,0],[0,c(x),-q(x)],[0,q(x),c(x)]])
for i in range(120): # slow descents to random resting poses, 4 s, then 3 s still
    E=np.eye(4); E[:3,:3]=R3(rng.uniform((-20,-25,-30),(20,30,30))); E[:3,3]=rng.uniform((-.015,-.015,-.045),(.015,.015,-.02))
    H=[L(np.eye(4),E,s(k/250)) for k in range(251)]+[E]*150; scan('random slow descent',np.array(H),[0.]*len(H),None)
print(sys.executable); print({k:f"{len(bad.get(k,[]))}/{v} stuck {bad.get(k,[])[:6]}" for k,v in N.items()})
