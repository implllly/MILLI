"""Held-out handoffs use different translations and rotations. Physical transfer always from the feeder.
For efficient RL training only, warm starts store all integrated state after an identical transport.
"""
from .roll import *
import hashlib,time,json
from functools import lru_cache
from concurrent.futures import ProcessPoolExecutor
ROOT=Path('experiments/rj45/rl01')
STATE=mj.mjtState.mjSTATE_INTEGRATION
def packet(a):
    v=np.empty(mj.mj_stateSize(a.m,STATE))
    mj.mj_getState(a.m,a.d,v,STATE)
    return v
def sha(v):return hashlib.sha256(np.ascontiguousarray(v).tobytes()).hexdigest()
def hand(seed):
    rng=np.random.default_rng(seed)
    x=rng.uniform(-12.,-5.)
    radius=np.sqrt(rng.uniform(.7**2,4.55**2));p=rng.uniform(-np.pi,np.pi)
    return np.array([x,radius*np.cos(p),radius*np.sin(p)]),rng.uniform([-1.55,-1.12,-1.4],[1.55,1.12,1.4])
@lru_cache(2)
def prepared(c):return Cell(c)
def transfer(c,seed,debug=False):
    s=Run(prepared(c),debug)
    s.carry(*hand(seed))
    return s
def file(c,seed):return ROOT/'starts'/('%s_%d_%d_%d.npz'%(c.k,seed,c.step_us,c.cord))
def save(t):
    c,seed=t
    p=file(c,seed);p.parent.mkdir(parents=True,exist_ok=True)
    if p.exists():return p.name+' ready'
    r=transfer(c,seed);v=packet(r.a)
    if r.bad or np.linalg.norm(r.a.pose()[:3]-r.tip)>2.5 or r.d.warning.number.any():
        raise ValueError((c,seed,r.bad,r.a.pose(),r.tip))
    np.savez_compressed(p,v=v,tip=r.tip,g=r.g,att=r.att,q=r.q,setup=json.dumps(asdict(c)),digest=sha(v))
    return [p.name,r.a.pose().round(3).tolist(),r.r.gap(r.d),r.peak,len(r.bad)]
@lru_cache(196)
def get(c,seed):
    with np.load(file(c,seed),allow_pickle=False)as z:
        assert asdict(Setup(**json.loads(str(z['setup']))))==asdict(c)
        v=z['v'];assert sha(v)==str(z['digest'])
        return v,z['tip'],z['att'],float(z['g']),z['q']
def resume(c,seed):
    s=Run(prepared(c),False)
    v,s.tip,s.att,s.g,s.q=get(c,seed)
    mj.mj_resetData(s.m,s.d)
    mj.mj_setState(s.m,s.d,v,STATE)
    assert np.array_equal(packet(s.a),v)
    s.r.att=c.H@R.from_rotvec(np.deg2rad(s.att)).as_matrix()@rot(-c.beta)@rot(yaw=180*int(c.flip))@s.r.fixed
    return s
if __name__=='__main__':
    lo,n,workers,cord,step=map(int,sys.argv[1:6])
    jobs=[(setup(k,cord=cord,step_us=step),seed) for seed in range(lo,lo+n) for k in ARMS]
    with ProcessPoolExecutor(workers)as pool:
        v=[pool.submit(save,i)for i in jobs]
        for j,a in enumerate(v):
            try:print(j,a.result(),flush=True)
            except Exception as e:print(j,'failed',str(e),flush=True)
