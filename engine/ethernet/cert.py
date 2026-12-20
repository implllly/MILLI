"""Final independent full-cable trials with a measurement on every solver step.
The native observer does not command actions. The policy continues during release and retreat.
A separate destructive mechanical test acts on a copy of the final simulation state.
"""
from runtime_paths import native_name
from .trial import *
from .grip import insertion_grip
import ctypes as ct
import traceback
from pathlib import Path
from dataclasses import replace
BASE=Path('experiments/rj45')
FIELDS='time x y z tab f0 f1 f2 f3 f4 f5 f6 f7 wrong ears finger1 finger2 arm_env arm_self adjacent fixture peak geom1 geom2 mating env_a env_b stop grip iterations gate contacts'.split()
class Scope:
 def __init__(self,a):
    lib=ct.CDLL(str((BASE/native_name('scope')).resolve()))
    self.f=lib.sweep
    self.f.argtypes=[ct.c_void_p,ct.c_void_p,ct.c_int,ct.c_void_p,ct.c_int,ct.c_int,ct.c_int,ct.c_int,ct.c_int,ct.c_void_p]
    self.f.restype=ct.c_int
    self.a=a
    self.map=np.zeros(a.m.ngeom,dtype=np.int32)
    for i,name in enumerate(a.names):
        if name.startswith('blade'):self.map[i]=20+int(name[5])
        if name.startswith('leaf'):self.map[i]=10+int(name[4])
        if name.startswith('ear_'):self.map[i]=30
        if name.startswith('j_catch'):self.map[i]=31
        if name.startswith('j_end'):self.map[i]=32
        if name.startswith('j_gate'):self.map[i]=35
        if name in ('mould','collar'):self.map[i]=33
        if name in ('nose','shaft','web','guide_a','guide_b'):self.map[i]=34
        for j,fing in enumerate(a.r.spec.fingers):
            if a.m.body(fing).id==a.m.geom_bodyid[i]:self.map[i]=1+j
    self.parts=[];self.sid=a.m.body('socket').id
 def advance(self,n):
    a=self.a
    out=np.zeros((n,len(FIELDS)),np.float64)
    assert self.f(a.m._address,a.d._address,n,self.map.ctypes.data,a.j,a.idp,self.sid,a.r.n,a.r.wrist,out.ctypes.data)==0
    self.parts.append(out)
 def signal(self):return np.concatenate(self.parts)
def branch(r):
    # Isolated 2 N pullback after the filmed policy has terminated. Not part of the policy's trajectory.
    a=r.a;m=a.m;d=a.d;end=packet(a);o=Scope(a)
    dt=m.opt.timestep
    # First a 2 N service pull, then a separate ramp to 5 N to overcome stiction and check the ears.
    for j in range(80):
        stage2=3.*np.clip((j-39.)/20.,0.,1.)
        d.xfrc_applied[a.idp,:3]=-a.c.U*(2.*min(1.,(j+1)/20.)+stage2)
        o.advance(round(.004/dt))
    data=o.signal()
    mj.mj_setState(m,d,end,STATE)
    assert np.array_equal(packet(a),end)
    mj.mj_forward(m,d)
    return data
def audit(r,raw,pull,t0,*,pull_meter=None):
    m=r.m;a=r.a
    n=round(.1/m.opt.timestep)
    v=raw[-n:];end=pull[-(n//2):]
    moving=raw[raw[:,0]>=t0-1e-5]
    def peak(z,i):return float(np.max(z[:,i]))
    def pairs(z):
        i=int(z[:,21].argmax());g,h=z[i,22:24].astype(int)
        return [a.names[g],a.names[h]]
    good,grip=insertion_grip(moving,m.opt.timestep)
    close=len(v)==n and np.min(v[:,5:13])>.01 and np.max(raw[:,13])<=.01
    lock=np.max(v[:,1])<=12.90 and np.min(v[:,1])>11.705 and np.max(abs(v[:,4]))<.8 and np.min(moving[:,4])<-2.
    openok=np.max(v[:,28])<.01 and r.r.gap(r.d)>17 and np.linalg.norm(r.reltcp()-a.pose()[:3])>15.
    safety=peak(raw,17)<.05 and peak(raw,18)<.05 and peak(raw,19)<.05 and peak(moving,20)<.05
    quality=peak(raw,24)<=20. and peak(raw,21)<=40. and peak(raw,29)<m.opt.iterations and not r.d.warning.number.any()
    service=pull[:len(pull)//2]
    service_min_x=float(np.min(service[:,1]))
    pull_wrong_max=peak(pull,13)
    if pull_meter is not None:
        # Keep the original native report byte-compatible for exact replay.
        pull_meter.update(service_min_x=service_min_x,pull_wrong_max=pull_wrong_max)
    good2=service_min_x>11.70 and np.min(service[:,5:13])>.01
    retained=(good2 and np.min(end[:,1])>=11.70 and np.min(end[:,14])>.1
              and np.min(end[:,5:13])>.01 and pull_wrong_max<.01)
    hang=retained and peak(pull,24)<=20. and peak(pull,29)<m.opt.iterations
    checks=dict(pins=close,lock=lock,released=openok,free=safety,quality=quality,pull=hang)
    checks={k:bool(u)for k,u in checks.items()}
    return dict(passed=all(checks.values()),checks=checks,diagnostics=dict(control=good),**grip,
        pin_min=float(np.min(v[:,5:13])),peak_um=peak(raw,21),pair=pairs(raw),mate_um=peak(raw,24),
        bad=[peak(raw,i)for i in (17,18,19)],solver=peak(raw,29),final_x=float(v[-1,1]),peak_x=peak(raw,1),
        service_x=float(service[-1,1]),service_min_pin=float(np.min(service[:,5:13])),service_catch=peak(service,14),
        pull_x=float(np.min(end[:,1])),pull_min_pin=float(np.min(end[:,5:13])),pull_catch=float(np.min(end[:,14])),
        pull_peak_um=peak(pull,24),pull_solver=peak(pull,29),airgap_mm=float(r.r.gap(r.d)),pull_min_tab=float(np.min(end[:,4])))
def selected():
    loc=ROOT/'search01';choices=json.loads((loc/'selection.json').read_text())
    w=np.load(loc/(choices['winner']+'.npy'))
    assert sha(w)==choices['digest']
    return w,choices['winner']
def full(k,seed,dst,kw):
    folder=BASE/dst;folder.mkdir(exist_ok=True,parents=True)
    name='%s-%d'%(k,seed)
    tm=time.time();W,actor=selected()
    c=setup(k,**kw)
    s=Run(Cell(c),False)
    s.meter=Scope(s.a)
    s.carry(*hand(seed))
    h=s.d.time;start=packet(s.a)
    print(k,seed,'handoff',s.a.pose().round(4),round(time.time()-tm,2),flush=True)
    result=policy(s,W)
    raw=s.meter.signal()
    pull=branch(s)
    info=audit(s,raw,pull,h)
    data=dict(arm=k,seed=seed,actor=actor,policy_sha=sha(W),handoff_s=h,state_sha=sha(start),screen=result,
          audit=info,elapsed_s=time.time()-tm,setup=asdict(c),fields=FIELDS)
    s.save(dst+'/'+name)
    np.savez_compressed(folder/(name+'-meter.npz'),measure=raw,pull=pull,obs=s.obs,actions=s.actions)
    (folder/(name+'.json')).write_text(json.dumps(data,indent=2))
    print(k,seed,actor,result['success'],round(data['elapsed_s'],2),json.dumps(info),flush=True)
if __name__=='__main__':
    dst=sys.argv[1]
    for arg in sys.argv[3:]:
        k,seed=arg.split('/')
        try:full(k,int(seed),dst,json.loads(sys.argv[2]))
        except Exception:traceback.print_exc()
