"""Read-only checksum, per-sample pose and impulse checks on the M3 development bank."""
from .sensing import *
from .baseline import motor,native_hash
from .grade import decision
from .starts import GRID,deps
from .pocket import Setup,verify_handoff
from scipy.spatial.transform import Rotation as Rot
from time import perf_counter
from concurrent.futures import ProcessPoolExecutor
from functools import lru_cache
import sys
@lru_cache()
def reference():
    m,d=model(0);return m,d
def inspect(rows,states,sample,start,end,dt,plate):
    assert not np.isnan(states).any()and np.isfinite(rows).all()
    m,d=reference()
    n=len(rows);h=round(.001/dt)
    k=sample.astype(int)*h
    assert np.all(k>0) and np.all(np.diff(k)>0)and max(k)<=n
    q=states[k<n];t=k[k<n];z=rows[t]
    mat=lambda b:Rot.from_quat(np.roll(q[:,b:b+4],-1,axis=1))
    Q=mat(12);K=mat(19)
    u=Q.as_matrix()[:,:,2];a=q[:,9:12];point=a-.0142*u;v=q[:,16:19]
    local=Q.inv().apply(a+.0022*u-v)
    np.testing.assert_allclose(1000.*(plate[2]-point[:,2]),z[:,1],atol=1.e-9,rtol=0.)
    np.testing.assert_allclose(np.linalg.norm(point[:,:2]-plate[:2],axis=1)*1.e3,z[:,55],atol=3.e-10,rtol=0.)
    np.testing.assert_allclose(local[:,2]*1.e3,z[:,3],atol=1.e-8,rtol=0.)
    np.testing.assert_allclose(np.linalg.norm(local[:,:2],axis=1)*1.e6,z[:,4],atol=1.e-7,rtol=0.)
    np.testing.assert_allclose(np.arctan2(Q.as_matrix()[:,1,0],Q.as_matrix()[:,0,0]),z[:,60],rtol=0.,atol=2.e-10)
    np.testing.assert_allclose(states[:,7:9].sum(axis=1),rows[k-1,61],atol=1.e-12,rtol=0.)
    # Rows contain post-step translational velocity at the free joint origin, not at the mass centre.
    np.testing.assert_array_equal(rows[k-1,56],states[:,33]);np.testing.assert_array_equal(rows[k-1,57],states[:,39])
    if k[-1]==n:np.testing.assert_array_equal(states[-1],end)
    y=np.vstack([start,states[k<n],end]);s=np.r_[0,t,n]
    np.testing.assert_allclose(y[:,0]-start[0],s*dt,rtol=0.,atol=3.e-7)
    residual={}
    for name,j,b,vel in [('screw',48,12,31),('L_key',49,19,37)]:
        body=m.body(name);mass=float(body.mass[0]);rc=body.ipos
        local=np.cross(y[:,vel+3:vel+6],rc)
        pivot=Rot.from_quat(np.roll(y[:,b:b+4],-1,axis=1)).apply(local)[:,2]
        v=y[:,vel+2]+pivot
        loads=(rows[:,j]-9.81*mass)*dt
        impulse=np.add.reduceat(loads,s[:-1])
        err=mass*np.diff(v)-impulse
        residual[name]=dict(peak_Ns=float(np.max(abs(err))),sum_Ns=float(err.sum()),rms_Ns=float(np.sqrt(np.mean(err**2))))
    return residual
def withdrawal(z):
    m,d=reference();load(d,z);mj.mj_fwdPosition(m,d)
    return float(np.linalg.norm(d.site('right_tcp').xpos-d.qpos[8:11])*1.e3)
def check_one(t):
    a=t['key'];d=ROOT/'pilot'/a
    meta=read(d/'study.json');fp=d/'pilot.npz'
    assert t['cell']==meta['setup']and t['recipe']==meta['plan']
    assert sha(fp)==meta['file'] and t['seed']==meta['seed'] and t['layout']==meta['layout']
    c=Setup(**t['cell']);dt=c.step;h=round(.001/dt)
    with np.load(fp,allow_pickle=False)as f:
        rows=f['raw'];u=f['u'];q=f['q'];start=f['start'];end=f['end']
    assert len(u)==meta['steps']and len(rows)==len(u)*h==meta['physics']['ticks']
    np.testing.assert_array_equal(q[:,44:52],u[q[:,0].astype(int)-1])
    support=inspect(rows,q[:,1:],q[:,0],start,end,dt,np.array(c.plate))
    peak=decision(rows,dt,'half',meta['physics'])
    mm=withdrawal(end);peak['checks']['withdrawn']=mm>=14.;peak['detail']['tcp_distance_mm']=mm
    peak['failed']=[k for k,v in peak['checks'].items()if not v];peak['passed']=not peak['failed']
    cut=next((b for name,a,b in meta['events']if name=='arrival'),None)
    reached=cut is not None and len(u)>=cut
    prefix=verify_handoff(c,rows[:cut*h])if reached else 'not_available'
    return dict(key=a,summary_sha=sha(d/'study.json'),archive=meta['file'],ordered=motor(u),witness=motor(rows),
        primary=peak,steps=len(u),intent=t['intent'],layout=t['layout'],seed=t['seed'],precision=t['precision'],
        initial_z_mm=rows[0,1],prefix=prefix,launch=rows[cut*h-1,[1,26,55,7]].tolist()if reached else None,
        impulse=support)
def batch(n,dest):
    a=read(GRID);assert a['dependencies']==deps()and a['engine']==mj.__version__
    with ProcessPoolExecutor(n)as pool:
        data=list(pool.map(check_one,a['prescribed']))
    print('cases',len(data),sum(x['primary']['passed'] for x in data))
    for field in ('screw','L_key'):
        print(field,max(x['impulse'][field]['peak_Ns']for x in data))
    keys={'fastener/accept.py','fastener/grade.py'}
    save(ROOT/(dest+'.json'),dict(grid=sha(GRID),source={k:sha(k)for k in keys},results=data))
if __name__=='__main__':batch(int(sys.argv[1]),sys.argv[2])
