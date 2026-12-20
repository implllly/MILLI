"""Independent geometric and force gates on every substep. No controller phase labels."""
from .gauge import *
def poses(c,r,world):
    delta=r[:,1:4]*1000.
    rot=Rot.from_quat(np.roll(r[:,4:8],-1,axis=1)).as_matrix()
    if world:
        delta=(delta-c.at)@c.R
        rot=c.R.T@rot
    return delta,rot
def longest(flags):
    # Half-open interval with earliest tie break.
    changes=np.flatnonzero(np.diff(np.r_[False,flags,False].astype('i1')))
    starts=changes[::2];ends=changes[1::2]
    if not len(starts):return 0,0
    j=(ends-starts).argmax()
    return int(starts[j]),int(ends[j])
def first(flags):
    return int(flags.argmax()) if np.any(flags) else -1
def judge(w,r):
    dt=w.m.opt.timestep;c=w.c;n=len(r)
    assert n and r.ndim==2 and r.shape[1]==w.width==48 and np.all(np.isfinite(r))
    np.testing.assert_allclose(r[:,0],np.arange(n)*dt,rtol=0.,atol=2.e-8)
    assert abs((r[:,4:8]**2).sum(1)-1.).max()<1.e-7
    xyz,M=poses(c,r,w.frame)
    pitch=np.degrees(np.arcsin(M[:,2,0].clip(-1.,1.)))
    roll=np.degrees(np.arctan2(M[:,2,1],M[:,2,2]))
    yaw=np.degrees(np.arctan2(M[:,1,0],M[:,0,0]))
    bend=r[:,8]*1000.
    half=c.rail/2.;low=-c.steel
    # Test the inside edges on BOTH faces of the tongue. A slanted toe which only
    # overlaps one corner of the steel does not qualify.
    def lips(x,z,sign):
        k=c.width/2.-.32
        xw=xyz[:,0]+x*M[:,0,0]+z*M[:,0,2]
        zw=xyz[:,2]+x*M[:,2,0]+z*M[:,2,2]
        inside=half-sign*xw-abs(M[:,0,1])*k
        surface=zw+abs(M[:,2,1])*k
        return inside,surface
    left,zl=lips(-15.51,-1.72,-1)
    right,zr=lips(15.82+c.bias+bend,-1.33,1)
    hook=(left>.55)&(left<3.52)&(zl<low-.038)&(zl>-4.0)&(abs(yaw)<4.)
    catch=(right>.26)&(right<2.36)&(zr<low-.024)&(zr>-3.8)
    grip=np.min(r[:,10:14],axis=1)>.01
    rack=r[:,34]+r[:,35]
    snapped=(r[:,21]<-.11)&(r[:,17]>.14)&(bend>.06)&hook&catch
    seated=snapped&(abs(xyz[:,2])<.12)&(abs(pitch)<.37)&(abs(roll)<.39)&(abs(yaw)<.68)
    grip0=first(grip&(rack>.015))
    ticks=np.arange(n)
    up=first((ticks>grip0)&grip&(xyz[:,2]>c.pickup[2]+9.)&(rack<=.001))
    hung=first((ticks>up)&grip&hook&(pitch>6.)&(pitch<19.5)&(abs(xyz[:,1]-c.bay)<2.4))
    deflected=first((ticks>hung)&grip&hook&(bend>.98)&(r[:,17]>.14))
    lock=first((ticks>deflected)&grip&seated&(r[:,19]>.16))
    # The seated checkpoint must precede the pull. No presumed knowledge of
    # when the operator intends to switch tasks or of the module's configuration.
    valid_pose=hook&catch&(abs(xyz[:,1]-c.bay)<.8)&(abs(pitch)<.70)&(abs(roll)<.48)&(abs(yaw)<.60)
    proof=valid_pose&grip&(r[:,9]>=1.55)&(r[:,20]<=-.17)&(r[:,21]<=-.17)&(r[:,38]<-1.1)&(r[:,42]<.001)
    if lock<0:proof[:]=False
    else:proof[:lock+1]=False
    # A proof on an earlier, subsequently detached module cannot qualify.
    detached=np.flatnonzero(~(hook&catch))
    if len(detached):proof[:detached[-1]+1]=False
    i,j=longest(proof)
    span=(j-i)*dt
    index=first((r[:,10:14].sum(1)<.008)&(np.arange(n)>=max(1,j)))
    if up>0 and j>up:loss=longest(~grip[up:j])
    else:loss=(0,n)
    long_drop=(loss[1]-loss[0])*dt
    count=max(1,round(.120/dt));last=slice(-count,None)
    # The lightest underside of any grip pad has cleared the 88 mm lever envelope.
    zpad=r[:,44:].min(axis=1)*1000.-(c.Z if w.frame else 0.)
    peak_bad=r[:,22].max()
    band=max(abs(r[last,38].mean()-9.81*c.mass),abs(r[last,38].max()-9.81*c.mass),abs(r[last,38].min()-9.81*c.mass))
    checks={
       'from_rack':0<=grip0<up and bool(np.all(r[:grip0+1,42]<5.2)),
       'tilted_entry':0<up<hung<deflected,
       'snap':deflected>=0 and deflected<lock and bend[:lock+1].max()-bend[lock]>.28,
       'two_sided_pull':span>=.030-1.e-9,
       'continuous_grip':j>i and long_drop<.00041,
       'unload':index>=j>0 and n-index>=count and r[last,10:14].max()<.003,
       'withdraw':n>=count and zpad[last].min()>92.,
       'both_undercuts':np.all(hook[last]&catch[last]) and r[last,39].min()>.006 and np.all(snapped[last]),
       'bearing':band<.064 and r[last,18:20].sum(1).min()>.12 and r[last,42].max()<.001,
       'row':max(abs(xyz[last,1]-c.bay))<=.55,
       'pose':max(abs(xyz[last,2]))<.072 and max(abs(xyz[last,0]))<.70 and max(abs(roll[last]))<=.19 and max(abs(pitch[last]))<=.20 and max(abs(yaw[last]))<=.25,
       'settled':np.ptp(xyz[last],axis=0).max()<.021 and np.ptp(bend[last])<.011 and np.ptp(pitch[last])<.06,
       'no_interference':peak_bad<.11 and r[:,36].max()<.02 and r[:,41].max()<.04,
       'forces':r[:,10:14].max()<=9.5 and r[:,37].max()<25. and r[:,9].max()<16. and r[:,9].min()>-19.,
       'overlap':r[:,25].max()<66. and r[:,30].max()<31.,
       'numerics':r[:,29].max()<w.m.opt.iterations and r[:,43].max()==0.
    }
    checks={k:bool(v)for k,v in checks.items()}
    event=lambda x:round(x*dt,8) if x>=0 else None
    stats={'grip':grip0,'clear':up,'hang':hung,'bend':deflected,'seat':lock,'pull':i if j>i else -1,
         'end_pull':j if j>i else -1,'release':index if j>i else -1}
    diagnostics=dict(continuous_grip=checks.pop('continuous_grip'))
    result=dict(passed=all(checks.values()),checks=checks,diagnostics=diagnostics,failed=[k for k,v in checks.items()if not v],events={k:event(v) for k,v in stats.items()},
        proof_ms=span*1.e3,hook_mean_N=-r[i:j,20].mean() if i<j else 0.,catch_mean_N=-r[i:j,21].mean() if i<j else 0.,
        mean_pull_N=r[i:j,9].mean() if j>i else 0.,min_pull_N=r[i:j,9].min() if j>i else 0.,
        peak_bend_mm=bend.max(),rest_bend_mm=bend[-1],final_position_mm=xyz[-1].tolist(),
        final_angles_deg=[roll[-1],pitch[-1],yaw[-1]],min_pad_z_mm=zpad[last].min(),max_drop_ms=long_drop*1000.,
        final_hook_mm=left[last].min(),final_catch_mm=right[last].min(),
        rack_N=r[:max(1,grip0+1),42].max(),peak_normal_N=r[:,37].max(),peak_pull_N=r[:,9].max(),peak_push_N=-r[:,9].min(),
        peak_interference_N=peak_bad,other=problem(w,r),overlap_um=r[:,25].max(),lip_um=r[:,30].max(),peak_pad_N=r[:,10:14].max(),
        worst_support_error_N=band,weight_N=c.mass*9.81,final_net_N=r[last,38].mean(),saturated=int((r[:,43]>0.).sum()),iterations=int(r[:,29].max()))
    return result
def rescore(name):
    from .drive import STORE,Panel,cutoff
    path=STORE/name
    z=json.loads((path/'summary.json').read_text());src=json.loads((path/'config.json').read_text())
    for k in ('trace','config','witness'):
        assert sha(path/(k+('.json'if k=='config'else'.npz')))==z[k]
    assert src['type']=='scripted'and src['engine']==mj.__version__ and not src['stop']
    c=Design(**src['design'])
    if src.get('profile'):
        from .profiled import ProfiledPanel
        assert src['profile']==ProfiledPanel.revision
        x=ProfiledPanel(c)
    else:x=Panel(c)
    w=Watch(x.m,c,True)
    assert sha(w.lib)==src['observer'] and textsha(x.xml)==src['xml']
    with np.load(path/'trace.npz')as data:
        u=data['commands'];q=data['qpos'];n=int(data['dwell'])
    with np.load(path/'witness.npz')as data:r=data['raw']
    assert len(r)==len(u)*n==len(q)*n==z['ticks']and len(q)==z['steps']
    assert np.all(u[:,[6,14]]==u[:,[7,15]])and np.all(u>=x.m.actuator_ctrlrange[:,0])and np.all(u<=x.m.actuator_ctrlrange[:,1])
    for k,b,width in (('free_base',1,7),('flexure',8,1)):
        a=x.m.joint(k).qposadr.item()
        np.testing.assert_array_equal(q[:-1,a:a+width],r[n::n,b:b+width])
        np.testing.assert_array_equal(x.d.qpos[a:a+width],r[0,b:b+width])
    assert not cutoff(r[:-n]) if len(r)>n else True
    assert cutoff(r[-n:])==z['fault']and z['finished']==(src['planned']==len(q))
    v=judge(w,r)
    v.update(id=name,strict=bool(v['passed']and z['finished']and not z['fault']),step_us=c.step,
        control=hashlib.sha256(u.data).hexdigest(),states=hashlib.sha256(q.data).hexdigest(),
        code={k:sha(k) for k in ('railmount/grade.py',)},**z)
    assert not v['strict']or all(sha(k)==s for k,s in src['source'].items())
    print('result',name,v['strict'],v['failed'],v['fault'],
       np.round([v[k]for k in ['proof_ms','mean_pull_N','hook_mean_N','catch_mean_N','peak_normal_N','peak_bend_mm','rest_bend_mm','min_pad_z_mm','rack_N','worst_support_error_N','peak_interference_N']],4).tolist(),flush=True)
    with (path/'grade.json').open('x')as f:json.dump(v,f,indent=2,allow_nan=False)
    return v
if __name__=='__main__':
    for arg in sys.argv[1:]:rescore(arg)
