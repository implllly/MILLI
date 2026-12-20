"""Seal installation grade. Only realised joint configurations, contacts and material states enter.
No target path, user action, phase name, time of transition or policy output is used.
"""
from .production import *
from railmount.grade import longest,first

def after(condition,j):
    if j<0:return -1
    v=first(condition[j+1:])
    return j+1+int(v) if v>=0 else -1

def sustained(condition,j,dt,sec):
    if j<0:return -1
    pairs=np.flatnonzero(np.diff(np.r_[False,condition[j+1:],False].astype(np.int8))).reshape(-1,2)+j+1
    for a,b in pairs:
        if b-a>=round(sec/dt):return int(a)
    return -1

def profile(x):
    """Infer the available radius and width from compiled collision geometry in the workpiece frame."""
    m=x.m;c=x.c
    z=[];rad=[]
    for code,name in [(BASE,'skirt'),(TOP,'upper')]:
        a=m.geom(name);i=a.id
        if not (m.geom_contype[i]==code and (m.geom_conaffinity[i]&RUB) and m.geom_type[i]==int(mj.mjtGeom.mjGEOM_MESH)):return None
        j=m.geom_dataid[i];k=m.mesh_vertadr[j]
        q=m.mesh_vert[k:k+m.mesh_vertnum[j]].astype(float)
        v=(q@Rot.from_quat(np.roll(m.geom_quat[i],-1)).as_matrix().T+m.geom_pos[i])*1.e3
        z.append(v[:,2].max()if code==BASE else v[:,2].min())
        rad.append(np.max(np.hypot(v[:,0],v[:,1]))*math.cos(math.pi/c.segments))
    i=m.geom('channel').id
    if m.geom_contype[i]!=ROOT or not m.geom_conaffinity[i]&RUB or m.geom_type[i]!=int(mj.mjtGeom.mjGEOM_CYLINDER):return None
    rr=m.geom_size[i,0]*1.e3
    return dict(bottom=z[0],top=z[1],bore=rr,lands=min(rad),depth=min(rad)-rr)

def clearance(x,qa):
    a=mj.MjData(x.m);c=x.c;d0=[]
    for q in qa:
        a.qpos[:16]=q[:16]
        mj.mj_kinematics(x.m,a)
        d0.append([np.linalg.norm(c.local(a.body(k).xpos))for k in ('shoe0','shoe1','sleeve')])
    return np.min(d0,axis=0)

def body_state(x):
    c=x.c;d=x.d;f=d.qpos[24:].reshape(c.n,7)
    y=c.local(f[:,:3]);p=y[:,:2];q=np.roll(p,-1,axis=0)
    theta=np.arctan2(p[:,0]*q[:,1]-p[:,1]*q[:,0],(p*q).sum(1))
    return dict(centre=y.mean(0).tolist(),winding=theta.sum()/math.tau,smallest_sector_deg=np.degrees(theta.min()))

def judge(x,r,joints,mode='install',instrumented=True,sample_ticks=None):
    c=x.c;m=x.m;n=len(r);dt=c.dt;dwell=round(.001/dt)
    if mode not in ('transfer','install')or not n or r.shape!=(n,96)or not np.isfinite(r).all():raise ValueError('unusable observations')
    if not (len(joints)>0 and np.shape(joints)[1]==16):raise ValueError('need both arms')
    np.testing.assert_allclose(r[:,0],np.arange(n)*dt,atol=1.e-7,rtol=0.)
    duration=n*dt;window=round(.150/dt);tail=r[-window:]
    W=c.mass*c.gravity;low=r.min(0);high=r.max(0);q0=tail.min(0);q1=tail.max(0)
    route=c.local(r[:,16:19]);dist=np.hypot(route[:,0],route[:,1])
    from_tray=np.hypot(route[:,0]-c.feed_pitch,route[:,1]-c.feed_back)
    support=(r[:,42]>.11*W)&(from_tray<1.9)
    pickup=(np.minimum(r[:,44],r[:,46])>.04*W)
    free=(r[:,42]<1.e-6)&(r[:,44]<1.e-6)&(r[:,46]<1.e-6)&(r[:,48]<1.e-6)
    above=(r[:,21]*1.e3>c.feed_h+3.5)&(r[:,42]<1.e-6)
    seated=(r[:,34]>.001)&(r[:,36]<1.e-6)&(np.abs(route[:,2]-c.start)<.85)&(dist<.78)&free&(r[:,26]>.014)
    orig=first(support)
    grab=after(pickup&support,orig)
    lift=after(pickup&above&(from_tray<15.),grab)
    arrive=after(pickup&above&(dist<8.)&(route[:,2]>c.apex+.1),lift)
    transfer=sustained(seated,arrive,dt,.042)
    gap=None
    if 0<lift<arrive:
        a,b=longest(~pickup[lift:arrive]);gap=(b-a)*dt*1.e3
    endpose=body_state(x)
    if sample_ticks is None:
        sample_ticks=dwell*np.arange(1,len(joints)+1)
    ii=np.asarray(sample_ticks)
    assert ii.ndim==1 and len(ii)==len(joints)and ii[-1]==n and (np.diff(np.r_[0,ii])>0).all()and np.diff(np.r_[0,ii]).max()<=dwell
    far=clearance(x,np.asarray(joints)[ii>n-window])
    plate=profile(x)
    diagnostics = dict(transport=bool(0 < lift < arrive and gap is not None and gap < .81))
    checks=dict(feed=0<=orig<grab<lift,
                transfer=0<arrive<transfer,held_then_released=transfer>arrive>0 and np.all(free[-window:]),
                tools_clear=far.min()>47. and np.max(tail[:,76])<.00001,unassisted=duration>=.15 and q1[79]<1.e-5,
                duration=.15<=duration<=15.+1.e-8,quiet=q1[12]<.005**2 and np.ptp(route[-window:],axis=0).max()<.032,
                no_collision=high[79]<.034 and high[78]<.011 and high[32]<.025,
                overlap=high[27]<.00025 and q1[27]<.000028,
                material=high[7]<1.29 and low[6]>.83 and low[24]>.10 and high[12]<19.**2,
                force=high[92]<23. and high[48]<18. and high[76]<52. and max(high[44],high[46])<2.5,
                iterations=high[30]<m.opt.iterations,
                speeds_and_effort=instrumented and limit_check(high))
    events={'feeder':orig,'grip':grab,'lift':lift,'arrive':arrive,'transfer':transfer}
    vals=dict(max_speed_m_s=math.sqrt(high[12]),max_strain_percent=100.*(high[7]-1.),
          minimum_section_mm=low[14]*2.e3,max_roll_deg=math.degrees(math.acos(np.clip(low[24],-1.,1.))),
          min_final_axis_mm=q0[21]*1000.,max_final_axis_mm=q1[22]*1000.,
          max_contact_N=high[92],max_overlap_um=high[27]*1.e6,end_overlap_um=q1[27]*1.e6,final_speed_mm_s=math.sqrt(q1[12])*1.e3,
          final_roll_deg=math.degrees(math.acos(np.clip(q0[24],-1.,1.))),free_distance_mm=far.tolist(),
          separation_ms=gap,unexpected_N=high[79],arm_speed_ratio=high[86]if instrumented else None,
          finger_mm_s=high[87]*1.e3 if instrumented else None,effort_ratio=high[88]if instrumented else None,
          hand_contact_N=high[[44,46]].tolist(),end_position=endpose,seat_profile=plate,weight_N=W,
          niter_reported=high[30],partial_island_fraction=r[:,94].mean(),guide_normal_N=tail[:,34].mean())
    if mode=='transfer':
        vertical=tail[:,35].mean()
        checks.update(guide=transfer>0 and np.all(seated[-window:]),no_press=high[48]<1.e-5 and high[38]<1.e-5 and high[76]<1.e-5,
                      gravity=abs(vertical-W)<.11*W)
    else:
        push=(r[:,48]>.035)&(r[:,49]<-.015)
        press=after(push&(r[:,34]>.001),transfer)
        expanded=after(push&(r[:,6]>1.089)&(r[:,21]*1.e3>c.z0-.05),press)
        shoulder=after((r[:,36]>.01)&(r[:,7]>1.1),expanded)
        root=after((r[:,38]>.02)&(r[:,83]>=math.ceil(.5*c.n)),shoulder)
        relaxed=(r[:,83]==c.n)&(r[:,38]>.15)&(r[:,26]>.021)&(r[:,23]<(c.z0+.014)*.001)
        final=sustained(relaxed&free&(r[:,76]<1.e-5),root-1,dt,.15)
        events.update(press=press,expanded=expanded,land=shoulder,groove=root,withdraw=final)
        vertical=tail[:,37].mean()+tail[:,39].mean()+tail[:,41].mean()
        shoulder_margin=min(-plate['bottom'],plate['top'])-q1[23]*1.e3 if plate else None
        checks.update(press=0<transfer<press<expanded,pass_shoulder=0<expanded<shoulder<root,
            snap=0<root<=final,compression=bool(plate)and plate['depth']>1.5 and plate['depth']<c.diameter-.03 and
                   abs(plate['bore']-c.groove)<.001 and shoulder_margin>=-.014 and q0[89]*1.e3>plate['bore']-.025 and
                   q1[89]*1.e3<plate['bore']+.041 and q0[90]*1.e3>plate['lands']+.069,
            all_sectors=q0[83]==c.n and q0[38]>.15 and q0[26]>.021 and q1[34]<1.e-5,
            winding=abs(endpose['winding']-1.)<1.e-7 and endpose['smallest_sector_deg']>1. and
                   q0[25]>2.94 and q1[25]<4.15 and q0[24]>math.cos(math.radians(20.)),
            continuous_support=np.all(relaxed[-window:]&free[-window:]) and q0[6]>1.002,
            gravity=abs(vertical-W)<.11*W)
        vals.update(shoulder_margin_mm=shoulder_margin,root_contacts=q0[83],root_normal_N=tail[:,38].mean(),
             axial_bound_mm=q1[23]*1.e3,radial_min_mm=q0[89]*1.e3,radial_max_mm=q1[90]*1.e3,
             petals_active=int(np.sum(high[60:68]>.025)),leaf_peak_N=high[60:68].tolist(),expand_mm=high[68:76].max()*1.e3,
             push_peak_N=-low[49],root_peak_N=high[38],strain_end=tail[:,6:8].mean()-1.)
    checks={k:bool(v)for k,v in checks.items()}
    failed=[k for k,v in checks.items()if not v]
    return dict(passed=all(checks.values()),checks=checks,diagnostics=diagnostics,
                outcome_rule='final_attempt_v1',failed=failed,mode=mode,
                times_s={k:round(i*dt,9)if i>=0 else None for k,i in events.items()},vertical_N=vertical,**vals)

def audit(k,mode='install',save=False):
    assert k.isalnum();p=STORE/k;f=p/'trace.npz'
    meta=json.loads((p/'summary.json').read_text());cfg=json.loads((p/'config.json').read_text())
    assert meta['trace']==sha(f)and meta['config']==sha(p/'config.json')and meta['witness']==sha(p/'witness.npz')
    active='pistongland/measure.cpp'in cfg['source']
    assert (rate_sources()if active else sources())==cfg['source']
    x=(Production if active else Machine)(Cell(**cfg['design']))
    assert digest(x.xml.encode())==cfg['model']
    with np.load(f)as z:
        joint=z['qpos'];v=z['qvel']
        mj.mj_setState(x.m,x.d,z['last'],mj.mjtState.mjSTATE_INTEGRATION)
        assert digest(joint.data)==meta['states']and np.array_equal(x.d.qpos,joint[-1])
        assert digest(z['commands'].data)==meta['control']
        assert len(joint)==meta['steps']and v.shape==(len(joint),x.m.nv)
    raw=read_observer(p/'witness.npz')
    assert raw.shape==(len(joint)*cfg['dwell'],96)and digest(raw.data)==meta['raw']
    rated=judge(x,raw,joint[:,:16],mode,active)
    vel=abs(v[:,[6,7,14,15]]).max()*1.e3
    if active:
        assert meta['rate_ok']==rated['checks']['speeds_and_effort']
        assert vel<=rated['finger_mm_s']+1.e-8
    grade=dict(key=k,mode=mode,method='meter-2'if active else'commissioning',file=sha(__file__),
               steps=meta['steps'],ticks=meta['ticks'],elapsed=meta['elapsed'],fault=meta['fault'],trace=meta['trace'],
               raw=meta['raw'],control=meta['control'],sampled_finger_mm_s=vel,strict=rated['passed'] and not meta['fault'],
               **{name:v for name,v in rated.items()if name!='mode'})
    print(k,mode,grade['strict'],grade['failed'],round(vel,4),[grade.get(t)for t in ['root_contacts','vertical_N','shoulder_margin_mm']],flush=True)
    if save:
        with (p/(mode+'.json')).open('x') as o:json.dump(grade,o,indent=2,allow_nan=False)
    return grade
if __name__=='__main__':
    for t in sys.argv[1:]:
        flag=t.startswith('+');k,*rest=t.lstrip('+').split(':')
        audit(k,*rest,save=flag)
