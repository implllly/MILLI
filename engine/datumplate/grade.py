"""Direct acceptance tests for the machined bridge. No motion phase, recipe ID, expected result or control signal is read."""
from .meter import *
MODES=('lift','first','seat','inspect')
def first(mask,after=-1):
    if after is None or after+1>=len(mask):return None
    q=mask[after+1:];i=int(q.argmax())
    return after+1+i if q[i]else None
def intervals(mask):
    return np.flatnonzero(np.diff(np.r_[False,mask,False].astype(np.int8))).reshape(-1,2)
def span(mask,n,after=-1):
    if after is None or after+1>=len(mask):return None
    q=intervals(mask[after+1:])
    b=q[q[:,1]-q[:,0]>=n]
    return int(b[0,0]+after+1)if len(b)else None
def last_span(mask, length, after):
    """Start of the last qualifying run after a required event."""
    if after is None:
        return None
    runs = intervals(mask[after+1:])
    valid = runs[runs[:, 1] - runs[:, 0] >= length]
    return int(valid[-1, 0] + after + 1) if len(valid) else None


def width(mask):
    a=intervals(mask)
    return int(max(a[:,1]-a[:,0],default=0))
def radial(c,j,x,y):
    # Furthest point on the true round section, or intersection of four flats and the cylinder.
    R=c.rub
    rho=np.hypot(x,y)
    if j==0 or c.profile=='round':return rho+R
    if c.profile=='missing':return np.full_like(rho,np.inf)
    u,v=np.radians(c.clock),c.flat*.5
    u1=abs(math.cos(u)*x+math.sin(u)*y);v1=abs(-math.sin(u)*x+math.cos(u)*y)
    # The outward normal is either on the remaining arc, at its end, or at the end of a relief.
    h=np.hypot(u1+v,v1+math.sqrt(R*R-v*v))
    return np.where(u1*R<=v*rho,rho+R,np.maximum(h,np.hypot(u1+R-c.relief,v1)))
def straight(c,r,j):
    """Independent conservative containment of straight shanks in unchamfered bores, in mm.
    Enlarge each axial interval by the projection of the tilted cylinder's radius. Check the
    horizontal section against an inscribed circle of the through-hole. Convexity bounds
    every intermediate section by the worse endpoint. The tapered lead and end chamfers
    are covered by the contact test separately. No contact mesh enters this check.
    """
    X=r[:,15:18];Z=r[:,18:21];Y=np.cross(Z,X)
    center=r[:,12:15]*1000.-c.target
    W=center+c.centers[j,0]*X+c.centers[j,1]*Y;W[:,:2]-=c.dowels[j]
    # z=0 here denotes the nominal support plane.
    W[:,2]+=c.thick*.5
    zz=np.maximum(.8,Z[:,2])
    sl=c.bore*.5*np.hypot(Z[:,0],Z[:,1])
    bd=(.5*c.thick-c.edge)*zz
    H=c.heights[j]-c.lead
    bottom=np.maximum(-c.standoff,W[:,2]-bd-sl)
    top=np.minimum(H,W[:,2]+bd+sl)
    # At a fixed fixture height the tilted bore has elliptical cross-section.
    def peak(z):
        delta=(z-W[:,2])/zz
        return radial(c,j,W[:,0]+Z[:,0]*delta,W[:,1]+Z[:,1]*delta)
    gap=c.bore*.5-np.maximum(peak(bottom),peak(top))
    # Guaranteed engaged length uses the smaller (inscribed) interval.
    length=np.minimum(H,W[:,2]+bd-sl)-np.maximum(0.,W[:,2]-bd+sl)
    return gap,length
def centers(c,r):
    X=r[:,15:18];Z=r[:,18:21];Y=np.cross(Z,X)
    base=r[:,12:15]*1000.-c.target-(Z-np.array([0.,0.,1.]))*c.thick*.5
    result=[]
    for j in range(2):
        v=base+c.centers[j,0]*X+c.centers[j,1]*Y
        v[:,:2]-=c.dowels[j];result.append(v)
    return result
def support(m,c,r,p):
    n=len(r);weight=m*9.81
    force=r[:,32:35];load=force.sum(1)
    balanced=(load>.86*weight)&(load<1.14*weight)&(force.min(1)>.05*weight)
    g=r[:,18:21]
    # Height of the actual underside above each nominal rest location.
    base=p[:,2]+c.thick*.5-c.thick*.5/np.maximum(g[:,2],.8)
    error=np.zeros(n)
    for x,y in c.stations:
        dz=base-((x-p[:,0])*g[:,0]+(y-p[:,1])*g[:,1])/np.maximum(g[:,2],.8)
        error=np.maximum(error,abs(dz))
    near=(abs(p[:,2])<.017)&(error<.025)&(abs(r[:,23])<np.radians(.106))
    near&=(np.linalg.norm(p[:,:2],axis=1)<.12)&(g[:,2]>np.cos(np.radians(.052)))
    return load,balanced,near,error
def inspection(x,r,after,fit,near,load):
    c=x.c;z=r[:,6:9]*1000.;dt=c.dt;h=round(.08/dt)
    n=len(r);ball=r[:,35];w=x.mass*9.81
    active=ball>.018;last=-1 if after is None else after
    above=z[:,2]-c.center[2]-c.thick
    far=(above>4.5)&(~active)
    # A probe visit is separated from the next by an actual lift; contact chatter is not a second touch.
    visits=[]
    for start,end in intervals(~far):
        if not active[start:end].any():continue
        visits.append((int(start),int(end)))
    events=[];valid=after is not None
    pads=(r[:,32:35].min(1)>.015)
    held=(r[:,24:26].max(1)<.0001)&(r[:,5]*1000.-c.center[2]>22.)
    still=(r[:,21]<.00019)&(r[:,22]<.005)
    spring=c.probe_stiffness*r[:,1]+c.probe_mass*9.81+c.probe_damping*r[:,2]
    aligned=(r[:,69]>math.cos(math.radians(.22)))&(r[:,10]>.0156)&(r[:,10]<.0164)
    steady=(ball>.30)&(ball<.56)&(abs(r[:,2])<.0004)&(abs(spring-ball)<.006)
    steady&=pads&held&still&near&fit&aligned&(abs(load+r[:,62]-w)<.040)&(abs(above)<.025)
    bad=0
    for i,(l,u)in enumerate(visits):
        s=slice(l,u);q=active[s];xyz=z[s][q,:2];t=int(np.flatnonzero(q)[0]+l)
        radial=np.linalg.norm(xyz[:,None]-c.touch[None,:,:2],axis=2)
        j=int(np.argmin(radial.mean(0)))
        err=float(np.max(radial[:,j]));support=r[s,32+j]
        # The approached station must carry some of this load.
        ok=(support>.28*w)&steady[s]
        a=span(ok,h)
        dwell=width(ok)*dt*1.e3
        if err>.25 or t<=last:bad+=1
        if a is None or err>.25 or t<=last:valid=False
        entry=dict(station=j,first_s=round(t*dt,8),peak_N=float(np.max(ball[s])),
            max_error_mm=err,longest_ms=round(dwell,6),stable_s=None,mean_N=None,mean_stroke_mm=None,
            mean_dz_um=None,mean_reaction_N=None,stroke_balance_mN=None)
        if a is not None:
            mode=slice(a+l,a+l+h)
            entry.update(stable_s=round((a+l)*dt,8),mean_N=float(ball[mode].mean()),mean_stroke_mm=float(r[mode,1].mean()*1000.),
                mean_dz_um=float(above[mode].mean()*1000.),mean_reaction_N=float(r[mode,j+32].mean()),
                stroke_balance_mN=float(np.max(abs(ball[mode]-spring[mode]))*1000.))
        if i<16:events.append(entry)
        last=u
    # Keep every visit in the dwell and targeting checks, including the optional repeat.
    sequence=[u['station']for u in events]
    count_ok=len(visits) in (3,4)
    ordered=sequence in ([0,1,2], [0,0,1,2], [0,1,1,2], [0,1,2,2])
    report=dict(count=len(visits),sequence=sequence,recheck_limit=1,visits=events,peak_N=float(ball.max()),mistarget=bad,
        free_um=float(r[-min(len(r),h):,1].mean()*1.e6),expected_um=-c.probe_mass*9.81e6/c.probe_stiffness)
    lift=(far[-min(h,n):].all()and abs(report['free_um']-report['expected_um'])<.8 and n>=h)
    rules=dict(gauge_after_stability=after is not None and not active[:after+1].any(),
        gauge_addresses=count_ok and set(sequence)=={0,1,2} and bad==0,
        ordered=ordered,gauge_settled=valid and count_ok,
        stylus_force=bool(ball.max()<.665),gauge_retracted=bool(lift))
    return report,rules
def evaluate(x,r,rate):
    assert len(r)>0 and r.shape[1]==80 and np.isfinite(r).all()and rate['ticks']==len(r)
    c=x.c;dt=c.dt;n=len(r);h=round(.15/dt);b=round(.08/dt);ticks=lambda a:round(.001*a/dt)
    assert np.allclose(r[:,0],np.arange(n)*dt,atol=1.e-7,rtol=0.)
    clk=lambda q:None if q is None else round(q*dt,8)
    hi=r.max(0);lo=r.min(0);wt=x.mass*9.81;late=slice(-h,None)
    xyz=r[:,12:15]*1.e3;p=xyz-c.target
    upright=r[:,20]>math.cos(math.radians(2.))
    loose=r[:,24:26].max(1)<.0001;grip=r[:,24:26].min(1)>.080
    tray=r[:,28:32].sum(1)
    stock=(tray>.65*wt)&(r[:,28:32].min(1)>.01)&(np.linalg.norm((xyz-c.stock)[:,:2],axis=1)<.72)
    air=(tray<.0001)&(xyz[:,2]>c.stock[2]+.5*c.thick+12.)&grip&upright
    start=span(stock&loose,ticks(20))
    acquired = first((tray > .42*wt) & grip, start)
    supported_pick = span((tray > .42*wt) & grip, ticks(25), start)
    lift=span(air,ticks(52),acquired)
    v0,v1=centers(c,r)
    d0=c.heights[0]-v0[:,2];d1=c.heights[1]-v1[:,2]
    e0=np.linalg.norm(v0[:,:2],axis=1);e1=np.linalg.norm(v1[:,:2],axis=1)
    # Under both shanks the center offsets cannot by themselves prove containment.
    known=c.profile!='missing'
    leader=(d0>c.lead+.34)&(e0<.19)&(d1<-.25)&(e1<1.55)&upright&grip
    major=span(leader,ticks(5),lift)
    both=(d0>c.lead+1.)&(d1>1.)&(e0<.16)&(e1<1.48)&upright&grip&known
    entry=span(both,ticks(6),major)
    # Pair the final release with the final shared-support interval.
    # Regrasping a supported plate must not select an earlier handover.
    release = last_span(loose, ticks(3), entry)
    load,balanced,near,error=support(x.mass,c,r,p)
    shared=grip&(load>.5*wt)&((r[:,32:35]>.005).sum(1)>=2)&near
    together = last_span(shared[:release], ticks(20), entry)
    def gaps(begin,end):
        if begin is None or end is None or begin>=end:return None
        return round(width(~grip[begin:end])*dt*1000.,7)
    no_drop=lambda j:acquired is not None and j is not None and j>acquired and gaps(acquired,j)<1.
    # Evaluate the continuous walls only where a flat, nearly seated plate could meet both shanks.
    fit=np.zeros(n,bool);axial=[]
    for j in range(2):
        z=near.nonzero()[0];gap=np.full(n,-100.);length=np.full(n,-100.)
        if len(z)and known:gap[z],length[z]=straight(c,r[z],j)
        ok=(gap>=-.00025)&(length>(9.2 if j==0 else 2.1))
        if j==0:fit=ok
        else:fit&=ok
        axial.append(dict(index=j,contained=bool(ok[late].all()and n>=h),
          clearance_um=float(gap[late].min()*1000.)if known and near[late].all()else None,
          straight_mm=float(length[late].min())if known and near[late].all()else None))
    idle=(r[:,21]<.00022)&(r[:,22]<.0045)&(r[:,5]*1000.-c.center[2]>22.)&(r[:,8]*1000.-c.center[2]>19.)
    clear=loose&(r[:,35]<1.e-5)&idle
    free=clear&balanced&near&fit
    resting = span(free, h, None if release is None else release-1)
    hand=bool(entry is not None and release is not None and together is not None and together+ticks(20)<=release)
    continuity=bool(hand and no_drop(together+ticks(20))and
         not (~near[together:release]).any()and
         span((load<wt*.4)[together:release],ticks(1))is None)
    free_hold=bool(resting is not None and n>=h and free[late].all())
    report,probed=inspection(x,r,None if resting is None else resting+h-1,fit,near,load)
    g=grip&leader&(r[:,21]<.00036)&(r[:,22]<.006)
    ends=bool(n>=b and g[-b:].all())
    raised=bool(n>=b and air[-b:].all()and (r[-b:,21]<.00036).all()and (r[-b:,22]<.006).all())
    # Common limits apply to the full physical tape, including motion after nominal completion.
    checks=dict(source=start is not None and start*dt<.06,proper_face=bool(upright[0]),
        took=acquired is not None,lifted=lift is not None,
        tool_clear=bool(hi[46:52].max()<.001 and hi[63]<.001),
        joint_limits=bool(all(rate[q]for q in ('speed','effort','travel'))),
        stroke=bool(hi[1]<.00346 and lo[1]>-.00032),
        loads=bool(hi[24:26].max()<9. and hi[36:38].max()<28. and hi[79]<42. and hi[55]<17. and hi[35]<1.0),
        numerical=bool(hi[59]<x.m.opt.iterations and hi[52]<.000025 and hi[40:42].max()<1.25e-6 and not stop(r)))
    out={}
    ev=dict(stock=start,grasp=acquired,lift=lift,leader=major,dual=entry,shared=together,release=release,seated=resting)
    witness=dict(outcome_rule='final_attempt_v1',events_s={k:clk(v)for k,v in ev.items()},weight_N=wt,
        grip_lapse_to_transfer_ms=gaps(acquired,together),grip_lapse_to_primary_ms=gaps(acquired,major),
        phase1_held_ms=width(g)*dt*1.e3,sharing_ms=width(shared)*dt*1.e3,
        total_mount_force_N=float(load[late].mean()),support_N=r[late,32:35].mean(0).tolist(),
        support_max_height_um=float(error[late].max()*1.e3),arm_speed_ratio=rate['speed_ratio'],arm_effort_ratio=rate['effort_ratio'],
        min_straight=axial,final_error_um=(p[-1]*1.e3).tolist(),bottom_depth_mm=[float(d0[-1]),float(d1[-1])],
        bottom_offset_um=[float(e0[-1]*1000.),float(e1[-1]*1000.)],end_yaw_deg=float(np.degrees(r[-1,23])),
        end_tilt_deg=float(np.degrees(np.arccos(np.clip(r[-1,20],-1.,1.)))),
        depth_um=float(hi[52]*1.e6),pin_depth_um=(hi[40:42]*1.e6).tolist(),peak_normal_N=float(hi[55]),
        peak_jaw_N=float(hi[24:26].max()),max_load_N=float(hi[79]),max_pin_N=hi[36:38].tolist(),
        contacts=int(hi[58]),solver=int(hi[59]),gauge=report,geometry=spec_limits(c))
    for mode in MODES:
        rules=checks.copy()
        diagnostics = dict(held_out=bool(no_drop(lift)), pickup_overlap=supported_pick is not None)
        if mode=='lift':
            rules.update(held=raised)
            diagnostics['continuous_hold'] = bool(no_drop(n))
        else:
            rules.update(primary=major is not None)
            diagnostics['carried'] = bool(no_drop(major))
            if mode=='first':
                rules.update(waiting=ends)
                diagnostics['continuous_hold'] = bool(no_drop(n))
            else:
                diagnostics.update(handover=hand, supported_to_open=continuity)
                rules.update(both_locators=bool(known and entry is not None),
                    let_go=release is not None,settled=free_hold,
                    three_rests=bool(n>=h and balanced[late].all()),datum=bool(n>=h and near[late].all()),
                    in_tolerance=bool(n>=h and fit[late].all()))
                if mode=='inspect':rules.update(probed)
        out[mode]=dict(mode=mode,**witness,checks=rules,diagnostics=diagnostics,passed=all(rules.values()),failed=[k for k,v in rules.items()if not v])
    return out
def judge(x,r,rate,mode):return evaluate(x,r,rate)[mode]
