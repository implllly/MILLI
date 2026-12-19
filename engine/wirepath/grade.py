"""Scoring from physical observations only. Unknown trajectory, phase, layout seed, expected label, action or policy.
All acceptance thresholds are declared engineering assumptions for a simulated benchmark.
"""
from .meter import *
MODES=('retain','ordered','proof')
def first(a,j=-1):
    if j is None or j+1>=len(a):return None
    b=a[j+1:];i=int(b.argmax())
    return j+1+i if b[i]else None
def dwell(a,length,j=-1):
    if j is None or j+1>=len(a):return None
    edges=np.flatnonzero(np.diff(np.r_[False,a[j+1:],False].astype(np.int8))).reshape(-1,2)
    intervals=edges[edges[:,1]-edges[:,0]>=length]
    return int(intervals[0,0])+1+j if len(intervals)else None
def passage(m,c,r,j):
    """Sphere-on-cylinder nib support planes, using independently integrated hinge angles."""
    s=r[:,36+12*j:48+12*j];a=r[:,24+2*j:26+2*j];u=c.gates[j]
    height=u[2]+c.rise-3.10;offset=3.31-c.throat*.5-c.lip
    radius=3.31-offset*np.cos(a)+height*np.sin(a)
    clear=radius.sum(1)-2.*c.lip
    cy=u[1]+.5*(radius[:,0]-radius[:,1]);zy=3.10+height*np.cos(a)+offset*np.sin(a)
    mid=zy.mean(1);y=s[:,1]*1000.;z=s[:,2]*1000.
    directed=(s[:,6]==1.)&(s[:,3]>.5)
    # A damaged part has no real protruding lips. One cannot infer retention from the hinge angle alone.
    intact=all(mj.mj_name2id(m,mj.mjtObj.mjOBJ_GEOM,'ear'+str(j)+str(i)+'nib')>=0 for i in (0,1))
    below=directed&(abs(y-u[1])<.853)&(z>=u[2]-.141)&(z<u[2]+.91)&(z<np.min(zy,axis=1)-.54)
    caught=below&(clear<c.diameter-.083)&(abs(y-cy)<.712)&intact
    near=directed&(np.abs(y-cy)<1.03)&(np.abs(z-mid)<.77)
    opened=near&(clear>=c.diameter-.058)&(a.min(1)>math.radians(.19))&(s[:,7:9].min(1)>.0001)&intact
    # A cable withdrawn above the lip must cross again. Only the last
    # approach can establish the order of the clips that remain occupied.
    approaches = np.flatnonzero(directed & (z > mid + .8) & (abs(y-cy) < 2.8))
    over = int(approaches[-1]) if len(approaches) else None
    split=first(opened,over)
    through=first(near&(z<=mid)&(clear>=c.diameter-.058),split-1 if split is not None else None)
    lock=dwell(caught,round(.012/c.dt),through)
    return s,below,caught,clear,zy,over,split,through,lock
def judge(x,r,rate,mode):
    if mode not in MODES or r.ndim!=2 or r.shape[1]!=128 or not len(r)or not np.isfinite(r).all():raise ValueError('wire history')
    c=x.c;dt=c.dt;m=x.m;N=len(r)
    assert rate['ticks']==N and np.allclose(r[:,0],np.arange(N)*dt,rtol=0.,atol=1.e-7)
    h=round(.15/dt);hi=r.max(0);lo=r.min(0);t=r[-h:];high=t.max(0);low=t.min(0)
    clock=lambda u:None if u is None else round(u*dt,8)
    xyz=r[:,7:10]*1.e3;z=xyz[:,2];lift=z-c.origin[2]
    raised=lift>7.;touch=(r[:,89:91].min(1)>.011)
    begin=(r[:,93]>.002)&(r[:,94]>.01)&(np.linalg.norm(xyz-c.boot,axis=1)<.71)
    start=first(begin)
    grip=first(touch&(np.linalg.norm(xyz-c.boot,axis=1)<1.62),start)
    taken=first(touch&raised&(r[:,94]<1.e-6),grip)
    bridge=first(touch&raised&(r[:,79]>.001*(c.bridge[2]+.5*c.box[2]+c.r))&
                 (r[:,81]==1.)&(abs(r[:,78])<.008),taken)
    over=first(raised&touch&(abs(xyz[:,1]-c.row)<5.3),taken)
    carried=over is not None and dwell(~touch[:over],round(.0018/dt),taken)is None
    allin=np.ones(N,dtype=bool);sealed=allin.copy()
    details=[];times=[];latches=[];held=[];within=[];spos=[]
    for j in range(3):
        a,inside,latched,gap,tip,loaded,split,through,closed=passage(m,c,r,j)
        allin&=inside;sealed&=latched
        times.append(through);latches.append(closed)
        held.append(bool(latched[-h:].all()));within.append(bool(inside[-h:].all()));spos.append(a[:,0])
        k=24+2*j
        details.append(dict(clip=j+1,approach_s=clock(loaded),opened_s=clock(split),passed_s=clock(through),locked_s=clock(closed),
          maximum_mm=gap.max(),at_crossing_mm=gap[through]if through is not None else None,at_end_mm=gap[-1],end_max_mm=gap[-h:].max(),
          maximum_deg=np.degrees(hi[k:k+2]).tolist(),final_deg=np.degrees(r[-1,k:k+2]).tolist(),
          first_lip_N=hi[43+12*j],second_lip_N=hi[44+12*j],peak_outward_N=hi[46+12*j],peak_retaining_N=-lo[46+12*j],
          end_arc_mm=a[-1,0]*1.e3,end_y_mm=a[-1,1]*1.e3,end_z_mm=a[-1,2]*1.e3,located=within[-1],held=held[-1]))
    arc=np.stack(spos,1)
    order=bool(None not in times and times[0]<times[1]<times[2] and None not in latches)
    aligned=(np.diff(arc,axis=1)>c.spacing*.00085).all(1)
    area=(r[:,76]==1.)&(r[:,81]==1.)&(r[:,73]*1.e3>11.+10.55+c.r-.05)&(r[:,78]*1.e3>c.bridge[1]+c.box[1]*.5+c.r-.05)
    near_end=np.linalg.norm(xyz[:,:2]-c.terminal[:2],axis=1)<5.0
    placed=touch&allin&near_end&(abs(lift)<1.0)
    # A broken latch invalidates that proof attempt. A new one must
    # include a complete placement and pull while all three clips remain shut.
    unsealed = np.flatnonzero(~sealed)
    last_unsealed = int(unsealed[-1]) if len(unsealed) else None
    since = max(over, last_unsealed) if None not in (over, last_unsealed) else over
    rest = dwell(placed, round(.021/dt), since)
    if rest is None and since != over:
        # Retain the earlier placement and proof as evidence. The seal
        # continuity check below still rejects this unrecovered break.
        rest = dwell(placed, round(.021/dt), over)
    right_free=r[:,91:93].max(1)<1.e-6
    challenged=touch&right_free&(lift>=12.)&(r[:,95]<1.e-6)&(xyz[:,0]>c.gates[2,0]+54.)
    challenged=challenged&(r[:,14]<.0025)
    attempt=dwell(challenged,round(.085/dt),rest)
    sample=challenged&allin&(-r[:,70]>.020)
    proof=dwell(sample,round(.085/dt),rest)
    loose=(r[:,89:93].max(1)<1.e-6)
    parked=near_end&(np.abs(lift)<.52)&(r[:,95]>.006)&(r[:,10]>.969)&(r[:,13]>.90)
    returned = parked & loose & allin
    final_ok = bool(over is not None and N-h > over and returned[-h:].all())
    # An earlier release is not the return after a successful proof load.
    after = proof + round(.085/dt) - 1 if proof is not None else over
    stable = dwell(returned, h, after)
    # Require a retained terminal board position, not a particular array of gripper coordinates.
    left_clear=np.linalg.norm(t[:,16:19]-t[:,7:10],axis=1)
    right_clear=t[:,21]-t[:,84]
    right_known=t[:,86]>0.
    wrist=bool(np.min(left_clear)>.014 and np.all(t[~right_known,21]>.019))
    if np.any(right_known):
        dist=np.hypot(t[right_known,20]-t[right_known,83],right_clear[right_known])
        wrist=wrist and bool(dist.min()>.014)
    w=round(.085/dt);probe=None
    if attempt is not None:
        base=proof if proof is not None else attempt
        q=r[base:base+w]
        probe=dict(start_s=clock(base),mean_lift_mm=q[:,9].mean()*1.e3-c.origin[2],min_lift_mm=q[:,9].min()*1.e3-c.origin[2],
                   retention_N=-q[:,70].mean(),min_N=-q[:,70].max(),height_mm=q[:,62].mean()*1.e3)
    meters={'start':start,'grip':grip,'raised':taken,'over_module':bridge,'carried':over,'placed':rest,'last_unsealed':last_unsealed,'tested':attempt,'loaded':proof,'free':stable}
    bnd=hi[3];normal=float(hi[97])
    diagnostics = dict(transfer=bool(carried))
    tests=dict(feed=start is not None and start*dt<.05,grip=grip is not None,lift=taken is not None,
        routed=area[-h:].all(),arc_order=aligned[-h:].all(),all_housed=all(within),locked=all(held),
        retreat=wrist and loose[-h:].all(),terminal=final_ok,
        free_time=N>=h,settled=high[14]<.0012 and high[15]<.04 and high[112]<.00155**2 and np.ptp(t[:,7:10],axis=0).max()<.000083,
        no_snag=hi[98]<.001 and hi[99]<.001 and hi[96]<.001 and hi[127]<.001 and normal<1.,
        tools=hi[100]<.001 and hi[89:91].max()<9. and hi[91:93].max()<2.5,
        forces=hi[107]<5. and hi[95]<4. and hi[24:30].max()<.266 and lo[24:30].min()>-.019,
        motion_radius=bnd<=1./.036,final_radius=high[3]<=1./.018,
        rated=all(rate[n]for n in ('speed','effort','travel')),
        numerical=hi[111]<m.opt.iterations and hi[104]<.00011 and high[104]<.00004 and not stop(r))
    if mode in ('ordered','proof'):
        tests.update(opening=all(z is not None for z in times),passage=order,reclosure=all(z is not None for z in latches))
    if mode=='proof':
        tests.update(placed_before_pull=rest is not None,lift_challenge=attempt is not None,loaded_clip=proof is not None,
                     return_after_test=proof is not None and stable is not None and proof+w<=stable and sealed[rest:].all())
    tests={k:bool(t)for k,t in tests.items()};failed=[k for k,v in tests.items()if not v]
    return dict(mode=mode,checks=tests,diagnostics=diagnostics,outcome_rule='final_attempt_v1',
        passed=not failed,failed=failed,events_s={k:clock(v)for k,v in meters.items()},
        order=order,clips=details,probe=probe,
        min_radius_mm=1000./max(1.e-9,hi[3]),min_end_radius_mm=1000./max(1.e-9,high[3]),
        min_radius_time_s=clock(r[:,3].argmax()),joint_at_min_radius=int(r[r[:,3].argmax(),6]),
        peak_twist_rad_m=hi[4],peak_bend_mJ=hi[1]*1.e3,peak_contact_N=hi[107],peak_jaw_N=hi[89:91].max(),peak_hook_N=hi[91:93].max(),
        guide_peak_N=normal,case_peak_N=hi[127],inadvertent_N=hi[100],max_overlap_um=hi[104]*1.e6,final_overlap_um=high[104]*1.e6,
        max_line_speed_m_s=math.sqrt(hi[112]),final_line_speed_mm_s=math.sqrt(high[112])*1.e3,
        boot_end_mm=xyz[-1].tolist(),park_error_mm=np.linalg.norm(xyz[-1,:2]-c.terminal[:2]),resting_force_N=t[:,95].mean(),
        ac_speed=rate['speed_ratio'],ac_effort=rate['effort_ratio'],final_y_at_guide_mm=r[-1,73]*1.e3)
