"""Physical M3 pass/fail tests. Accept no controller names, stage labels, fixed times or reference states."""
import numpy as np
MODES=('half','drive','undo','store','cycle')
WEIGHT=.00145*9.81
TOOL=.00215232*9.81
def intervals(mask):
    return np.flatnonzero(np.diff(np.r_[False,mask,False].astype(np.int8))).reshape(-1,2)
def first(mask,n,after=0):
    if after is None:return None
    for a,b in intervals(mask[after:]):
        if b-a>=n:return int(after+a)
    return None
def width(mask):
    x=intervals(mask)
    return int((x[:,1]-x[:,0]).max(initial=0))
def safety(r,rate,limit):
    lo,hi=np.min(r,0),np.max(r,0)
    assert abs(hi[62]-rate['speed_ratio'])<1.e-10 and abs(hi[63]-rate['effort_ratio'])<1.e-10
    return dict(no_incident=hi[19]==0,solver=hi[18]<limit,jaw_penetration=max(*hi[37:40],hi[45],hi[46])<100.,
           socket=max(hi[40:42])<=20.,thread=hi[42]<=20.,guide=hi[43]<=14.,
           head=hi[44]<=50.,feeder=hi[47]<=50.,speed=hi[62]<=1.,effort=hi[63]<=1.+1.e-9,
           travel=rate['travel_excess']<1.e-8)
def air_test(r,h,after=0):
    # Keep the historical grip windows for diagnostics only.
    grip=r[:,23:25].min(1)>.05
    supported=(r[:,25]>.004)&(r[:,27]<.8)&(np.abs(r[:,28]-12.)<.25)
    source=first(supported&(~grip),h(60),after)
    clamped=first(grip&(r[:,27]<.8),h(38),source)
    raised=first((r[:,1]<-5.)&grip&(r[:,25]<1.e-5),h(180),clamped)
    # A successful lift and subsequent entry may span multiple grasps.
    pickup=first(grip&(r[:,1]<-5.)&(r[:,25]<1.e-5),1,first(grip&(r[:,27]<.8),1,source))
    arrived=first((r[:,1]<-.6)&(r[:,26]<5.5)&grip,h(40),raised)
    edge=first((r[:,1]>-.35)&(r[:,26]<.35)&grip,h(5),arrived)
    before=first((r[:,1]>4.9)&(r[:,55]<.22)&grip,h(38),edge)
    entered=first((r[:,15]+r[:,16]>0)&(r[:,26]<.35),1,pickup)
    lapse=None if raised is None or edge is None else width(~grip[raised:edge])
    contact_lapse=None if edge is None or before is None else width(~grip[edge:before])
    eligible=bool(raised is not None and before is not None and lapse is not None and lapse<h(1))
    checks=dict(pocket=source is not None,pickup=pickup is not None,cap_clamp=clamped is not None,airlift=raised is not None,
         arrived=arrived is not None,engaged=entered is not None,held_across=eligible,
         controlled_entry=before is not None and contact_lapse<h(10))
    timeline=dict(source=source,pickup=pickup,engaged=entered,gripped=clamped,raised=raised,arrival=arrived,entrance=edge,held_in_hole=before)
    return checks,timeline,dict(max_air_gap_ticks=lapse,max_guide_gap_ticks=contact_lapse)
def resting_half(r):
    return ((r[:,1]>=5.97)&(r[:,1]<=6.50)&(r[:,7]<1.5)&(r[:,55]<.095)&(r[:,33]>.001)&
             (r[:,23:25].max(1)<1.e-6)&(r[:,61]>.012)&(r[:,48]>.5*WEIGHT)&(r[:,48]<1.5*WEIGHT)&
             (r[:,13:15].max(1)==0)&(np.abs(r[:,56])<.00012))
def endblock(r,h,kind):
    z=r[-h(200):];full=len(z)==h(200)
    mid=kind=='half'
    a=dict(depth_mm=z[-1,1],tilt_deg=z[:,7].max(),end_range_um=np.ptp(z[:,1])*1000.,
        tip_offset_mm=z[:,55].max(),load_average_N=z[:,48].mean(),unloaded_ticks=int((z[:,17]<=1.e-5).sum()),
        min_seat_N=z[:,17].min(),key_clearance_mm=-z[:,3].max(),opening=z[:,61].min())
    if mid:
        return dict(maintained=full and resting_half(z).all(),part_still=a['end_range_um']<10.,
                    tool_in_rack=(z[:,50]>.005).all(),no_full_insertion=not ((r[:,55]<.25)&(r[:,1]>=6.55)).any()),a
    depth,slack=(12.,.05)if kind=='drive'else (6.,.15)
    contact=(z[:,17]>1.e-5) if kind=='drive' else ((z[:,33]>.001)&(z[:,48]>.5*WEIGHT)&(z[:,48]<1.5*WEIGHT))
    return dict(depth=full and ((depth-slack<=z[:,1])&(z[:,1]<=depth+slack)).all(),tilt=(z[:,7]<1.5).all(),
        drift=a['end_range_um']<10.,bearing=contact.all(),key_removed=(z[:,3]<=-2.).all()and(z[:,13:15]==0).all()),a
def rotary(r,h,kind,origin):
    forward=kind=='drive'
    s=r[:,2]-r[0,2]
    turns=s if forward else -s
    band=(turns>1.)&(turns<11.5)
    slope=float(np.polyfit(s[band],r[band,1],1)[0])if band.sum()>h(100)and np.ptp(s[band])>1. else None
    dt=np.diff(turns,prepend=turns[0])
    jaws=r[:,10:12].min(1)>.05
    socket=(r[:,51]>.0001)&(r[:,3]>.15)&(r[:,4]<150.)
    used=jaws&socket
    key_in=first((r[:,3]>.45)&(r[:,4]<180.),h(20))
    # Key-to-socket load proves driving. The robot can release the key to reindex it.
    gain=np.maximum(0.,dt)
    total=float(gain.sum());held=float(gain[jaws].sum()/max(total,1.e-9))
    side=float(gain[used].sum()/max(total,1.e-9))
    active=int(np.histogram(turns[used],bins=np.arange(0.,12.0001,.25))[0].astype(bool).sum())
    loaded=float(gain[socket].sum()/max(total,1.e-9))
    coverage=int(np.histogram(turns[socket],bins=np.arange(0.,12.0001,.25))[0].astype(bool).sum())
    resets=int(sum(b-a>=h(50)for a,b in intervals((r[:,10:12].max(1)<1.e-6)&(turns>.1)&(turns<11.9))))
    checks=dict(angle=11.6<=turns[-1]<=12.4,pitch=slope is not None and abs(slope-.50)<=.003,
        tool_engaged=key_in is not None,tool_drive=loaded>.80 and coverage>=45,grasp_motion=held>.90,driven=side>.80 and active>=45,
        starts_near_target=abs(r[0,1]-(6. if forward else 12.))<(.55 if forward else .10) and r[0,55]<.18)
    if forward:
        mounted=first((r[:,50]>.005)&(r[:,10:12].max(1)<1.e-5),h(40))
        taken=first((r[:,50]<1.e-5)&(r[:,32]>4.)&jaws,1,mounted)
        checks.update(tool_lift=taken is not None and key_in is not None and taken<key_in)
    detail=dict(turns=float(turns[-1]),pitch_mm=slope,first_engagement=None if key_in is None else int(origin+key_in),
           tool_motion=loaded,tool_quarters=coverage,gripped_motion=held,loaded_motion=side,quarter_turns_with_contact=active,reliefs=resets)
    a,b=endblock(r,h,kind)
    return {**checks,**a},{**detail,**b}
def storage(r,h):
    z=r[-h(200):]
    hands=r[:,23:25].min(1)>.05
    idle=(r[:,22]>.005)&(r[:,50]>.005)&(r[:,10:12].max(1)<1.e-6)
    free=first(idle,h(120))
    picked=first(hands&(r[:,26]<.9),1,free)
    lifted=first((r[:,1]<-5.)&hands,1,picked)
    arrival=first((r[:,27]<.75)&(r[:,1]<-4.)&hands,1,lifted)
    lowered=first((r[:,27]<.8)&(r[:,28]>10.)&hands,1,arrival)
    secure=first((r[:,25]>.005)&(r[:,27]<.8)&(~hands),h(150),lowered)
    stow=(z[:,50]>.005)&(z[:,22]>.005)&(z[:,10:12].max(1)<1.e-6)
    transit=lowered is not None and picked is not None and width(~hands[picked:lowered])<h(1)
    detail=dict(end_feed_error_mm=float(z[:,27].max()),end_feed_depth_mm=float(z[-1,28]),
         key_drift_um=float(np.ptp(z[:,30:33],axis=0).max()*1000.),bolt_drift_um=float(np.ptp(z[:,27:30],axis=0).max()*1000.),
         end_feed_support_N=float(z[:,25].min()),end_rack_load_N=float(z[:,50].min()),
         key_released=free,cap_acquired=picked,clear=lifted,above_supply=arrival,load_transferred=secure)
    checks=dict(start_on_fixture=r[0,26]<.8 and abs(r[0,1]-6.)<.35,
      held_key_at_start=(r[:h(20),10:12].min()>.05),stored_key=free is not None and stow.all(),
      pocket_clearance=lifted is not None and arrival is not None,carry=transit,transfer=secure is not None,
      location=detail['end_feed_error_mm']<.8,depth=((11.95<=z[:,28])&(z[:,28]<=12.05)).all(),
      upright=(z[:,7]<2.).all(),steady_key=detail['key_drift_um']<15.,steady_bolt=detail['bolt_drift_um']<15.,
      loaded=detail['end_feed_support_N']>.005,free=z[:,23:25].max()<1.e-6 and len(z)==h(200))
    return checks,detail
def decision(r,dt,mode,rate,lim=35,from_stock=False):
    # The trace contains mechanical force, contact and state evidence only. Labels are not inputs.
    assert r.ndim==2 and r.shape[1]==64 and len(r)>0 and len(r)==rate['ticks'] and mode in MODES
    assert np.isfinite(r).all()and np.max(abs(r[:,0]-np.arange(len(r))*dt))<2.e-7
    h=lambda ms:max(1,round(ms*.001/dt))
    v=safety(r,rate,lim);p=dict(dt=dt,ticks=len(r),peak_speed=float(max(r[:,62])),peak_effort=float(max(r[:,63])),
            peak_overlap_um=np.max(r[:,36:48],axis=0).tolist(),peak_solver=int(max(r[:,18])))
    def add(name,chk,detail):
        p[name]=detail
        for k,x in chk.items():v[name+'.'+k]=bool(x)
    offset=0
    if mode=='half' or from_stock or mode=='cycle':
        a,clock,more=air_test(r,h)
        free=first(resting_half(r),h(200),clock['engaged'])
        a['unsupported_by_gripper']=free is not None
        add('transport',a,dict(**clock,**more,stable=free))
        if mode=='half':add('half',*endblock(r,h,'half'))
        elif free is not None:offset=free
    if mode in ('drive','undo'):
        add(mode,*rotary(r[offset:],h,mode,offset))
    if mode=='store':add(mode,*storage(r,h))
    if mode=='cycle':
        hold=h(200)
        valid=((np.abs(r[:,1]-12.)<.05)&(r[:,17]>1.e-5)&(r[:,3]<=-2.)&(r[:,13:15].max(1)==0)&
          (r[:,2]-r[offset,2]>11.6))
        at=first(valid,hold,offset)
        v['fully_driven']=at is not None
        v['back_at_thread_start']=False
        if at is not None:
            add('drive',*rotary(r[offset:at+hold],h,'drive',offset))
            back=first((r[:,1]>=5.85)&(r[:,1]<=6.15)&(r[:,3]<=-2.)&(r[:,13:15].max(1)==0)&(r[:,33]>.001)&
                ((r[at,2]-r[:,2])>11.6),hold,at+hold)
            v['back_at_thread_start']=back is not None
            if back is not None:
                add('undo',*rotary(r[at+hold:back+hold],h,'undo',at+hold))
                if len(r)>back+hold:add('store',*storage(r[back+hold:],h))
                else:v['store']=False
            p['cut_ticks']=[offset,at+hold,None if back is None else back+hold]
    v={k:bool(x)for k,x in v.items()}
    diagnostic_keys=('transport.cap_clamp','transport.airlift','transport.arrived',
                     'transport.held_across','transport.controlled_entry',
                     'drive.grasp_motion','undo.grasp_motion','drive.driven','undo.driven',
                     'store.carry','store.held_key_at_start')
    diagnostics={k:v.pop(k) for k in diagnostic_keys if k in v}
    failed=[k for k,f in v.items()if not f]
    return dict(mode=mode,passed=not failed,failed=failed,checks=v,diagnostics=diagnostics,detail=p)
