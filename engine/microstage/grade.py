"""Physical outcomes for dry glass plates. No policy, script phase, intended outcome or ideal joint trajectory enters the grader."""
from .meter import *
MODES=('extract','seat','guided','cycle')
def first(mask,after=-1):
    if after is None or after+1>=len(mask):return None
    m=mask[after+1:];i=int(m.argmax())
    return after+1+i if m[i]else None
def span(mask,n,after=-1):
    if after is None or after+1>=len(mask):return None
    u=mask[after+1:]
    arr=np.flatnonzero(np.diff(np.r_[False,u,False].astype(np.int8))).reshape(-1,2)
    ok=arr[arr[:,1]-arr[:,0]>=n]
    return int(ok[0,0]+after+1)if len(ok)else None
def evaluate(x,r,rate,requested=None):
    c=x.c;dt=c.dt;N=len(r);m=x.m
    sn=c.serials[c.target_slot]if requested is None else requested;j=list(c.serials).index(sn)
    if not(N and r.ndim==2 and r.shape[1]==160 and np.isfinite(r).all()):raise ValueError('observation tape')
    assert rate['ticks']==N and np.allclose(r[:,0],np.arange(N)*dt,rtol=0.,atol=1.e-7)
    ticks=lambda t:round(t/dt);h=ticks(.15);late=slice(-h,None)
    clock=lambda i:None if i is None else round(dt*i,8)
    a=pane(r,j);hi=r.max(0);lo=r.min(0);u=pane(hi,j)
    xyz=a[:,:3]*1000.;w=xyz-c.target;box=xyz-c.rack(j)-[0.,0.,.5*c.thick]
    yaw=np.abs(np.arctan2(a[:,4],a[:,3]))*180./math.pi
    tilt=np.arccos(np.clip(a[:,8],-1.,1.))*180./math.pi
    touch=(a[:,11:13].min(1)>.018)
    loose=(a[:,11:13].max(1)<.00002)
    feed=(a[:,13]>.016)&(abs(box[:,0])<.83)&(abs(box[:,1])<.25)&(abs(box[:,2])<.113)
    start=span(feed&loose,ticks(.023))
    pickup=first(feed&touch&(yaw<1.),start)
    # Project the negative end and both side faces of the glass, including roll and yaw, against the actual slot lip.
    left_edge=box[:,0]-.5*(np.abs(a[:,3])*c.length+np.abs(a[:,7]*a[:,5]-a[:,8]*a[:,4])*c.width+np.abs(a[:,6])*c.thick)
    inside=left_edge<-38.+c.overlap
    flat_out=(abs(box[:,2])<=c.upper+.41)&(abs(box[:,1])<.69)&(yaw<1.)
    out=first(touch&(~inside)&flat_out,pickup)
    lift=touch&(box[:,2]>10.)&(a[:,13]<.000001)&(tilt<1.)&(yaw<4.)
    up=span(lift,ticks(.055),out)
    secure=up is not None and span((~touch)[:up],ticks(.001),pickup)is None
    atstage=(abs(w[:,0])<6.)&(abs(w[:,1])<5.)
    xfer=first(lift&atstage,up)
    carried=xfer is not None and span((~touch)[:xfer],ticks(.001),pickup)is None
    # Calculate the roller-to-glass gap from the physical finger angle. The handle must be in contact.
    free_edge=c.pivot[1]+c.slide_rad*np.sin(r[:,1])-c.nose-c.width*.5
    clear=(free_edge>3.1)&(r[:,11]>.009)
    opened=span(clear,ticks(.025))
    low=(w[:,2]<2.35)&(w[:,2]>-.17)&(tilt<1.15)&(yaw<3.)
    arrival=first(touch&atstage&low,xfer)
    guided_arrival = None if xfer is None or opened is None else max(xfer, opened)
    entrance = first(touch & atstage & low & clear & (w[:,1] > 1.01), guided_arrival)
    slide = first(touch & clear & low & atstage & (w[:,1] < .77) & (abs(w[:,0]) < .42), entrance)
    bare=first(loose&low&atstage,arrival)
    reacted_mask = (a[:,18] > .022) & (a[:,15:17].min(1) > .004) & atstage & low
    reacted=first(reacted_mask,bare)
    # The free stage must support the glass on both rails while the grippers stand clear.
    mass=c.mass*9.81
    settled=(a[:,9]<.00054)&(a[:,10]<.015)
    support=(a[:,14]>mass*.65)&(a[:,14]<mass*1.43)&((a[:,26:30]>.0015).sum(1)>=3)
    held=(a[:,18]>.03)&(a[:,18]<.315)&(a[:,15:17].min(1)>.006)&(r[:,11]<.00002)&(abs(r[:,2])<.025)
    aligned=(abs(w[:,0])<.15)&(abs(w[:,1])<.125)&(abs(w[:,2])<.027)&(yaw<.18)&(tilt<.16)
    safe=loose&(r[:,3+2]>xyz[:,2]*.001+.012)&(r[:,8]>.018)
    installed=settled&held&support&aligned&safe
    seated = span(installed, h, None if bare is None else bare-1)
    if seated is not None:
        # Anchor the release to the successful installation. Earlier
        # openings of the fingers can precede a correction or a new try.
        grips = np.flatnonzero(~loose[:seated])
        start_free = int(grips[-1])+1 if len(grips) else 0
        bare = first(loose & low & atstage, max(arrival, start_free-1))
        reacted = first(reacted_mask, bare-1)
    reop=span(clear,ticks(.031),None if seated is None else seated+h-1)
    regain=first(clear&touch&atstage&low,reop)
    raise2=first(lift&atstage,regain)
    # Remove past the retaining lips horizontally and unload onto the correct pair of rails.
    entering=first(touch&(~inside)&flat_out&(box[:,0]<13.),raise2)
    keyed=first(touch&inside&flat_out,entering)
    docked=(abs(box[:,0])<.33)&(abs(box[:,1])<.152)&(abs(box[:,2])<.031)&(tilt<.19)&(yaw<.25)
    back=docked&feed&loose&settled&safe&(r[:,11]<1.e-6)&(abs(r[:,1])<.011)&(a[:,18]<1.e-6)
    clear_again=span(back,h,keyed)
    moved=[];other=0.;untouched=True
    for i in range(3+int(c.twin>=0)):
        if i==j:continue
        p=pane(r,i);t=p[min(len(r)-1,ticks(.045))]
        delta=np.linalg.norm(p[:,:3]-t[:3],axis=1)*1000.
        larger=np.sqrt(np.sum((p[:,3:6]-t[3:6])**2,axis=1))*c.length*.5
        moved.append(float((delta+larger).max()));other=max(other,p[:,11:13].max())
        if p[:,11:13].max()>.0001 or (delta+larger).max()>.116:untouched=False
    ev=dict(initial=start,grip=pickup,lip_exit=out,raised=up,transport=xfer,open=opened,present=arrival,guide=entrance,
            slid=slide,release=bare,react=reacted,retained=seated,reopen=reop,regrip=regain,lift_again=raise2,
            outside=entering,keyed=keyed,back=clear_again)
    touches=dict(only_target=untouched and u[20]<.001,protected_area=u[21]<.0001,
       edge_only=hi[31]<.0001,tool_clear=hi[12:16].max()<.001 and u[19]<.001,off_base=u[23]<.001,
       travel_limit=hi[1]<.285 and lo[1]>-.006 and u[22]<.012,
       loading=hi[19]<2.6 and hi[24:26].max()<3.25 and hi[11]<2.10 and u[18]<.6 and u[13]<3.65 and u[15:17].max()<1.20,
       joint_limits=all(rate[n]for n in ('speed','effort','travel')),
       numerical=hi[22]<m.opt.iterations and hi[16]<.000045 and r[late,16].max()<.000008 and not stop(r))
    base=dict(feed=start is not None and start*dt<.06,label_at_pick=pickup is not None and yaw[pickup]<1.,
        extracted=out is not None,lifted=up is not None,**touches)
    location=seated if seated is not None else max(0,N-h)
    obs=slice(location,min(N,location+h))
    sample=dict(valid=seated is not None,start_s=clock(location),dx_mm=w[obs,0].mean(),dy_mm=w[obs,1].mean(),
        dz_mm=w[obs,2].mean(),max_yaw_deg=yaw[obs].max(),max_tilt_deg=tilt[obs].max(),roller_N=a[obs,18].mean(),
        datum_N=a[obs,15:17].mean(0).tolist(),lands_N=a[obs,26:30].mean(0).tolist(),vertical_N=a[obs,14].mean(),
        max_dx_um=abs(w[obs,0]).max()*1000.,peak_motion_um=np.ptp(xyz[obs],axis=0).max()*1000.)
    rec=dict(serial=sn,slot=j,neighbour_max_mm=moved,neighbour_contact_N=other,events_s={n:clock(t)for n,t in ev.items()},stage=sample,
        end_relative_mm=w[-1].tolist(),end_rack_mm=box[-1].tolist(),end_yaw_deg=yaw[-1],end_tilt_deg=tilt[-1],peak_tilt_deg=tilt.max(),
        peak_grip_N=hi[24:26].max(),max_overlap_um=hi[16]*1.e6,final_overlap_um=r[late,16].max()*1.e6,peak_contact_N=hi[19],
        peak_roller_N=u[18],peak_datum_N=u[15:17].max(),peak_tab_N=hi[11],peak_support_N=u[14],peak_to_base_N=u[23],peak_hood_N=u[22],
        peak_xface_N=u[21],unintended_N=hi[12:16].max(),index_edge_N=u[30],ledge_N=hi[30],face_N=hi[31],largest_angle_deg=np.degrees(hi[1]),
        worst_speed=rate['speed_ratio'],worst_effort=rate['effort_ratio'],max_slot_push_N=u[13],minimum_x_mm=box[:,0].min())
    out={}
    for mode in MODES:
        tests=base.copy()
        diagnostics = dict(held_together=bool(secure))
        if mode=='extract':
            tests.update(still_holding=lift[-min(N,ticks(.095)):].all()and N>=ticks(.095),
                         clear_of_source=abs(box[-1,0])<20. and abs(box[-1,1])<10.)
        else:
            diagnostics['transfer'] = bool(carried)
            tests.update(arrival=arrival is not None,let_go=bare is not None,
                spring_and_rail=reacted is not None,aligned=(aligned&held&settled).any(),
                supported=(support&loose&atstage&settled).any(),held_free=seated is not None)
            if mode!='cycle':tests.update(end_installed=installed[late].all()and N>=h)
            if mode in ('guided','cycle'):
                tests.update(lever_first=entrance is not None and opened<entrance,guide_entry=entrance is not None,
                    guided=slide is not None,sequence=slide is not None and bare is not None and reacted is not None and slide<bare<=reacted)
            if mode=='cycle':
                tests.update(open_again=reop is not None,pick_again=regain is not None,remove=raise2 is not None,aligned_return=entering is not None,
                    under_lips=keyed is not None,returned=clear_again is not None and back[late].all()and N>=h)
        tests={n:bool(v)for n,v in tests.items()}
        out[mode]=dict(**rec,mode=mode,checks=tests,diagnostics=diagnostics,outcome_rule='final_attempt_v1',
                       failed=[n for n,v in tests.items()if not v],passed=all(tests.values()))
    return out
def judge(x,r,rate,mode):return evaluate(x,r,rate)[mode]
