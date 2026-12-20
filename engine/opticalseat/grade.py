"""Grade physical contact histories. No command, intended path, phase, kinematic targets or reference trajectory input.
All thresholds below are engineering choices for this synthetic cell. They are not manufacturer tolerances.
"""
import math
import numpy as np
from .runflex import stop_flex

def first(z,j=-1):
    if j is None or j<-1 or j+1>=len(z):return None
    i=z[j+1:].argmax()
    return int(i+j+1) if z[i+j+1]else None
def dwell(z,length,j=-1):
    if j is None:return None
    edges=np.flatnonzero(np.diff(np.r_[False,z[j+1:],False].astype(np.int8))).reshape(-1,2)
    for a,b in edges:
        if b-a>=length:return int(a+j+1)
def slip(p,a,b,dt):
    if a is None or b is None or a>=b:return None
    edges=np.flatnonzero(np.diff(np.r_[False,~p[a:b],False].astype(np.int8))).reshape(-1,2)
    return float(np.max(edges[:,1]-edges[:,0],initial=0)*dt*1.e3)
def planar(p,a=(0.,0.)):return np.hypot(p[:,0]-a[0],p[:,1]-a[1])
def azimuth(a):return np.degrees(np.unwrap(a))
def span(x):
    """Maximum unsigned bin gap subtracted from the full circle. Count midpoints of loaded 15 degree bins."""
    pts=np.flatnonzero(int(x)&(1<<np.arange(24)))
    if len(pts)==0:return 0.
    return float(360.-15.*np.diff(np.r_[pts,pts[0]+24]).max())
def helical(c,r,start):
    """Residual of the physical right-hand thread corridor, zero on the lower flank.
    Infer the turn index from the first load, before unwrapped motion can progress.
    Rotation before engagement is not counted. Never take modulo again after the first observation.
    """
    active=r[:,63]>1.e-5
    if start is None or not active[start]:return None
    theta=azimuth(r[start:,17]);a=r[start:,12]*1.e3-c.contact_z-theta*c.pitch/360.
    index=round((a[0]-c.seal)/c.pitch)
    margin=a-index*c.pitch
    dtheta=np.diff(theta)
    drive=(r[start:-1,56]>.0005)&(r[start:-1,58]>.0005)
    torque=r[start:-1,60]
    travel=(r[start,12]-r[-1,12])*1000.
    return dict(min_gap_mm=margin.min(),max_gap_mm=margin.max(),band_mm=2*c.seal,
       start_mm=r[start,12]*1.e3,end_mm=r[-1,12]*1.e3,advance_mm=travel,
       turn_deg=theta[0]-theta[-1],largest_step_deg=np.abs(dtheta).max(initial=0.),
       powered_clockwise_deg=-np.minimum(0.,dtheta[drive]).sum(),
       drive_work_mJ=(np.deg2rad(dtheta[drive])*torque[drive]).sum()*1000.,
       load_time_s=float(active[start:].sum()*c.dt),final_gap_mm=margin[-1])


def engagement(r, rest, near, dt):
    """Select a fresh flank contact after seating, never a suffix of an early turn."""
    if rest is None or near is None:
        return None
    earliest = max(rest + round(.04 / dt), near + 1)
    contact = r[:, 63] > 1.e-5
    return first(contact & ~np.r_[False, contact[:-1]], earliest - 1)


def judge(a,r,rate,mode):
    if mode not in ('seat','assemble')or r.ndim!=2 or r.shape[1]!=112 or not len(r) or not np.isfinite(r).all():
        raise ValueError('optical record')
    c=a.c;m=a.m;dt=c.dt;n=len(r)
    assert rate['ticks']==n
    assert np.allclose(r[:,0],np.arange(n)*dt,atol=1.e-7,rtol=0.)
    grav=-m.opt.gravity[2]
    W=float(m.body('lens').mass[0]*grav)
    R=float((m.body('collar').mass[0]+sum(m.body('pin'+str(i)).mass[0]for i in range(6)))*grav)
    h=round(.15/dt);t=r[-h:];hi=r.max(0);lo=r.min(0);low=t.min(0);high=t.max(0)
    P=r[:,4:7]*1.e3;Q=r[:,10:13]*1.e3
    e=planar(P);o=planar(Q);L=planar(P,c.stage);H=planar(Q,c.parked)
    initial=(L<1.2)&(r[:,44]>.1*W)
    held=(r[:,40]>.08*W)&(r[:,42]>.08*W)
    empty=(r[:,40]<1.e-6)&(r[:,42]<1.e-6)&(r[:,44]<1.e-6)
    seated=(e<=.050)&(np.abs(P[:,2])<.012)&(r[:,9]>math.cos(math.radians(.08)))&(r[:,46:49].min(1)>.06*W)
    support=first(initial)
    grip=first(initial&held,support)
    lift=first(held&(P[:,2]>c.stage[2]+3.)&(L<10.)&(r[:,44]<1.e-6),grip)
    over=first(held&(P[:,2]>c.high+.1)&(e<6.),lift)
    alone=seated&empty&(r[:,50]<1.e-6)&(r[:,27]<.0005)
    rest=dwell(alone,round(.04/dt),over)
    drop=slip(held,lift,over,dt)
    tool_low=[np.linalg.norm(t[:,j:j+3],axis=1).min()*1000. for j in (18,21)]
    released=empty&(r[:,56]<1.e-6)&(r[:,58]<1.e-6)
    tail_motion=max(np.ptp(P[-h:],axis=0))
    forces=t[:,82].mean()
    diagnostics = dict(carry=bool(over is not None and drop is not None and drop < .81))
    tests=dict(start=support is not None and support<round(.05/dt),
        lift=grip is not None and lift is not None,
        seated_without_drive=rest is not None,final_seat=seated[-h:].all(),face_up=lo[9]>.80,
        clear_zone=lo[74:79].min()*1.e3>=c.clear,edge_loading=hi[108]<1.e-6 and hi[83]<3.,
        glass_balance=abs(forces-W)<.04*W,glass_quiet=tail_motion<.004 and high[27]<.0005 and high[28]<.024,
        free=np.all(released[-h:])and min(tool_low)>40. and high[73]<1.e-6,settled=h<=n,
        rated=all(rate[k] for k in ('speed','travel','effort')),
        impact=hi[73]<.02 and hi[81]<9. and max(hi[[40,42,56,58]])<5.,
        penetration=hi[80]<.000045 and high[80]<.000012 and hi[110:112].max()<.000003,
        integration=hi[2]<m.opt.iterations and not stop_flex(r))
    times=dict(support=support,grip=grip,lift=lift,over=over,seated=rest)
    data=dict(lens_mass_g=W*1000./grav,ring_mass_g=R*1000./grav,contact_margin_mm=lo[74:79].min()*1000.-c.clear,
        gap_lens_ms=drop,min_glass_radii_mm=(lo[74:79]*1000.).tolist(),peak_glass_N=hi[83],
        max_lens_drift_um=tail_motion*1000.,end_ecc_um=e[-h:].max()*1000.,end_height_um=P[-1,2]*1000.,
        lens_tilt_deg=math.degrees(math.acos(np.clip(low[9],-1.,1.))),tool_clearance_mm=tool_low,
        peak_force_N=hi[81],impact_N=hi[73],max_depth_um=hi[80]*1.e6,final_depth_um=high[80]*1.e6,
        lens_weight_N=W,ring_weight_N=R,net_lens_contact_N=forces,seat_N=t[:,46:49].mean(0).tolist(),
        max_iterations=int(hi[2]),acone_speed_ratio=rate['speed_ratio'],acone_effort_ratio=rate['effort_ratio'])
    if mode=='seat':
        tests.update(no_clamp=hi[50]<1.e-6 and hi[56]<1.e-6 and hi[58]<1.e-6 and hi[63]<1.e-6,
           parked=H[-h:].max()<.15 and abs(t[:,62].mean()-R)<.04*R and np.all(alone[-h:]))
    else:
        both=(r[:,56]>.12*R)&(r[:,58]>.12*R)
        tray=(r[:,61]>.08*R)&(H<1.2)
        rv=first(tray)
        grab=first(both&tray,rv)
        raise_ring=first(both&(Q[:,2]>c.parked[2]+3.)&(H<12.)&(r[:,61]<1.e-6),grab)
        near=first(both&(Q[:,2]>c.high+.06)&(o<2.75),raise_ring)
        # Returning above the mouth ends an attempt. A momentary contact
        # dropout without withdrawal cannot reset the helical corridor.
        above_mouth = both & (Q[:, 2] > c.high + .06) & (o < 2.75)
        if near is not None:
            near = int(np.flatnonzero(above_mouth)[-1])
        slip_ms = slip(both, raise_ring, near, dt)
        flank = engagement(r, rest, near, dt)
        diagnostics['ring_transfer'] = bool(slip_ms is not None and slip_ms < .81
                                            and near is not None and flank is not None and near < flank)
        lift_force=-t[:,51]
        teeth=first((r[:,68]>.002)&(r[:,50]>.10),flank)
        clamp=dwell((r[:,68]>.07)&(r[:,50]>.10)&released,round(.15/dt),
                    None if teeth is None else teeth-1)
        times.update(tray=rv,spanner=grab,extract=raise_ring,mouth=near,engage=flank,preload=teeth,locked=clamp)
        hdata=helical(c,r,flank)
        arc={int(key):span(key)for key in np.unique(t[:,66])}
        low_arc=min(arc.values())
        pad_mean=t[:,102:108].mean(0);springs=t[:,96:102].mean(0)
        vertical=(t[:,84]-t[:,51]).mean()
        tests.update(ring_supply=rv is not None and rv<round(.05/dt) and raise_ring is not None and near is not None,
            order=flank is not None and r[rest:flank,50].max(initial=0.)<.0001,
            turned=bool(hdata and hdata['turn_deg']>=360. and hdata['advance_mm']>.45 and hdata['largest_step_deg']<1.),
            driven=bool(hdata and hdata['powered_clockwise_deg']>300. and hdata['drive_work_mJ']>1.e-4),
            helix=bool(hdata and hdata['min_gap_mm']>-.024 and hdata['max_gap_mm']<2*c.seal+.024 and hdata['load_time_s']>.6),
            pressure=clamp is not None and .10<lift_force.min() and lift_force.max()<.50 and hi[50]<.75,
            six_tips=np.min(low[102:108])>.005 and np.min(low[96:102])>2.e-6 and np.max(high[96:102])*1.e3<c.travel-.002,
            threaded=low[68]>.07 and low_arc>=180. and high[70]<1.e-5,
            ring_balance=abs(vertical-R)<.04*R and high[61]<1.e-6,
            ring_pose=o[-h:].max()<.075 and low[15]>math.cos(math.radians(.16)) and np.ptp(Q[-h:],axis=0).max()<.004,
            ring_quiet=high[29]<.0005 and high[30]<.024)
        data.update(thread=hdata,gap_ring_ms=slip_ms,turn_all_deg=math.degrees(np.unwrap(r[:,17])[-1]-r[0,17]),
          ring_tilt_deg=math.degrees(math.acos(np.clip(low[15],-1.,1.))),end_ring_ecc_um=o[-h:].max()*1000.,
          single_tip_min_N=low[102:108].min(),tips_N=pad_mean.tolist(),pad_um=(springs*1.e6).tolist(),
          net_ring_contact_N=vertical,flank_N=t[:,68].mean(),min_arc_deg=low_arc,
          preload_N=lift_force.mean(),max_preload_N=-lo[51],max_spring_um=hi[96:102].max()*1.e6,
          min_spring_um=lo[96:102].min()*1.e6)
    checks={k:bool(v)for k,v in tests.items()}
    return dict(mode=mode,checks=checks,diagnostics=diagnostics,outcome_rule='final_attempt_v1',
        passed=all(checks.values()),failed=[k for k,val in checks.items()if not val],
        times_s={k:(None if i is None else round(i*dt,9))for k,i in times.items()},**data)
