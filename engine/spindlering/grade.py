"""The scorer has no stage, goal pose, controller or attachment-state input. SI in dynamics, mm in fixture frame."""
from .drive import *
from railmount.grade import longest,first
def ledge(w):
    """Inspect the compiled collision model for the two opposed shoulders of a real groove."""
    m=w.m;c=w.c
    def land(cat,sign):
        found=[]
        for i in np.flatnonzero(m.geom_contype==cat):
            if m.geom_type[i]!=mj.mjtGeom.mjGEOM_CYLINDER or m.geom_bodyid[i]!=w.pos[13]:continue
            p,q=m.geom_pos[i]*1000.,m.geom_quat[i]
            r,h=m.geom_size[i,:2]*1000.
            if abs(q[0])<.999999 or np.linalg.norm(p[:2])>.0001 or h<.15:continue
            if abs(p[2]-sign*(h+c.axial*.5))>.002:continue
            if (m.geom_conaffinity[i]&BLOCK)!=BLOCK:continue
            found.append(r)
        return float(max(found,default=0.))
    return land(SHAFT,-1.),land(LIP,1.)
def interval(flags,after,dt,length):
    if after<0:return (-1,-1)
    idx=np.flatnonzero(np.diff(np.r_[False,flags[after+1:],False].astype(np.int8)))+after+1
    for i,j in idx.reshape(-1,2):
        if j-i>=round(length/dt):return int(i),int(j)
    return -1,-1
def later(mask,k):
    if k<0:return -1
    j=first(mask[k+1:])
    return j+k+1 if j>=0 else -1
def gap(flags,a,b,dt):
    if a<0 or b<=a:return None
    i,j=longest(~flags[a:b])
    return 1000.*dt*(j-i)
def _support_gaps(low, protected, dt):
    """Only a single weak pad is excusable after the initial full seat."""
    if not len(low):
        return False, False, None, None
    weak = low > 0
    i, j = longest(weak)
    peak, total = (j-i)*dt, int(weak.sum())*dt
    initial = round(.105/dt)
    # Both ends must be fully supported. A change of pad never resets the clock.
    safe = bool(len(low) >= initial and not weak[:initial].any() and not weak[-1]
                and protected.all() and np.all(low <= 1))
    ok = safe and peak <= .00010 + 1e-12 and total <= .00020 + 1e-12
    return ok, safe, peak*1000., total*1000.


def judge(w,r,mode='complete'):
    if mode not in ('bearing','install','complete'):raise ValueError(mode)
    c=w.c;m=w.m;n=len(r);dt=m.opt.timestep;window=round(.15/dt)
    if n<1 or r.shape!=(n,w.width) or not np.isfinite(r).all():raise ValueError('invalid observer input')
    np.testing.assert_allclose(r[:,0],dt*np.arange(n),rtol=0.,atol=6.e-8)
    for j in [4,11]:
        assert np.max(abs((r[:,j:j+4]**2).sum(1)-1.))<1.e-7
    W=float(m.body_subtreemass[m.body('bearing').id]*abs(m.opt.gravity[2]))
    W2=float(m.body_subtreemass[m.body('crown').id]*abs(m.opt.gravity[2]))
    b=position(c,r[:,1:4]);ring=position(c,r[:,8:11])
    tcp=position(c,r[:,60:63]);tool=position(c,r[:,63:66])
    up=b[:,2]-c.hub[2];xy=np.hypot(b[:,0],b[:,1]);t=tilt(r[:,4:8]);a=tilt(r[:,11:15])
    final=slice(max(0,n-window),n)
    # Races and release. The support impulses must be distributed between three independent pads.
    # Each opposing finger must maintain contact. A cylindrical race can roll between facets of either V.
    # The stricter four-facet statistic is retained separately for diagnosis.
    finger=np.minimum(r[:,21]+r[:,22],r[:,23]+r[:,24])
    hold=(finger>.238)&(r[:,66]>.046)&(r[:,66]<.050)
    all_four=(r[:,21:25].min(1)>.119)&hold
    clear=(r[:,21:25].max(1)<.001)&(r[:,66]>.053)&(np.linalg.norm(tcp-b,axis=1)>18.)
    low=(r[:,28:31]<=.075).sum(1)
    protected=(abs(up)<.020)&(xy<.038)&(t<.111)&(r[:,26]<.002)&clear&(abs(r[:,31]-W)<.048)&(abs(r[:,33])<.026)
    carried=protected&(low==0)
    grip,_=interval(hold&(finger>.52)&(r[:,26]>.01)&(np.linalg.norm(b-c.pickup,axis=1)<.35),0,dt,.032)
    lift=later(hold&(r[:,26]<.001)&(b[:,2]>c.pickup[2]+9.)&(np.linalg.norm(b[:,:2]-c.pickup[:2],axis=1)<15.),grip)
    hover=later(hold&(xy<1.8)&(up>c.upper-c.hub[2]+.5*c.width_b),lift)
    enter=later(hold&(xy<.41)&(up<10.)&(up>3.)&(t<.55),hover)
    # Verify load transfer before release. The three support contacts must subsequently carry the entire weight.
    transfer=(abs(up)<.020)&(xy<.038)&(t<.111)&(r[:,31]>.14)&(r[:,26]<.002)
    seat=later(transfer&hold,enter)
    depart,idle=interval(carried,seat,dt,.105)
    b_gap=gap(hold,lift,seat,dt)
    checks=dict(take=0<grip<lift,bore=0<lift<hover<enter<seat,delivery=b_gap is not None and b_gap<.45,
                seat=0<seat<depart<idle,weight=n>=window and np.all(carried[final]),
                stable=np.ptp(b[final],axis=0).max()<.012 and np.ptp(t[final])<.035,
                accidental=r[:,84].max()<.122,
                bearing_load=r[:,32].max()<16.0 and r[:,34].max()<29.0 and r[:,26].max()<9.7 and r[:,28:31].max()<9.7,
                fingers=r[:,21:25].max()<13.8 and r[:,25].max()<11. and r[:,25].min()>-8.4,
                overlap=r[:,53].max()<33. and r[:,78].max()<21. and r[:,79].max()<22.,
                numerics=r[:,56].max()<m.opt.iterations and r[:,57].max()<.999999)
    events=dict(grasp=grip,lift=lift,hover=hover,bore=enter,shoulder=seat,released=depart)
    diagnostics=dict(delivery=bool(checks.pop('delivery')))
    more={}
    if mode!='bearing':
        lower,upper=ledge(w);retainer=min(lower,upper)
        # Tool-pin x/y errors are checked against actual lug centres. No magic grasp.
        inside=(np.hypot(r[:,67],r[:,68])<.000171)&(np.hypot(r[:,70],r[:,71])<.000171)&(np.maximum(abs(r[:,69]),abs(r[:,72]))<.000295)
        spread=inside&(r[:,39:41].min(1)>31.)&(r[:,73]*1.e3>8.52)&(r[:,74]>.073)
        pins=later(inside&(np.linalg.norm(ring-c.ring_source,axis=1)<.17)&(r[:,37]>.003),depart)
        expanded=later(spread&(np.linalg.norm(ring-c.ring_source,axis=1)<1.6),pins)
        carry=later(spread&(ring[:,2]>c.ring_source[2]+5.4)&(r[:,37]<.001)&(np.linalg.norm(ring[:,:2]-c.ring_source[:2],axis=1)<13.),expanded)
        # Minimum radial clearance while descending through the pilot, measured on the polygonal bore.
        over=later(spread&(r[:,82]>c.upper+.2)&(r[:,80]>c.shaft+.012)&(r[:,81]<c.shaft+.51),carry)
        crossing=later(spread&(r[:,82]<c.upper-.55)&(r[:,83]>top_edge(c)+.09)&(r[:,81]<c.shaft+.51),over)
        at=later(spread&(r[:,82]>c.gap_z-.010)&(r[:,83]<top_edge(c)+.010)&(r[:,80]>c.shaft-.012)&(r[:,81]<c.shaft+.51),crossing)
        r_gap=gap(spread,carry,at,dt)
        balance=np.hypot(r[:,85],r[:,86])*1000./np.maximum(r[:,44]*c.groove,1.e-7)
        pocket=(r[:,80]>c.groove-.016)&(r[:,81]<c.shaft-.18)&(r[:,82]>c.gap_z-.009)&(r[:,83]<top_edge(c)+.009)&(a<.272)
        snap=pocket&(r[:,44]>28.)&(r[:,87]>=4.)&(balance<.123)&(r[:,37]<.001)
        away=(r[:,39:41].max(1)<.001)&(r[:,42]<.001)&(np.linalg.norm(tool-ring,axis=1)>22.)
        clip=later(snap,at)
        proof_seat=snap&away
        # If the clip is reinstalled, require a fresh release and load test
        # on the final installation. Do not reuse an earlier proof.
        release_after=clip
        if mode=='complete' and clip>=0:
            interruptions=np.flatnonzero(~proof_seat[clip:])
            if len(interruptions):release_after=clip+int(interruptions[-1])
        rest,end=interval(proof_seat&carried,release_after,dt,.12)
        supported,safe,peak,total=(_support_gaps(low[depart:rest],protected[depart:rest],dt)
            if 0<depart<rest else (False,False,None,None))
        more.update(support_rule='single_pad_v1',support_protected=safe,
                    support_drop_ms=peak,support_drop_total_ms=total)
        checks.update(pins=depart<pins<expanded and pins>0,ring_lift=0<expanded<carry<over,installation=0<over<crossing<at<clip,
               transport=r_gap is not None and r_gap<.42,
               groove=min(lower,upper)>c.groove+.238,
               release_ring=0<clip<rest<end,final_clip=np.all(proof_seat[final]),
               settled=np.ptp(ring[final],0).max()<.020 and np.ptp(a[final])<.046,
               ring_load=r[:,39:41].max()<149. and r[:,42].max()<15. and r[:,44].max()<365. and r[:,46].max()<32. and r[:,48].max()<16.,
               equal_pins=np.max(abs(r[:,17:19]))<146. and r[:,73].max()<.01176,
               uninterrupted_support=supported)
        diagnostics.update(transport=bool(checks.pop('transport')),
                           uninterrupted_support=bool(checks.pop('uninterrupted_support')))
        events.update(pins=pins,expand=expanded,raise_ring=carry,above=over,crossing=crossing,aligned=at,snap=clip,withdraw=rest)
        last=np.s_[max(0,n-window):n]
        edge=r[last,80:84]
        more.update(ring_weight_N=W2,ring_gap_ms=r_gap,lips_mm=[lower,upper],seated_r_min_mm=edge[:,0].min(),seated_r_max_mm=edge[:,1].max(),
            z_min_mm=edge[:,2].min(),z_max_mm=edge[:,3].max(),margin_mm=retainer-edge[:,1].max() if retainer>0 and edge[:,1].max()<20. else None,
            groove_N=r[last,44].mean(),lip_N=r[last,46].mean(),ring_tilt_deg=a[last].max(),
            max_span_mm=r[:,73].max()*1.e3,pin_N=r[:,39:41].max(),tension_N=abs(r[:,17:19]).max(),energy_J=r[:,74].max(),
            peak_channel_N=r[:,44].max(),peak_lip_N=r[:,46].max(),peak_land_N=r[:,48].max(),edge_at_mm=r[at,80:84].tolist()if at>0 else None)
        if mode=='complete':
            regrasp,_=interval(hold&(finger>.52)&transfer&proof_seat,rest,dt,.032)
            proof=proof_seat&hold&(up>.043)&(up<.29)&(t<.21)&(r[:,25]>=1.62)&(r[:,35]>=.9)&(abs(r[:,33])<.115)&(r[:,31]<.007)&(abs(r[:,25]-r[:,35]-W)<.125)
            if regrasp>=0:
                i,j=longest(proof[regrasp+1:]);i+=regrasp+1;j+=regrasp+1
                if i==j:i=j=-1
            else:i=j=-1
            relax=later(hold&transfer&proof_seat,j-1) if j>0 else -1
            out,until=interval(carried&proof_seat,relax,dt,.15)
            pull_gap=gap(hold,regrasp,relax,dt)
            diagnostics['proof_grip']=bool(pull_gap is not None and pull_gap<.51)
            checks.update(regrasp=0<rest<regrasp,proof=(j-i)*dt>=.050-1.e-9,retained=rest>0 and np.all(proof_seat[rest:]),
                        reseat=0<j<=relax<out<until,
                        upper_travel=rest>0 and up[rest:].max()<.30)
            events.update(regrasp=regrasp,test=i,end_test=j,reseat=relax,retreat=out)
            more.update(proof_ms=1000.*(j-i)*dt,max_up_mm=up[regrasp:].max()if regrasp>0 else None,proof_gap_ms=pull_gap,
                        mean_lift_N=r[i:j,25].mean()if j>i else None,mean_clip_N=r[i:j,35].mean()if j>i else None,
                        mean_rise_mm=up[i:j].mean()if j>i else None,mean_groove_z_N=-r[i:j,45].mean()if j>i else None,
                        mean_lip_z_N=-r[i:j,47].mean()if j>i else None)
    checks={k:bool(v)for k,v in checks.items()}
    return dict(mode=mode,passed=all(checks.values()),checks=checks,diagnostics=diagnostics,failed=[k for k,v in checks.items()if not v],
            events={k:round(v*dt,9)if v>=0 else None for k,v in events.items()},
            support_N=r[final,31].mean(),seat_N=r[final,28:31].mean(0).tolist(),weight_N=W,
            deviation_mm=xy[final].max(),tilt_deg=t[final].max(),height_mm=up[final].mean(),drop_ms=b_gap,
            four_facet_fraction=float(all_four[lift:seat].mean())if 0<lift<seat else None,
            peak_pick_N=r[:lift,21:25].max()if lift>0 else None,peak_feed_N=r[:,26].max(),
            peak_finger_N=r[:,21:25].max(),peak_lift_N=r[:,25].max(),peak_push_N=-r[:,25].min(),
            peak_race_N=r[:,32].max(),peak_clip_N=r[:,34].max(),peak_support_N=r[:,28:31].max(),
            overlap_um=r[:,53].max(),bore_um=r[:,78].max(),groove_um=r[:,79].max(),pin_um=r[:,77].max(),worst=label(w,r,53),
            incident_N=r[:,84].max(),other=label(w,r),iterations=r[:,56].max(),fraction=r[:,57].max(),**more)
def audit(name,mode='complete',save=True):
    dst=STORE/name
    meta=json.loads((dst/'summary.json').read_text())
    cfg=json.loads((dst/'config.json').read_text())
    assert all(sha(dst/k)==meta[v]for k,v in [('config.json','config'),('trace.npz','trace'),('witness.npz','witness')])
    assert cfg['source']==sources() and cfg['engine']==mj.__version__
    c=Cell(**{k:tuple(v)if isinstance(v,list)else v for k,v in cfg['design'].items()});x=Module(c);w=Watch(x)
    assert textsha(x.xml)==cfg['model']and sha(w.lib)==cfg['observer']
    r=read_observer(dst/'witness.npz')
    assert hashlib.sha256(r.data).hexdigest()==meta['raw']
    with np.load(dst/'trace.npz')as z:
        q=z['qpos'];u=z['commands'];n=int(z['dwell'])
    assert len(q)==len(u)==meta['steps']and len(r)==len(q)*n==meta['ticks']
    assert np.all(u>=x.m.actuator_ctrlrange[:,0])and np.all(u<=x.m.actuator_ctrlrange[:,1])
    assert np.all(u[:,[6,14]]==u[:,[7,15]])
    for a,v,k in ((w.pos[0],1,7),(w.pos[1],8,7),(16,15,2),(14,19,2)):
        assert np.array_equal(x.d.qpos[a:a+k],r[0,v:v+k])
        assert np.array_equal(q[:-1,a:a+k],r[n::n,v:v+k])
    assert meta['finished']==(len(q)==cfg['planned'])and cutoff(r[-n:])==meta['fault']
    assert len(r)<=n or not cutoff(r[:-n])
    g=judge(w,r,mode)
    g.update(id=name,step_us=c.step,**meta,strict=bool(g['passed']and meta['finished']and not meta['fault']),
              control=hashlib.sha256(u.data).hexdigest(),states=hashlib.sha256(q.data).hexdigest(),
              evaluator={k:sha(k)for k in ('spindlering/grade.py','railmount/grade.py')})
    if save:
        f=dst/('grade.json'if mode=='complete'else mode+'.json')
        f.write_text(json.dumps(g,indent=2,allow_nan=False))
    print(name,mode,g['strict'],g['fault'],g['failed'],round(g['peak_lift_N'],3),round(g['peak_support_N'],3),
        round(g['overlap_um'],3),g.get('proof_ms'),g.get('margin_mm'),flush=True)
    return g
if __name__=='__main__':audit(*sys.argv[1:])
