"""Independent PT-01 adjudication. Uses solver samples only. All thresholds are task choices."""
from .trace import *
from railmount.grade import first,longest
import numpy as np


def _grip_gaps(low, depth, dt):
    """Loss counts per physics step from lift through the end of the pull."""
    cut = first(depth > 4.)
    if cut < 0 or low[0] or low[-1]:
        return False, False, None, None, None
    # A weak grip can delay 'engage'. Count every pre-entry sample in the
    # carry budget AND check a crossing loss in full against the strict limit.
    strict_start = cut
    if low[cut]:
        strict_start = int(np.flatnonzero(low[:cut] == 0)[-1]) + 1
    carry = low[:cut] > 0
    a, b = longest(carry)
    i, j = longest(low[strict_start:] > 0)
    peak, total, strict = (b-a)*dt, int(carry.sum())*dt, (j-i)*dt
    single = bool(np.all(low[:cut] <= 1))
    ok = single and peak <= .00060 + 1e-12 and total <= .00120 + 1e-12 and strict < .00041
    return ok, single, peak*1000., total*1000., strict*1000.


def judge(w,r,service=False):
    n=len(r);c=w.c;dt=w.m.opt.timestep
    if not n or r.shape!=(n,w.width)or not np.isfinite(r).all():raise ValueError('nonfinite or empty')
    np.testing.assert_allclose(r[:,0],np.arange(n)*dt,rtol=0,atol=5.e-8)
    if abs((r[:,4:8]**2).sum(1)-1.).max()>1.e-7:raise ValueError('quaternion')
    weight=w.m.body_subtreemass[w.m.body('ferrule').id]*abs(w.m.opt.gravity[2])
    ticks=np.arange(n);window=round(.120/dt);last=slice(-window,None)
    xyz=position(c,r[:,1:4]);z=xyz[:,2];depth=-z
    ctr=position(c,r[:,50:53]);pen=position(c,r[:,53:56])
    tilt=np.degrees(np.arccos(np.clip(1.-2.*(r[:,5]**2+r[:,6]**2),-1.,1.)))
    low=(r[:,14:18]<=.13).sum(1)
    hold=low==0
    free=(r[:,14:18].max(1)<.002)&(r[:,19:22].max(1)<.002)
    away=free&(ctr[:,2]-z>c.hold+18.)&(pen[:,2]>6.)&(r[:,59]>.011)
    source=(np.linalg.norm(xyz[:,:2]-c.source[:2],axis=1)<.24)&(abs(z-c.source[2])<.16)
    rack=(r[:,34]>.006)&source
    grasp=first(hold&rack)
    lift=first((ticks>grasp)&hold&(r[:,34]<.001)&(z>c.source[2]+16.)&(np.linalg.norm(xyz[:,:2]-c.source[:2],axis=1)<12.))
    near=np.linalg.norm(xyz[:,:2],axis=1)<.55
    engage=first(hold&near&(depth>4.)&(ticks>lift))
    deep=(depth>=c.crimp+c.well-.10)&(depth<c.crimp+c.well+.39)
    released=(r[:,19]<.003)&(r[:,9]<.000056)
    seated=deep&near&(tilt<1.65)&released&(r[:,22]>.32)&(r[:,23]>.32)&(r[:,8]>.112)
    lock=first(hold&seated&(ticks>engage))
    # A test pull must be reacted by the two metal faces. Friction in the guides cannot substitute for the clamp.
    reaction=-r[:,28]-r[:,29]
    proof=hold&seated&(r[:,18]>=.8)&(reaction>=.71)&(abs(r[:,32])<.075)&(abs(r[:,18]-reaction-weight)<.103)
    # Releasing the tool does not undo a clamp. Pull again after an actual
    # withdrawal or reopening of the installed terminal.
    if not service:
        undone=np.flatnonzero(~deep | (r[:,9]>.000552))
        if len(undone):proof[:undone[-1]+1]=False
    i,j=longest(proof&(ticks>lock)&(lock>=0))
    dur=(j-i)*dt
    held,single,carry_gap,carry_total,strict_gap=(_grip_gaps(low[lift:j],depth[lift:j],dt)
        if 0<=lift<i<j else (False,False,None,None,None))
    drop_ms=max(carry_gap,strict_gap) if carry_gap is not None else n*dt*1000.
    no_grip=first(free&(ticks>=j))if j>i else -1
    # A seated terminal must carry the weight after the tools leave. A still gripped or leaning lead is not accepted.
    bearing=seated&away&(r[:,34]<.001)&(abs(r[:,39]-weight)<.0035)&(abs(r[:,32])<.035)
    begin,end=longest(bearing&(ticks>no_grip)&(no_grip>=0))
    install=slice(end-window,end)if service and end-begin>=window else last
    stable=bool(np.ptp(xyz[install],0).max()<.025 and np.ptp(tilt[install])<.07)
    final=bool(np.all(bearing[install]))
    # Centre distance and positive contacts disambiguate the open neighbours on either side.
    other=float(max(r[:,20:22].max(),r[:,24:28].max(),r[:,81:83].max()))
    checks={
        'take':0<grasp<lift,
        'seat':0<lift<engage<lock,
        'pull':dur>=.04-1.e-9,
        'released':no_grip>=j>0 and no_grip<begin,
        'withdraw':end-begin>=window and final,
        'settled':stable,
        'correct_port':other<.01 and abs(r[:,[11,13]]).max()<.000076,
        'no_insulation_pinch':r[:,33].max()<.006,
        'clearance':r[:,40].max()<.095 and r[:,36:38].max()<.02,
        'grip_limit':r[:,14:18].max()<7. and r[:,18].max()<4.8 and r[:,18].min()>-8.1,
        'part_limit':r[:,19].max()<7.1 and r[:,22:24].max()<12. and r[:,30:32].max()<8.0 and r[:,34].max()<7.5,
        'overlap':r[:,43].max()<75. and r[:,62].max()<38. and r[:,63].max()<42.,
        'tail':r[:,65].max()<math.sin(.36)**2,
        'numerics':r[:,48].max()<w.m.opt.iterations and r[:,49].max()==0
    }
    milestones={'grip':grasp,'lift':lift,'enter':engage,'clamp':lock,'pull':i if j else -1,'end_pull':j if j else -1,
         'open':no_grip,'installed':begin if end>begin else -1,'free_end':end if end>begin else -1}
    extra={}
    diagnostics=dict(hold=bool(held))
    if service:
        regrasp=first(hold&seated&(ticks>=end)&(end>begin))
        opened=(r[:,19]>1.5)&(r[:,77]>1.35)&(r[:,9]>.000552)&(r[:,23]<.055)&(r[:,8]>.236)
        unlock=first(opened&deep&near&(ticks>regrasp)&(regrasp>=0))
        through=first((depth<6.6)&hold&(ticks>regrasp)&(regrasp>=0))
        extracted=first((z>4.2)&hold&(ticks>through)&(through>=0)&(r[:,22:24].max(1)<.001))
        replacement=first(hold&rack&(ticks>extracted)&(extracted>=0))
        done=first(free&(ticks>replacement)&(replacement>=0))
        band=(depth>6.82)&(depth<12.39)&(ticks>regrasp)&(ticks<through)
        # A button release before the actual stroke can be retried while
        # fully seated. Never credit travel through a still clamped terminal.
        closed=np.flatnonzero(band&~opened)
        if len(closed) and np.all(deep[closed]):
            unlock=first(opened&deep&near&(ticks>closed[-1])&(ticks<through))
            band &= ticks>=unlock
        unlocked=(band.sum()*dt>.006 and bool(np.all(opened[band])))
        uninterrupted=bool(0<regrasp<replacement and np.all(hold[regrasp:replacement]))
        diagnostics["return_grip"]=uninterrupted
        checks.update(
            regrip=begin<end<=regrasp and end-begin>=window,
            unlock=0<=regrasp<unlock<through<extracted and unlocked,
            extract=0<regrasp<through<extracted<replacement<done,
            return_seat=np.all(rack[last]&away[last]&(abs(r[last,35]-weight)<.0035)&(tilt[last]<1.8)&released[last]),
            return_still=done>=0 and n-done>=window and np.ptp(xyz[last],axis=0).max()<.025 and np.ptp(tilt[last])<.07)
        milestones.update(regrasp=regrasp,unlock=unlock,escape=through,clear=extracted,deposit=replacement,release=done)
        extra=dict(withdrawal_ms=band.sum()*dt*1.e3,open_fraction=opened[band].mean()if band.any()else 0.,
             peak_extraction_N=r[band,18].max()if band.any()else 0.,min_lug_N=r[band,77].min()if band.any()else 0.,
             min_stroke_mm=r[band,9].min()*1000. if band.any()else 0.,final_offset_mm=(xyz[-1]-c.source).tolist())
    checks={k:bool(v)for k,v in checks.items()}
    interval=(ticks>=engage)&(ticks<lock)&(engage>=0)
    return dict(passed=all(checks.values()),checks=checks,diagnostics=diagnostics,failed=[k for k,v in checks.items()if not v],
        events={k:round(v*dt,8)if v>=0 else None for k,v in milestones.items()},service=bool(service),
        port=int(c.row+c.pos),assisted=bool(interval.any()and r[interval,19].max()>1.2),
        depth_mm=float(depth[install].mean()),tilt_deg=float(tilt[install].max()),final_position_mm=xyz[-1].tolist(),
        min_depth_mm=float(depth[install].min()),proof_ms=dur*1000.,free_ms=(end-begin)*dt*1000.,drop_ms=drop_ms,
        hold_rule='single_face_v1',carry_single_face=single,carry_drop_ms=carry_gap,
        carry_drop_total_ms=carry_total,strict_drop_ms=strict_gap,
        mean_pull_N=r[i:j,18].mean()if j>i else 0.,mean_reaction_N=reaction[i:j].mean()if j>i else 0.,
        min_pull_N=r[i:j,18].min()if j>i else 0.,min_reaction_N=reaction[i:j].min()if j>i else 0.,
        weight_N=weight,rest_N=r[install,39].mean(),mean_clamp_N=r[install,22:24].mean(0).tolist(),
        peak_bad_N=r[:,40].max(),bad=tag(w,r),other_N=other,max_bend_deg=np.degrees(2.*np.arcsin(np.sqrt(r[:,65].max()))),
        peak_down_N=-r[:max(1,lock+1),18].min()if lock>=0 else None,peak_probe_N=r[:,19].max(),peak_guide_N=r[:,30:32].max(),
        peak_load_N=r[:,22:24].max(),peak_grip_N=r[:,14:18].max(),peak_tray_N=r[:,34].max(),overlap_um=r[:,43].max(),
        spring_um=r[:,62].max(),guide_um=r[:,63].max(),saturated=int((r[:,49]>0.).sum()),iterations=int(r[:,48].max()),**extra)
def rescore(name,save=True):
    path=OUT/'runs'/name
    stat=json.loads((path/'summary.json').read_text());src=json.loads((path/'config.json').read_text())
    for k in ('config','trace','witness'):
        assert sha(path/(k+('.json'if k=='config'else'.npz')))==stat[k]
    assert src['type']=='scripted' and not src['stop']and src['engine']==mj.__version__
    c=Cell(**src['design']);x=Unit(c);w=Watch(x)
    assert sha(w.lib)==src['observer'] and textsha(x.xml)==src['xml']
    with np.load(path/'trace.npz')as z:u=z['commands'];q=z['qpos'];n=int(z['dwell'])
    with np.load(path/'witness.npz')as z:r=z['raw']
    assert len(r)==len(u)*n==len(q)*n==stat['ticks']and len(q)==stat['steps']
    assert np.all(u[:,[6,14]]==u[:,[7,15]])and np.all(u>=x.m.actuator_ctrlrange[:,0])and np.all(u<=x.m.actuator_ctrlrange[:,1])
    for a,b,width in [(w.pos[0],1,7)]+[(k,i+8,1)for i,k in enumerate(w.pos[1:7])if k>=0]:
        np.testing.assert_array_equal(q[:-1,a:a+width],r[n::n,b:b+width])
        np.testing.assert_array_equal(x.d.qpos[a:a+width],r[0,b:b+width])
    if len(r)>n:assert not cutoff(r[:-n])
    assert cutoff(r[-n:])==stat['fault'] and stat['finished']==(src['planned']==len(u))
    service=src['script'].get('service',False)
    v=judge(w,r,service)
    v.update(id=name,strict=bool(v['passed']and stat['finished']and not stat['fault']),step_us=c.step,
        control=hashlib.sha256(u.data).hexdigest(),states=hashlib.sha256(q.data).hexdigest(),
        code={k:sha(k)for k in ('springwire/grade.py','railmount/grade.py')},**stat)
    matched=all(sha(k)==h for k,h in src['source'].items())
    v['source_match']=matched
    if save:
        assert matched
        with (path/'grade.json').open('x')as f:json.dump(v,f,indent=2,allow_nan=False)
    keys=['depth_mm','proof_ms','mean_pull_N','free_ms','peak_extraction_N','peak_bad_N','overlap_um','spring_um','guide_um','other_N']
    print(name,v['strict'],v['failed'],v['fault'],[round(v.get(k,-1.),4)for k in keys],flush=True)
    return v
if __name__=='__main__':
    for arg in sys.argv[1:]:
        if arg!='-':rescore(arg,'-'not in sys.argv)
