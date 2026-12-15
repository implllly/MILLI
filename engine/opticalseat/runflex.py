"""Spring-loaded optical cell recordings. Keep the original metal cell receipts immutable."""
from .spring import *
def source_flex():return {**version(),'opticalseat/runflex.py':sha(__file__)}
def stop_flex(z):
    if z.shape[1]!=112 or not np.isfinite(z).all():return 'integration'
    if z[:,110:].max()>.000014:return 'pad_stop'
    return stop(z[:,:96])
def save_run(key,a,p,U,side=None):
    path=STORE/key;path.mkdir(exist_ok=False,parents=True)
    src=source_flex()
    c=a.c;m=a.m;d=a.d;w=PadMeter(a)
    u,targets,labels=U
    t0=perf_counter();t=d.time;assert t==0. and d.ncon==0
    n=len(u);h=round(.001/c.dt);assert n<=15000 and abs(c.dt*h-.001)<1.e-11
    cfg=dict(key=key,source=src,meta=side,design=asdict(c),program=asdict(p),engine=mj.__version__,planned=n,
           dwell=h,model=digest(a.xml.encode()),compiled=[m.nq,m.nv,m.ngeom,m.nmeshface,m.neq,m.ntendon,m.nu])
    (path/'config.json').write_text(json.dumps(cfg,indent=2))
    raw=np.empty((n*h,w.width));qs=np.empty((n,m.nq));vs=np.empty((n,m.nv))
    for j,y in enumerate(u):
        d.ctrl[:]=y;z=raw[j*h:(j+1)*h];w.advance(d,z);qs[j]=d.qpos;vs[j]=d.qvel
        fault=stop_flex(z)
        if fault or j+1==n or j%1000==999 or labels[j]!=labels[j+1]:
            print(key,j+1,labels[j],round(perf_counter()-t0,2),line(z),fault,flush=True)
            if fault:break
    end=perf_counter();n=j+1;raw=raw[:n*h]
    assert not d.xfrc_applied.any()and not d.qfrc_applied.any()and src==source_flex()
    flag=mj.mjtState.mjSTATE_INTEGRATION
    last=np.empty(mj.mj_stateSize(m,flag));mj.mj_getState(m,d,last,flag)
    rates=w.summary()
    np.savez_compressed(path/'trace.npz',commands=u[:n],qpos=qs[:n],qvel=vs[:n],targets=targets[:n],
                  phases=labels[:n],dwell=h,last=last,peaks=w.rates)
    save_observer(path/'witness.npz',raw)
    hi=raw.max(0);low=raw.min(0);tail=raw[-round(.15/c.dt):]
    g=dict(key=key,steps=n,ticks=n*h,elapsed=d.time,solve=end-t0,fault=fault,finished=n==len(u),actuation=rates,
          config=sha(path/'config.json'),trace=sha(path/'trace.npz'),witness=sha(path/'witness.npz'),
          raw=digest(raw.data),control=digest(u[:n].data),states=digest(qs[:n].data),report=dict(
          final_lens_mm=(raw[-1,4:7]*1.e3).tolist(),final_ring_mm=(raw[-1,10:13]*1.e3).tolist(),
          glass_touch_radius_mm=(low[74:79]*1.e3).tolist(),peak_normal_N=hi[81],peak_glass_N=hi[83],
          peak_clamp_N=hi[50],peak_thread_N=hi[63],penetration_um=hi[80]*1.e6,max_niter=hi[2],
          lens_tilt_deg=np.degrees(np.arccos(np.clip(low[9],-1,1))),ring_tilt_deg=np.degrees(np.arccos(np.clip(low[15],-1,1))),
          ring_turn_deg=np.degrees(np.unwrap(raw[:,17])[-1]-raw[0,17]),
          end_preload_N=-tail[:,51].mean(),end_endstop_N=tail[:,68].mean(),end_vertical_N=tail[:,82].mean(),
          end_contact_sectors=int(max(tail[:,53])).bit_count(),end_roll_deg=np.degrees(np.arccos(np.clip(raw[-1,15],-1,1)))))
    g['report'].update(pad_N=tail[:,102:108].mean(0).tolist(),deflect_um=(tail[:,96:102].mean(0)*1.e6).tolist(),
         extreme_um=[low[96:102].min()*1.e6,hi[96:102].max()*1.e6],metal_N=hi[108],
         stop_um=hi[110:112].max()*1.e6,max_slide_m_s=hi[109])
    (path/'summary.json').write_text(json.dumps(g,indent=2,allow_nan=False))
    print(key,'recorded',n,n*h,rates['speed_ratio'],rates['effort_ratio'],g['report'],flush=True)
    return g
def run(key,config=None,route=None,meta=None):
    c=Spring(**(config or{}));p=routine(**(route or{}));a=Sprung(c)
    return save_run(key,a,p,tape(a,p),meta)
if __name__=='__main__':run(sys.argv[1],*map(json.loads,sys.argv[2:]))
