"""Register fixed motor targets and compare to the unmodified legacy observer. Score with no stage labels."""
from .sensing import *
from time import perf_counter
import sys
CYCLE=('drive','undo','store')
def source(idx,mode):
    n=CYCLE.index(mode)
    folder=('h241','h243','h245')[n]
    tag=(('original125','fine125','fineReturn')if idx==0 else ('transfer244','xfer125','xferReturn'))[n]
    return Path('experiments')/folder/tag/f'{idx:03}'
def archive(idx,mode):
    """Lossless authenticated reset state and 1 kHz commands, in original order."""
    p = Path(__file__).resolve().parent / "resets"
    index = p / "sha256.json"
    if sha(index) != "c57e20db34f5c6c4e755e5b6f1494d9b8d8b7090bf0430b390d54510ce40a9ac":
        raise ValueError("M3 reset catalog changed")
    name = f"{mode}-{idx}.npz"
    if sha(p / name) != read(index)[name]:
        raise ValueError("M3 reset file changed")
    with np.load(p / name, allow_pickle=False) as f:
        return f["initial"], f["actions"], [tuple(t) for t in json.loads(f["stages"].item())]

def plan(idx,mode,option='base'):
    x,u,stages=archive(idx,mode)
    if option=='base':return x,u,stages
    opts={'jaw':(248,250),'open':(236,0),'smooth':(270,264)}
    opened,closed=opts[option]
    out=[];sched=[];end=0
    for k,a,b in stages:
        v=u[a:b]
        if k.startswith('open_')or (closed and (k.startswith('close_')or k=='close')):
            lo=u[a-1];hi=u[b-1];n=opened if k.startswith('open_')else closed
            # Keep the grasp point fixed, including all six arm joint targets. Only ramp finger separation.
            np.testing.assert_allclose(v[:,:6],np.broadcast_to(lo[:6],(b-a,6)),atol=1.e-11,rtol=0.)
            t=np.arange(1,n+1)[:,None]/n
            r=t*t*t*(10.+t*(-15.+6.*t))
            v=lo[None,:]+r*(hi-lo)
            v[-1]=hi
        elif (k in ('to_rack','unload_key') and option!='open'):
            # Densify the gap only. Preserve the 20 ms arm motor targets to keep the grip pose identical.
            old=v.copy();b0=np.flatnonzero(np.r_[np.diff(old[:,7])!=0.,True])
            v=old.copy();v[:,6]=v[:,7]=np.interp(np.arange(len(v)),[-1,*b0],[u[a-1,7],*old[b0,7]])
        out.append(v)
        sched.append((k,end,end+len(v)));end+=len(v)
    return x,np.concatenate(out),sched
def motor(u):
    assert np.isfinite(u).all()
    return hashlib.sha256(np.ascontiguousarray(u).data).hexdigest()
def native_hash():
    return {k:sha(k)for k in ('fastener/measure.cpp','fastener/build.sh','fastener/baseline.py','fastener/sensing.py',
           'experiments/fastener/measure.so','free228.py','free229.py','precision/key.py','precision/arm.py',
           'precision/physical.py','precision/cell.py','precision/thread.py','precision/tapped.py')}
def short(r):
    u=r[-min(1600,len(r)):]
    return dict(depth=float(r[-1,1]),turns=float(r[-1,2]),gap_um=float(r[-1,4]),max_tilt=float(u[:,7].max()),
         min_load=float(u[:,17].min()),missing=int((u[:,17]<=1.e-5).sum()),penetration=r[:,36:48].max(0).tolist(),
         speed_ratio=float(r[:,62].max()),effort_ratio=float(r[:,63].max()),warn=int(r[:,19].sum()))
def run(idx,mode,option,tag,prior=None,stop=0):
    m,d=model(idx);t0=perf_counter()
    x,u,stages=plan(idx,mode,option);ref=source(idx,mode);root=ROOT/'runs'/tag
    if mode=='drive':np.testing.assert_array_equal(state(d),x)
    if prior:
        f=ROOT/'runs'/prior
        h=read(f/'summary.json')
        assert h['config']==sha(f/'config.json')and h['trace']==sha(f/'trace.npz')and h['complete']
        prev=read(f/'config.json');assert prev['idx']==idx and prev['mode']==CYCLE[CYCLE.index(mode)-1]
        with np.load(f/'trace.npz')as g:before=g['end']
        np.testing.assert_array_equal(before[43:51],x[43:51])
        x=before
    assert np.all((u>=m.actuator_ctrlrange[:,0])&(u<=m.actuator_ctrlrange[:,1]))
    if stop:stages=stages[:stop];u=u[:stages[-1][2]]
    root.mkdir(exist_ok=False,parents=True)
    fixed=native_hash()
    save(root/'config.json',dict(key=tag,idx=idx,mode=mode,option=option,parent=prior,source=fixed,
        archive=str(ref),archive_sha=sha(ref/'trace.npz'),stages=stages,order=motor(u),mujoco=mj.__version__,
        parent_sha=sha(f/'trace.npz')if prior else None,step=m.opt.timestep))
    load(d,x);w=Native(m);w.reset(d)
    rows=np.empty((len(u)*8,64));frames=[];ticks=[]
    proof=option=='base' and not prior
    if proof:
        with np.load(ref/'trace.npz')as f:targets=f['states'];old=f['sensors']
        delta=np.zeros(64)
    failed=False
    for name,a,b in stages:
        for j in range(a,b):
            d.ctrl[:]=u[j]
            w.measure(d,rows[j*8:j*8+8])
            if (j+1)%20==0:
                y=state(d)
                if proof:
                    q=targets[len(frames)]
                    assert q[0]==(j+1)*8
                    np.testing.assert_array_equal(y,q[1:],err_msg=f'{j} at {name}')
                ticks.append(j+1);frames.append(y)
        r=rows[a*8:b*8]
        if proof:
            if mode=='store':
                other=np.c_[r[:,0],-r[:,1],r[:,2],r[:,7],r[:,10:12],r[:,22:25],r[:,33:35],r[:,25:33],r[:,6],r[:,5],r[:,35],r[:,18]]
            else:other=r[:,:22]
            diff=np.max(abs(other-old[a*8:b*8]),axis=0)
            delta[:len(diff)]=np.maximum(delta[:len(diff)],diff)
        print('stage',name,b,*(round(float(c),6)for c in [r[-1,1],r[-1,2],r[-1,3],r[-1,4],r[:,62].max(),r[:,63].max(),
           r[:,36:48].max(),max(r[:,19]),perf_counter()-t0]),flush=True)
        if r[:,36:48].max()>240. or r[:,19].max()>0 or not np.isfinite(r).all():
            failed=True;break
    r=rows[:b*8];data=state(d)
    assert fixed==native_hash()and abs(data[0]-x[0]-.001*b)<2.e-7
    np.savez_compressed(root/'trace.npz',q=frames,ticks=ticks,start=x,end=data,ctrl=u[:b])
    np.savez_compressed(root/'witness.npz',rows=r)
    out=dict(key=tag,complete=not failed and not stop,config=sha(root/'config.json'),trace=sha(root/'trace.npz'),raw=motor(r),
             witness=sha(root/'witness.npz'),order=motor(u[:b]),balance=w.summary(),steps=b,sample=short(r),
             saved_equal=len(frames)if proof else None,observer_delta=delta.tolist()if proof else None,wall=perf_counter()-t0)
    save(root/'summary.json',out)
    print('done',tag,short(r),w.summary(),flush=True)
if __name__=='__main__':
    i,k,o,tag,*a=sys.argv[1:]
    run(int(i),k,o,tag,None if not a or a[0]=='-'else a[0],int(a[1])if len(a)>1 else 0)
