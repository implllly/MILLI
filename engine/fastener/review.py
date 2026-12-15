"""Additional process metrics, independent geometric and impulse checks. No post-hoc success thresholds."""
from .baseline import *
from .accept import inspect
from .grade import decision,width
from .pocket import design
from .loop import compare
import sys
from pathlib import Path
def describe(k):
    is_long=k.startswith('L')
    if is_long:
        compare(k)
        top=ROOT/'continuous'/k;where=top/'direct'
        spec=read(top/'config.json');meta=read(where/'result.json')
        assert spec['plan']==motor(np.load(top/'motor.npy')) and spec['source']==native_hash()
        assert sha(where/'states.npz')==meta['track']
        path=where/'states.npz'
        r=np.load(where/'witness.npy',mmap_mode='r')
        assert motor(r)==meta['raw']
        plate=np.array(design(spec['seed'],'fixture').plate);h='t'
    else:
        top=where=ROOT/'runs'/k;path=where/'trace.npz'
        spec=read(where/'config.json');meta=read(where/'summary.json')
        assert meta['complete']and spec['idx']==0 and not spec['parent']and spec['source']==native_hash()
        assert meta['trace']==sha(path) and sha(where/'witness.npz')==meta['witness']
        assert meta['order']==spec['order']
        with np.load(where/'witness.npz')as a:r=a['rows']
        assert motor(r)==meta['raw']
        with np.load(IPA/'000.npz',allow_pickle=False)as x:plate=x['fixture']
        h='ticks'
    assert sha(top/'config.json')==meta['config'] and meta['steps']*8==len(r)
    with np.load(path)as a:
        impulse=inspect(r,a['q'],a[h],a['start'],a['end'],.000125,plate)
        if not is_long:assert motor(a['ctrl'])==spec['order']
    m,_=model(0);mode=spec['mode']
    g=decision(r,.000125,mode,meta['balance'],m.opt.iterations,mode=='drive'and is_long)
    assert not is_long or (meta['grading']==g)
    d=g['detail'];item=dict(key=k,mode=mode,passed=g['passed'],physics=meta['raw'],source=meta['config'],
             observed=len(r),impulse=impulse,grade=g,validation=meta.get('saved_equal'),delta=max(meta.get('observer_delta')or[0.]),
             sample=short(r),ctrl=meta['balance'],reference=sha('fastener/grade.py'),audit=sha(__file__))
    dst=where/'audit.json'
    if dst.exists():assert item==read(dst)
    else:save(dst,item)
    print(k,len(r),g['passed'],g['failed'],'residual',*[round(x['peak_Ns'],13)for x in impulse.values()],flush=True)
    for n in ('drive','undo'):
        if n in d:
            v=d[n]
            print(n,*[round(v[key],7) if v[key]is not None else'-'for key in ('depth_mm','turns','pitch_mm','gripped_motion','loaded_motion','quarter_turns_with_contact','min_seat_N','unloaded_ticks')],flush=True)
def peak_mean(x,t):
    if len(x)<t:return None
    return float(np.convolve(x,np.ones(t)/t,mode='valid').max())
def profiles(tag):
    study=read(ROOT/'half01.json');out=[]
    assert all(sha(k)==v for k,v in study['source'].items())
    for item in study['results']:
        k=item['key'];d=ROOT/'pilot'/k
        assert sha(d/'study.json')==item['summary_sha']and sha(d/'pilot.npz')==item['archive']
        with np.load(d/'pilot.npz')as a:r=a['raw']
        assert motor(r)==item['witness']
        cfg=read(d/'study.json');s=item['primary'];dt=cfg['setup']['step']
        # Fixed mechanical event and phase-independent crop. Outside the near-bore interval use a zero
        # contribution to the running force, rather than concatenating disjoint contacts.
        bad=(r[:,19]>0.)|(r[:,36:48].max(1)>240.)|(r[:,62]>3.5)
        block=round(.001/dt)
        count=int((bad.argmax()//block+1)*block)if bad.any()else len(r)
        r=r[:count];inside=(r[:,26]<.5)&(r[:,1]>4.5)&(r[:,0]<5.)
        ticks=round(.005/dt)
        raw=r[:,33]*inside;z=r[inside]
        table=dict(key=k,intent=item['intent'],seed=item['seed'],layout=item['layout'],dt=dt,passed=s['passed'],
           reason=s['failed'],public_ticks=count,recorded_ticks=s['detail']['ticks'],contact_ms=float(inside.sum()*dt*1000.),
           final_mm=float(r[-1,1]),entry=(float(z[0,0])if len(z)else None),max_thread_N=float(raw.max()),
           thread_5ms_N=peak_mean(raw,ticks),thread_mNs=float(raw.sum()*dt*1.e3),
           jaw_max_N=float(z[:,23:25].max())if len(z)else None,tip_mm=float(r[-1,55]),
           speed_peak=float(r[:,62].max()),source=item['summary_sha'],trace=item['archive'])
        out.append(table)
        if k in ('P01','P52','P53','P54'):print(k,table['passed'],count,table['max_thread_N'],table['thread_5ms_N'],table['thread_mNs'])
    dest=ROOT/(tag+'.json')
    save(dest,dict(source=sha(__file__),ref=sha(ROOT/'half01.json'),rows=out))
if __name__=='__main__':
    for q in sys.argv[1:]:
        if q.startswith('process'):profiles(q)
        else:describe(q)
