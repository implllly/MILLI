"""Regenerate the trajectories and require them to match the stored states sample for sample."""
from runtime_paths import native_name
import ctypes as ct
import hashlib,sys
from .seat import *
from .instrument import nameid
def label(n):
 if n.endswith('pad1'):return 71
 if n.endswith('pad2'):return 72
 if n=='locator':return 70
 if n=='mould':return 80
 return nameid(n)
def run(src,settings):
 fp=(OUT/src).with_suffix('.npz')
 spec=Design(**json.loads(fp.with_suffix('.json').read_text())['model'])
 source=dict(np.load(fp));step=spec.step_us*1.e-6
 r=Push(spec);x=r.x
 a=np.array([label(g)for g in x.names],np.int32)
 N=round(source['time'][-1]/step)
 out=np.zeros((N,32),float)
 i=0
 fn=ct.CDLL(str((OUT.parent/native_name('log')).resolve())).measure
 fn.argtypes=[ct.c_void_p]*3+[ct.c_int,ct.c_void_p];fn.restype=ct.c_int
 def stepfn(m,d,nstep=1):
    nonlocal i
    assert i+nstep<=len(out)
    assert fn(m._address,d._address,a.ctypes.data,nstep,out[i:].ctypes.data)==0
    i+=nstep
 orig=mj.mj_step
 try:
    mj.mj_step=stepfn
    r.run()
    # The tested post-handoff controller first called mj_forward after restoring the full integration state.
    mj.mj_forward(r.m,r.d)
    r.push(**settings)
 finally:mj.mj_step=orig
 assert i==N
 err={}
 for k,j in [(1,'time'),(2,'qpos'),(3,'ctrl')]:
    dif=np.abs(source[j]-np.array([t[k]for t in r.ob]))
    err[j]=float(dif.max())
 print('reproduction',err,flush=True)
 mx=out[np.argmax(out[:,10])]
 carry=(out[:,0]>.54)&(out[:,0]<source['time'][source['phase']=='seat'].max()-.003)
 clear=out[:,0]>source['time'][source['phase']=='clear'].min()
 pairs=np.sum(out[:,16:]>.005,axis=1)
 summary=dict(trace=src,step_us=spec.step_us,steps=N,sha256=hashlib.sha256(fp.read_bytes()).hexdigest(),
       max_state_error=err,wrong_pair_N=float(out[:,3].max()),wrong_hand_N=float(out[:,7].max()),
       pen_um=float(mx[10]),peak_pair=[x.names[int(g)]for g in mx[11:13]],internal_pen_um=float(out[:,13].max()),
       min_hold_N=out[carry,1:3].min(0).tolist(),free_pad_max_N=float(out[clear,1:3].max()),
       after_release_contacts=int(pairs[clear].min()),after_release_min_N=float(out[clear,16:].min()),
       both_latch_min_N=out[clear,4:6].min(0).tolist(),released_duration_s=float(clear.sum()*step),
       max_stop_N=float(out[:,6].max()),peak_sampled_depth_mm=float(source['actual'][:,0].max()),end=source['actual'][-1].tolist())
 print(json.dumps(summary),flush=True)
 np.savez_compressed(OUT/(src+'-sampled.npz'),raw=out,geom_names=np.array(x.names),geom_codes=a)
 (OUT/(src+'-sampled.json')).write_text(json.dumps(summary,indent=2))
 assert max(err.values())<1.e-8 and summary['wrong_pair_N']<.001 and summary['wrong_hand_N']<.001
if __name__=='__main__':run(sys.argv[1],dict(axis=4,lat=23,speed=6,ikgain=23))
