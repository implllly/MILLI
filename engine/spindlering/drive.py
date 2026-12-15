"""Complete trajectory capture. A separate program judges the observed forces without trajectories or stage labels."""
from .trace import *
import io,zipfile
# Byte planes of XOR differences preserve exact IEEE-754 samples. No third-party decoder required.
def save_observer(path,r):
    assert r.dtype=='<f8' and r.ndim==2
    with zipfile.ZipFile(path,'x',compression=zipfile.ZIP_DEFLATED,compresslevel=2)as f:
        def field(k,a):
            z=io.BytesIO()
            np.save(z,a,allow_pickle=False)
            f.writestr(k+'.npy',z.getvalue())
        block=16384
        field('meta',np.asarray([*r.shape,block,1],np.int64))
        for j in range(0,len(r),block):
            t=r[j:j+block].view('<u8')
            q=t.copy()
            q[1:]=t[1:]^t[:-1]
            field('chunk%d'%j,np.ascontiguousarray(q.view(np.uint8).T))
def read_observer(path):
    with np.load(path,allow_pickle=False)as f:
        n,w,b,v=map(int,f['meta'])
        assert v==1 and 0<n<=7.e6 and w==Watch.width and b==16384
        dest=np.empty((n,w),dtype='<u8')
        for j in range(0,n,b):
            a=f['chunk%d'%j]
            r=dest[j:j+b]
            assert a.shape==(8*w,len(r))and a.dtype==np.uint8
            s=np.ascontiguousarray(a.T).view('<u8')
            np.bitwise_xor.accumulate(s,axis=0,out=r)
    return dest.view('<f8')
def sources():
    files=['spindlering/'+s for s in ('curve.py','shape.py','cell.py','layout.py','mechanism.py','dresser.py','gentle.py','trace.py','path.py','drive.py','sense.c')]
    files+=['edgekey/dynamics.py','springwire/layout.py','ethernet/mechanics.py','usbbay/station.py','precisionbench/servo.py']
    return {k:sha(k)for k in files}
def run(name,design=None,script=None,verbose=True):
    assert name.isalnum()
    c=Cell(**(design or{}));p=Script(**(script or{}));t=perf_counter()
    x=Module(c);m=x.m;d=x.d;n=round(.001/m.opt.timestep);w=Watch(x)
    assert abs(.001-n*m.opt.timestep)<1.e-10
    q,u,k=plan(x,p);ctrl=actions(x,p,q,u)
    src=sources()
    config=dict(name=name,design=asdict(c),script=asdict(p),kind='script',model=textsha(x.xml),source=src,observer=sha(w.lib),
              engine=mj.__version__,planned=len(k),dwell=n,compiled=[m.nq,m.nv,m.ngeom,m.nmeshface,m.neq,m.ntendon,m.nu])
    dest=STORE/name;dest.mkdir(parents=True,exist_ok=False)
    (dest/'config.json').write_text(json.dumps(config,indent=2))
    print('start',name,n,len(k),round(perf_counter()-t,3),flush=True)
    t1=perf_counter();s=0
    raw=np.empty((len(ctrl)*n,w.width),np.float64);qs=np.empty((len(ctrl),m.nq))
    for j,cmd in enumerate(ctrl):
        d.ctrl[:]=cmd;row=raw[j*n:(j+1)*n]
        w.advance(d,row);fault=cutoff(row);qs[j]=d.qpos
        if fault or j+1==len(k) or k[j]!=k[j+1]:
            if verbose:print(round(perf_counter()-t1,2),j,k[j],desc(w,raw[s*n:(j+1)*n]),fault,flush=True)
            s=j+1
            if fault:break
    t2=perf_counter()
    count=j+1;raw=raw[:count*n];mask=mj.mjtState.mjSTATE_INTEGRATION
    state=np.empty(mj.mj_stateSize(m,mask))
    mj.mj_getState(m,d,state,mask)
    assert not np.any(d.xfrc_applied)and not np.any(d.qfrc_applied)
    np.savez_compressed(dest/'trace.npz',commands=ctrl[:count],qpos=qs[:count],phases=k[:count],targets=u[:count],last=state,dwell=n)
    witness=hashlib.sha256(raw.data).hexdigest()
    save_observer(dest/'witness.npz',raw)
    assert sources()==src and sha(w.lib)==config['observer']
    meta=dict(finished=count==len(ctrl),fault=fault,steps=count,ticks=count*n,wall=t2-t,solve=t2-t1,elapsed=round(d.time,9),
          trace=sha(dest/'trace.npz'),witness=sha(dest/'witness.npz'),config=sha(dest/'config.json'),raw=witness)
    (dest/'summary.json').write_text(json.dumps(meta,indent=2))
    print('done',name,fault,count,count*n,round(t2-t1,3),round(perf_counter()-t,2),flush=True)
if __name__=='__main__':run(sys.argv[1],**json.loads(sys.argv[2]))
