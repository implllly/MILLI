"""Freeze a motor stream, then run one uninterrupted feed-to-return trial in two independent instances.

No checkpoint state is loaded into the workcell after the initial free reset.
"""
from .pocket import *
from .baseline import plan, CYCLE, motor, native_hash, short
from .grade import decision
from time import perf_counter
import sys

def compose(seed,stop):
    c=design(seed,'fixture')
    m,d=construct(c)
    u,events=program(m,c,Motion())
    for phase in CYCLE:
        _,a,parts=plan(0,phase,'jaw' if phase!='store' else 'base')
        if phase=='drive':
            t=np.arange(1,501)[:,None]/500.
            w=t*t*t*(10.+t*(-15.+6.*t))
            move=u[-1]+w*(a[0]-u[-1])
            events.append(('to_wait',len(u),len(u)+500))
            u=np.r_[u,move]
        events.extend((phase+'.'+name,len(u)+i,len(u)+j) for name,i,j in parts)
        u=np.r_[u,a]
        if phase==stop:break
    assert np.array_equal(u[:,6],u[:,7]) and (u>=m.actuator_ctrlrange[:,0]).all()and (u<=m.actuator_ctrlrange[:,1]).all()
    return u,events

def freeze(tag,seed,stop='cycle'):
    assert stop in ('drive','cycle')
    out=ROOT/'continuous'/tag
    out.mkdir(parents=True,exist_ok=False)
    u,events=compose(seed,stop)
    np.save(out/'motor.npy',u,allow_pickle=False)
    save(out/'config.json',dict(seed=seed,mode=stop,tag=tag,plan=motor(u),steps=len(u),events=events,
       source=native_hash(),files={k:sha(k)for k in ('fastener/pocket.py','fastener/grade.py','fastener/loop.py','precisionbench/fasten.py')}))
    print('planned',tag,len(u),motor(u))

def replay_continuous(tag,branch):
    out=ROOT/'continuous'/tag;config=read(out/'config.json');seed=config['seed']
    u=np.load(out/'motor.npy',allow_pickle=False)
    assert config['plan']==motor(u) and config['source']==native_hash()
    assert all(sha(k)==v for k,v in config['files'].items())
    stop=config['mode'];n=len(u)
    where=out/branch;where.mkdir(exist_ok=False)
    t0=perf_counter()
    frames=[];marks=[]
    def watch(j,d,r):
        assert np.array_equal(d.ctrl,u[j-1])and abs(d.time-j*.001)<5.e-8
        if not j%20:
            frames.append(state(d));marks.append(j)
        if j%4000==0 or j==n:
            a=r[(j-4000 if j>=4000 else 0)*8:8*j]
            print('at',j,*[round(float(x),7)for x in (a[-1,1],a[-1,2],a[-1,4],a[:,17].mean(),a[:,36:48].max(),a[:,62].max(),perf_counter()-t0)],flush=True)
    if branch=='direct':
        m,d=construct(design(seed,'fixture'))
        w=Native(m);w.reset(d)
        initial=state(d);r=np.empty((n*8,64));fault=''
        for j,x in enumerate(u,1):
            d.ctrl[:]=x;z=r[8*(j-1):8*j];w.measure(d,z);watch(j,d,r)
            if z[:,36:48].max()>240.:fault='penetration'
            elif z[:,19].max()>0.:fault='incident'
            elif z[:,62].max()>3.5:fault='speed_stop'
            if fault:break
        r=r[:8*j];rate=w.summary()
        g=decision(r,m.opt.timestep,stop,rate,m.opt.iterations,stop=='drive')
        print('saving',len(r),g['failed'],flush=True)
        np.save(where/'witness.npy',r,allow_pickle=False)
    elif branch=='harness':
        from precisionbench import make,Harness,LongProtocol
        from precisionbench.fasten import TASK
        from precisionbench.fixture_test import Tape,DIR
        p=LongProtocol(observation='proprio',command='joint',cameras=(),hz=1000,horizon=n,start='feed',maximum_chunk=24)
        e=make(TASK[stop],p)
        path=DIR/('M3v1-'+tag+'-full.npz')
        assert not path.exists()
        step=e.step
        def act(a):
            if not e.idx:begin.append(state(e.a.d))
            output=step(a)
            watch(e.idx,e.a.d,e.raw)
            return output
        e.step=act;begin=[]
        with Harness(e,Tape(np.c_[u[:,:6],u[:,6]*2.]))as h:
            data=h.run(seed,save=path);b=data['metrics']
            initial,=begin;r=e.raw[:e.cursor];d=e.a.d
            rate=b['actuation'];g=b['detail'];fault=b['fault'];j=e.idx
    else:raise ValueError(branch)
    np.savez_compressed(where/'states.npz',t=marks,q=frames,start=initial,end=state(d))
    info=dict(tag=tag,config=sha(out/'config.json'),ticks=len(r),raw=motor(r),balance=rate,
        brief=short(r),end=motor(state(d)),grading=g,fault=fault,strict=not fault and g['passed'],steps=j)
    save(where/'result.json',dict(info,track=sha(where/'states.npz'),wall=perf_counter()-t0))
    print('finished',tag,branch,j,info['strict'],fault,g['failed'],flush=True)
def compare(tag):
    out=ROOT/'continuous'/tag;diff=[]
    for k in ('direct','harness'):
        b=out/k;s=read(b/'result.json')
        assert s['config']==sha(out/'config.json')and s.pop('track')==sha(b/'states.npz')
        s.pop('wall');diff.append(s)
    assert diff[0]==diff[1]
    with np.load(out/'direct/states.npz')as a,np.load(out/'harness/states.npz')as b:
        for k in a.files:np.testing.assert_array_equal(a[k],b[k])
    print('matched both implementations',tag,diff[0]['ticks'],diff[0]['strict'])
if __name__=='__main__':
    cmd,tag,*rest=sys.argv[1:]
    if cmd=='plan':freeze(tag,int(rest[0]),*rest[1:])
    elif cmd=='check':compare(tag)
    else:replay_continuous(tag,cmd)
